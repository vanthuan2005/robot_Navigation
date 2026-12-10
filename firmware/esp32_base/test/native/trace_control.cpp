// Deterministic characterization of the production PI and wheel controller.
// Link against the production translation units; inputs/time/GPIO are fake.
#include <cassert>
#include <iomanip>
#include <iostream>
#include <limits>
#include "Arduino.h"
#include "speed_pid.h"
#include "wheel_control.h"
#include "encoder.h"
#include "motor.h"

FakeSerial Serial;
static unsigned long now=1;
static EncoderRpm measured={0,0};
static bool newSample=true;
static int outputLeft=0,outputRight=0;
static unsigned motorWrites=0;
unsigned long millis() {return now;}
bool encoderUpdate() {return newSample;}
EncoderRpm encoderReadRpm() {return measured;}
void motorStop() {outputLeft=outputRight=0;++motorWrites;}
void motorSetSpeed(int left,int right) {outputLeft=left;outputRight=right;++motorWrites;}
static void snapshot(const char* stage) {
    const auto s=speedControlRead();
    std::cout<<stage<<','<<now<<','<<s.leftTargetRpm<<','<<s.rightTargetRpm<<','
        <<s.leftMeasuredRpm<<','<<s.rightMeasuredRpm<<','<<s.leftPwm<<','<<s.rightPwm<<','
        <<s.fault<<','<<outputLeft<<','<<outputRight<<','<<motorWrites<<'\n';
}
static void target(unsigned long time,float left,float right) {
    now=time;speedControlSetTargets(left,right);snapshot("target");
}
static void sample(unsigned long time,float left,float right,bool fresh=true) {
    now=time;measured={left,right};newSample=fresh;speedControlUpdate();snapshot(fresh?"sample":"no_sample");
}
static void clear(unsigned long time) {
    now=time;bool cleared=speedControlClearFault();std::cout<<"clear,"<<now<<','<<cleared<<'\n';snapshot("after_clear");
}
static void purePid() {
    SpeedPid p;
    auto emit=[&](const char* label,float t,float m,float dt){std::cout<<label<<','<<p.update(t,m,dt)<<'\n';};
    emit("unconfigured",30,0,.02f);
    assert(p.configure(.6f,7.f,0,0,150));
    for(int i=0;i<12;++i)emit("left_start",30,float(i*2),.02f);
    for(int i=0;i<40;++i)emit("saturation",1000,0,.02f);
    for(int i=0;i<12;++i)emit("unwind",0,30,.02f);
    emit("nan_target",NAN,0,.02f);emit("inf_feedback",0,INFINITY,.02f);
    emit("zero_dt",30,0,0);emit("negative_dt",30,0,-.02f);
    emit("nan_dt",30,0,NAN);emit("overflow",std::numeric_limits<float>::max(),0,1e30f);
    assert(!p.configure(-1,0,0,0,150));emit("rejected_gains_keep_state",30,15,.02f);
    p.reset();emit("reset",30,0,.02f);
    assert(p.configure(2.f,10.f,0,0,150));emit("right",15,0,.02f);emit("right",15,14,.031f);
    assert(p.configure(1.f,2.f,.3f,-150,150));emit("derivative_first",10,5,.02f);
    emit("derivative_next",10,6,.02f);emit("negative",-10,-5,.02f);
}
int main(int argc,char** argv) {
    assert(argc==2);std::cout<<std::hexfloat;
    const std::string scenario=argv[1];
    if(scenario=="pid"){purePid();return 0;}
    assert(speedControlInit());snapshot("init");
    if(scenario=="tracking") {
        target(1,30,15);
        for(unsigned i=1;i<=12;++i)sample(1+i*20,float(i*2),float(i));
        target(242,15,30);sample(261,24,12);sample(281,16,25);
        sample(291,99,99,false);target(292,100,-100);sample(301,5,15);
        target(302,0,0);sample(321,3,8);
    } else if(scenario=="reverse") {
        target(1,30,30);sample(21,20,20);target(100,-15,-30);
        sample(120,8,8);sample(200,0,0);sample(220,0,0);sample(240,0,0);
        sample(260,4,0); // Break the left stillness streak.
        sample(280,0,0);sample(300,0,0);sample(320,0,0);sample(340,0,0);
        sample(599,0,0);sample(600,0,0);sample(620,-5,-10);sample(640,-14,-28);
        target(641,0,0);target(650,15,15);sample(1150,0,0);sample(1170,0,0);
        sample(1190,0,0);sample(1210,0,0);sample(1230,0,0);
    } else if(scenario=="reverse_confirm") {
        target(1,30,30);sample(21,20,20);target(100,-15,-15);
        sample(200,0,0);sample(400,0,0);sample(599,0,0);sample(600,0,0);
        sample(620,0,0);sample(640,-10,-10);
    } else if(scenario=="reverse_right_timeout") {
        target(1,0,30);sample(21,0,20);target(100,0,-30);
        sample(2099,0,10);sample(2100,0,10);
    } else if(scenario=="reverse_timeout") {
        target(1,30,30);sample(21,20,20);target(100,-30,-30);
        sample(599,10,10);sample(600,10,10);sample(2099,10,10);sample(2100,10,10);
        target(2101,30,30);clear(2102);sample(2120,0,0);clear(2121);target(2122,15,15);sample(2142,5,5);
    } else if(scenario=="stall_left" || scenario=="stall_right") {
        bool left=scenario=="stall_left";target(1,30,30);
        sample(21,left?0:10,left?10:0);sample(1500,left?0:10,left?10:0);
        sample(1501,left?0:10,left?10:0);target(1502,15,15);
        sample(1521,0,0);clear(1522);target(1523,15,15);sample(1543,5,5);
    } else if(scenario=="wrong_left" || scenario=="wrong_right") {
        bool left=scenario=="wrong_left";target(1,30,30);
        sample(21,left?-4:10,left?10:-4);sample(41,left?-4:10,left?10:-4);
        sample(61,10,10); // A valid sample resets the wrong-direction counter.
        sample(81,left?-4:10,left?10:-4);sample(101,left?-4:10,left?10:-4);
        sample(121,left?-4:10,left?10:-4);clear(122);sample(141,0,0);clear(142);
    } else if(scenario=="invalid_targets") {
        target(1,15,30);sample(21,5,10);target(22,NAN,15);target(23,15,15);
        sample(41,0,0);clear(42);target(43,15,INFINITY);sample(63,0,0);clear(64);
    } else if(scenario=="explicit_stop") {
        target(1,30,30);sample(21,5,5);now=22;speedControlStop();snapshot("stop");
        target(23,30,30);sample(43,5,5);target(44,0,0);sample(64,0,0);
    } else {return 2;}
}

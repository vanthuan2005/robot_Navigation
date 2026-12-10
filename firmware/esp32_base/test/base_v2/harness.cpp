// Host-only tests/simulator: this binary never opens hardware or drives motors.
#include <cassert>
#include <chrono>
#include <cmath>
#include <fcntl.h>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>
#include <unistd.h>
#include "base_safety.h"
#include "record_state.h"

using basewire::Packet;
static Packet hb(uint32_t seq=1,uint32_t session=7,bool permit=true) {
    Packet p;p.type=basewire::HEARTBEAT;p.size=5;p.sequence=seq*10;p.session=session;
    basewire::put32(p.payload,BASE_GEOMETRY_ID);p.payload[4]=permit;return p;
}
static Packet request(uint32_t seq=2,uint32_t nonce=41,uint8_t mode=basesafety::AUTO) {
    Packet p;p.type=basewire::MODE_REQUEST;p.size=5;p.sequence=seq*10;p.session=7;
    p.payload[0]=mode;basewire::put32(p.payload+1,nonce);return p;
}
static Packet cmd(uint32_t seq=3,uint32_t nonce=41,int16_t v=100,int16_t w=0) {
    Packet p;p.type=basewire::CMD_VEL;p.size=8;p.sequence=seq*10;p.session=7;
    basewire::put32(p.payload,nonce);basewire::put16(p.payload+4,v);basewire::put16(p.payload+6,w);return p;
}
static Packet hello(uint32_t sequence=1,uint8_t minimum=1,uint8_t maximum=1,uint32_t capabilities=basewire::CAPABILITIES) {
    Packet p;p.type=basewire::HELLO;p.size=6;p.sequence=sequence;p.session=7;
    p.payload[0]=minimum;p.payload[1]=maximum;basewire::put32(p.payload+2,capabilities);return p;
}
static void handshake(basesafety::Controller& c,uint32_t now) {
    c.packet(hb(0,7,false),now);c.packet(hello(),now);c.packet(hb(),now);
}
static basesafety::Inputs neutral() {basesafety::Inputs i;i.connected=true;i.locked=false;return i;}
static void arm(basesafety::Controller& c) {
    auto i=neutral();c.tick(1,i);c.tick(101,i);handshake(c,101);c.packet(request(),102);
    c.tick(102,i);assert(c.mode==basesafety::AUTO); // No START event.
}
static void tests() {
    using namespace basesafety;
    assert(basewire::crc16(reinterpret_cast<const uint8_t*>("123456789"),9)==0x29b1);
    Packet p=cmd();uint8_t bytes[basewire::MAX_ENCODED];size_t n=basewire::encode(p,bytes);
    basewire::Decoder decoder;Packet q;bool ok=false;
    for(size_t i=0;i<n;++i) ok=decoder.feed(bytes[i],q)||ok;
    assert(ok && q.type==p.type && q.sequence==p.sequence && q.size==p.size);
    for(size_t i=0;i<n-1;++i) {
        bytes[i]^=0x10;assert(!basewire::decode(bytes,n-1,q));bytes[i]^=0x10;
    }
    assert(basewire::newer(1,0xffffffff) && !basewire::newer(1,1));
    {
        Controller c;c.packet(hb(),1);c.packet(request(),2);assert(!c.pending);
        c.packet(hello(21,2,2),3);c.packet(hb(3),4);c.packet(request(4),5);
        assert(!c.negotiated && !c.pending);
        c.packet(hello(41,1,1,basewire::CAP_RECORD),6);assert(!c.negotiated);
    }
    {
        Controller c;auto i=neutral();c.tick(1,i);c.tick(101,i);handshake(c,101);
        c.packet(request(),102);i.manual=true;i.start=true;c.tick(103,i);
        assert(c.mode!=AUTO); // Even a held command with zero RPM blocks arming.
    }
    {
        Controller c;arm(c);auto i=neutral();c.packet(cmd(),110);
        for(unsigned t=120;t<=280;t+=20)c.tick(t,i);
        float prior=c.left;assert(prior>4);i.manual=true;i.leftRpm=i.rightRpm=30;
        c.tick(300,i);assert(c.mode==MANUAL && c.nonce==0 && c.handoverActive());
        assert(c.left>0 && prior-c.left<=.601f);
        prior=c.left;c.tick(320,i);assert(prior-c.left<=.601f && c.left<=prior);
        i.emergency=true;c.tick(340,i);assert(c.mode==ESTOP && c.left==0 && !c.handoverActive());
    }
    {
        Controller c;auto i=neutral();c.tick(1,i);handshake(c,1);c.packet(request(),2);
        i.start=true;i.leftMeasured=10;c.tick(200,i);assert(c.mode!=AUTO && !c.pending);
        i.leftMeasured=0;i.start=false;c.tick(201,i);c.tick(302,i);assert(c.mode!=AUTO);
        i.start=true;c.tick(303,i);assert(c.mode!=AUTO); // heartbeat expired, confirmation cannot rescue it
    }
    {
        Controller c;arm(c);auto i=neutral();c.packet(cmd(),110);
        for(unsigned t=120;t<=300;t+=20)c.tick(t,i);
        assert(c.left>0 && c.left<=6.f && c.left==c.right);
        c.packet(hb(4),300);c.packet(cmd(),350); // duplicate command does not refresh deadline
        for(unsigned t=320;t<=420;t+=20)c.tick(t,i);
        assert(c.mode==IDLE && c.left==0 && c.reason==COMMAND_TIMEOUT);
        c.packet(cmd(5),421);assert(c.mode==IDLE); // delayed fresh sequence cannot rearm
        c.packet(request(6),422);i.start=true;c.tick(423,i);assert(c.mode!=AUTO); // old nonce consumed
    }
    {
        Controller c;arm(c);auto i=neutral();c.packet(cmd(),110);c.tick(120,i);
        i.manual=true;i.leftRpm=30;i.rightRpm=15;i.leftMeasured=10;c.tick(140,i);
        assert(c.mode==MANUAL && c.left==0 && c.nonce==0);
        i.leftMeasured=0;for(unsigned t=160;t<=280;t+=20)c.tick(t,i);
        assert(c.mode==MANUAL && c.left==30 && c.right==15);
    }
    {
        Controller c;arm(c);auto i=neutral();i.emergency=true;c.tick(120,i);assert(c.mode==ESTOP);
        c.packet(request(5,0,IDLE),130);assert(c.mode==ESTOP);
        i.emergency=false;c.tick(140,i);assert(c.mode==ESTOP);
        i.start=true;c.tick(160,i);assert(c.mode==IDLE);
    }
    {
        Controller c;arm(c);c.packet(cmd(),110);auto i=neutral();i.connected=false;c.tick(120,i);
        assert(c.mode==AUTO && c.left>0);i.connected=true;c.tick(140,i);assert(c.mode==AUTO);
    }
    {
        // Arm with no PS3, including stale button bits from a lost connection.
        Controller c;Inputs i;i.manual=true;i.start=true;
        c.tick(1,i);c.tick(101,i);handshake(c,101);c.packet(request(),102);c.tick(102,i);
        assert(c.mode==AUTO);c.packet(cmd(),110);c.tick(120,i);assert(c.left>0);
        for(unsigned t=140;t<=420;t+=20)c.tick(t,i);
        assert(c.mode==IDLE && c.left==0 && c.nonce==0); // Watchdog still stops AUTO.
        c.tick(440,i);assert(c.mode==IDLE); // Reconnection/neutral is not consent.
    }
    {
        Controller c;arm(c);auto i=neutral();i.locked=true;c.packet(cmd(),110);c.tick(120,i);
        assert(c.mode==AUTO); // PS3 unlock is not an AUTO prerequisite.
        i.emergency=true;c.tick(140,i);assert(c.mode==ESTOP && c.left==0);
        i.emergency=false;i.connected=false;i.start=true;c.tick(160,i);
        assert(c.mode==ESTOP); // No remote or disconnected-button ESTOP reset.
    }
    {
        Controller c;auto i=neutral();i.manual=true;i.leftRpm=i.rightRpm=20;
        c.tick(1,i);assert(c.mode==MANUAL && c.left==20);
        i.connected=false;c.tick(21,i);assert(c.mode==IDLE && c.left==0);
    }
    {
        Controller c;arm(c);auto i=neutral();c.packet(cmd(),110);c.tick(120,i);
        c.packet(hb(4,8),130);assert(c.mode==IDLE && c.nonce==0);
        c.packet(cmd(5),140);assert(c.mode==IDLE); // old host session
        i.fault=true;c.tick(160,i);assert(c.mode==ESTOP);
    }
    {
        Controller c;arm(c);c.packet(cmd(),110);c.packet(hb(4,7,false),120);
        assert(c.mode==IDLE && c.left==0);
    }
    {
        Controller c;arm(c);c.packet(cmd(),110);auto i=neutral();c.tick(120,i);c.tick(250,i);
        assert(c.mode==IDLE && c.reason==CONTROL_LATE);
    }
    {
        Controller c;arm(c);c.packet(cmd(3,42),110);auto i=neutral();c.tick(120,i);assert(c.left==0);
        c.packet(cmd(4,41,-50),130);c.tick(140,i);assert(c.left==0);
        auto bad=hb(5);basewire::put32(bad.payload,0);c.packet(bad,150);assert(c.mode==IDLE);
    }
    {
        Controller c;auto i=neutral();c.tick(1,i);c.tick(101,i);
        handshake(c,102);c.packet(request(),103);i.start=true;c.tick(103,i);
        assert(c.mode!=AUTO && !c.pending); // PS3 START is a conflicting manual action.
        i.start=false;c.tick(104,i);assert(c.mode!=AUTO); // No delayed arming.
        c.packet(request(3,42),105);c.tick(105,i);assert(c.mode==AUTO);
        c.packet(request(4,0,ESTOP),106);c.tick(106,i);assert(c.mode==ESTOP);
        i.start=true;c.tick(108,i);assert(c.mode==IDLE); // START still clears ESTOP locally.
    }
    {
        // Reject moving, nonneutral and recording requests; stopping later must not arm.
        for(unsigned blocked=0;blocked<5;++blocked) {
            Controller c;auto i=neutral();c.tick(1,i);c.tick(101,i);handshake(c,101);
            if(blocked==0)i.leftMeasured=4;
            if(blocked==1)i.leftRpm=1;
            if(blocked==2)i.recording=true;
            if(blocked==3)i.manual=true;
            if(blocked==4)i.rightMeasured=NAN;
            c.packet(request(),102);c.tick(102,i);assert(c.mode!=AUTO && !c.pending);
            i=neutral();c.tick(103,i);c.tick(203,i);assert(c.mode!=AUTO);
            c.packet(request(3),204);c.tick(204,i);assert(c.mode!=AUTO); // Same nonce consumed.
        }
    }
    {
        Controller c;auto i=neutral();c.tick(1,i);handshake(c,1);
        c.tick(2,i);assert(c.mode!=AUTO); // A healthy permit is not an AUTO request.
        c.packet(request(),3);c.tick(3,i);
        assert(c.mode!=AUTO && !c.pending); // Must already be still for 100 ms.
        c.tick(103,i);assert(c.mode!=AUTO); // Do not arm when it becomes still later.
        c.packet(hb(3),104);c.packet(request(4,42),105);c.tick(105,i);
        assert(c.mode==AUTO); // A new explicit request can arm without START.
    }
    {
        // A new firmware must reject old hosts that still assume physical START consent.
        Controller c;c.packet(hb(0,7,false),1);
        c.packet(hello(1,1,1,basewire::CAP_AUTO_SAFETY),1);
        c.packet(hb(),2);c.packet(request(),3);
        assert(!c.negotiated && !c.pending);
    }
    {
        RecordState r;assert(r.update(1,true,false)==basewire::REC_START);
        assert(r.update(2,false,true)==basewire::REC_STOP);
        assert(r.update(3,false,false,basewire::REC_STARTED)==basewire::REC_STOP);
        r.update(4,false,false,basewire::REC_SAVED);assert(!r.led());
        assert(r.update(1005,false,false)==0);
        assert(r.update(1006,true,true)==basewire::REC_STOP);
    }
    std::cout<<"PASS: CRC/COBS, stationary remote consent, fresh command watchdog, replay, session, "
                "optional PS3 AUTO, manual disconnect stop, ESTOP latch, limits, recording ACK lifecycle\n";
}

static int simulator(int fd,int controls) {
    fcntl(fd,F_SETFL,O_NONBLOCK);fcntl(controls,F_SETFL,O_NONBLOCK);
    basesafety::Controller c;auto input=neutral();
    RecordState recorder;bool triangle=false,square=false;uint8_t ack=0;
    bool wheelEnabled=true;
    basewire::Decoder decoder;Packet p;
    uint32_t sequence=0,boot=100,wheelAt=0,statusAt=0,helloAt=0;
    double countsL=0,countsR=0;uint32_t previous=0;
    std::string commands;
    const auto start=std::chrono::steady_clock::now();
    auto send=[&](uint8_t type,const uint8_t* payload,size_t length,uint32_t now) {
        Packet out;out.type=type;out.size=length;out.sequence=++sequence;out.session=boot;out.uptime=now;
        memcpy(out.payload,payload,length);uint8_t bytes[basewire::MAX_ENCODED];
        const size_t n=basewire::encode(out,bytes);(void)!write(fd,bytes,n);
    };
    while(true) {
        const uint32_t now=std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now()-start).count();
        char text[128];ssize_t n=read(controls,text,sizeof(text));
        if(n==0)break;
        if(n>0)commands.append(text,n);
        size_t end;
        while((end=commands.find('\n'))!=std::string::npos) {
            std::string line=commands.substr(0,end);commands.erase(0,end+1);
            if(line=="start")input.start=true;
            else if(line=="manual") {input.manual=true;input.leftRpm=input.rightRpm=30;}
            else if(line=="neutral") {input.manual=false;input.leftRpm=input.rightRpm=0;}
            else if(line=="estop")input.emergency=true;
            else if(line=="triangle")triangle=true;
            else if(line=="square")square=true;
            else if(line=="wheel_off")wheelEnabled=false;
            else if(line=="wheel_on")wheelEnabled=true;
            else if(line=="state")std::cout<<"{\"mode\":"<<int(c.mode)<<",\"left\":"<<c.left<<",\"right\":"<<c.right<<",\"reason\":"<<int(c.reason)<<"}"<<std::endl;
            else if(line=="reboot") {c=basesafety::Controller();++boot;sequence=0;countsL=countsR=0;}
            else if(line=="quit")return 0;
        }
        uint8_t buffer[256];n=read(fd,buffer,sizeof(buffer));
        if(n>0)for(ssize_t i=0;i<n;++i)if(decoder.feed(buffer[i],p)) {
            if(c.recordAck(p,now))ack=p.payload[0];else c.packet(p,now);
        }
        input.leftMeasured=c.left;input.rightMeasured=c.right;
        input.recording=recorder.busy();
        c.tick(now,input);input.start=input.emergency=false;
        const uint8_t event=recorder.update(now,triangle && c.mode!=basesafety::AUTO,square,ack);
        triangle=square=false;ack=0;
        if(event)send(basewire::RECORD_CONTROL,&event,1,now);
        countsL+=c.left/60.*BASE_COUNTS_PER_REVOLUTION*(now-previous)*.001;
        countsR+=c.right/60.*BASE_COUNTS_PER_REVOLUTION*(now-previous)*.001;previous=now;
        uint8_t flags=1|(c.pending?8:0)|(recorder.led()?16:0)|(recorder.busy()?32:0)|(c.negotiated?64:0)|(c.handoverActive()?128:0);
        if(now-helloAt>=(c.negotiated?1000u:100u)) {
            helloAt=now;uint8_t data[6]={basewire::VERSION,basewire::VERSION};basewire::put32(data+2,basewire::CAPABILITIES);
            send(basewire::HELLO,data,6,now);
        }
        if(now-statusAt>=100) {
            statusAt=now;uint8_t data[16];basewire::put32(data,BASE_GEOMETRY_ID);
            basewire::put32(data+4,c.session);basewire::put32(data+8,c.nonce);
            data[12]=c.mode;data[13]=flags;basewire::put16(data+14,c.reason);send(basewire::MODE_STATUS,data,16,now);
        }
        if(wheelEnabled && now-wheelAt>=20) {
            wheelAt=now;uint8_t data[20];basewire::put32(data,int32_t(countsL));basewire::put32(data+4,int32_t(countsR));
            basewire::put16(data+8,int16_t(c.left*100));basewire::put16(data+10,int16_t(c.right*100));
            basewire::put16(data+12,int16_t(c.left*100));basewire::put16(data+14,int16_t(c.right*100));
            data[16]=c.mode;data[17]=flags;basewire::put16(data+18,c.reason);send(basewire::WHEEL_STATE,data,20,now);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return 0;
}

int main(int argc,char** argv) {
    if(argc==4 && std::string(argv[1])=="--sim")return simulator(std::stoi(argv[2]),std::stoi(argv[3]));
    if(argc==2 && std::string(argv[1])=="--echo") {
        std::string hex;while(std::getline(std::cin,hex)) {
            basewire::Decoder d;Packet p;bool ok=false;
            for(size_t i=0;i+1<hex.size();i+=2)ok=d.feed(std::stoul(hex.substr(i,2),nullptr,16),p)||ok;
            if(!ok) {std::cout<<"INVALID\n";continue;}
            uint8_t bytes[basewire::MAX_ENCODED];size_t n=basewire::encode(p,bytes);
            for(size_t i=0;i<n;++i)std::cout<<std::hex<<std::setw(2)<<std::setfill('0')<<unsigned(bytes[i]);
            std::cout<<"\n";
        }
        return 0;
    }
    tests();return 0;
}

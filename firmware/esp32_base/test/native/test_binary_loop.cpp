// Run the production binary loop with fake UART/PS3/drive; no real hardware.
#include <cassert>
#include <iostream>
#include "../../src/main.cpp"
FakeSerial Serial;
static std::vector<std::string> events;
static unsigned long now=1;
static bool triangle=false,square=false,startEvent=false,emergencyEvent=false,faultOnUpdate=false;
static Ps3DriveCommand ps3Command={0,0,false,true};
static WheelSpeedState wheelState={};
static int led=LOW;
static uint32_t sequence=0;
unsigned long millis() {events.push_back("clock:"+std::to_string(now));return now;}
void pinMode(int,int) {}
void digitalWrite(int pin,int value) {events.push_back("gpio:"+std::to_string(pin)+":"+std::to_string(value));if(pin==RECORD_STATUS_LED_PIN)led=value;}
void motorInit() {}
void encoderInit() {}
EncoderCounts encoderReadCounts() {events.push_back("encoder.read");return {11,-12};}
bool speedControlInit() {return true;}
void speedControlStop() {events.push_back("wheel.stop");wheelState.leftTargetRpm=wheelState.rightTargetRpm=0;}
void speedControlSetTargets(float left,float right) {events.push_back("wheel.target");wheelState.leftTargetRpm=left;wheelState.rightTargetRpm=right;}
void speedControlUpdate() {events.push_back("wheel.update");if(faultOnUpdate)wheelState.fault=true;}
bool speedControlClearFault() {events.push_back("wheel.clear");wheelState.fault=false;return true;}
WheelSpeedState speedControlRead() {events.push_back("wheel.read");return wheelState;}
bool ps3ControlInit() {return true;}
void ps3ControlEmergencyStop() {events.push_back("ps3.lock");ps3Command.locked=true;}
Ps3DriveCommand ps3ControlRead() {events.push_back("ps3.read");return ps3Command;}
bool ps3ControlTakeStartEvent() {events.push_back("ps3.start");bool event=startEvent;startEvent=false;return event;}
bool ps3ControlTakeEmergencyEvent() {events.push_back("ps3.emergency");bool event=emergencyEvent;emergencyEvent=false;return event;}
bool ps3ControlTakeRecordStartEvent() {events.push_back("ps3.triangle");bool event=triangle;triangle=false;return event;}
bool ps3ControlTakeRecordStopEvent() {events.push_back("ps3.square");bool event=square;square=false;return event;}
static void receive(uint8_t type,const std::vector<uint8_t>& payload) {
    basewire::Packet p;p.type=type;p.size=payload.size();p.sequence=++sequence;p.session=7;
    std::copy(payload.begin(),payload.end(),p.payload);
    uint8_t bytes[basewire::MAX_ENCODED];const size_t size=basewire::encode(p,bytes);
    Serial.input.insert(Serial.input.end(),bytes,bytes+size);loop();
}
static void ack(uint8_t value) {receive(basewire::RECORD_STATUS,{value});}
static std::vector<basewire::Packet> packets() {
    basewire::Decoder d;std::vector<basewire::Packet> result;basewire::Packet p;
    for(auto byte:Serial.output)if(d.feed(byte,p))result.push_back(p);
    return result;
}
static int sent(uint8_t event) {
    int count=0;for(const auto& p:packets())if(p.type==basewire::RECORD_CONTROL && p.payload[0]==event)++count;
    return count;
}
static void reset() {
    now=1;triangle=square=false;led=LOW;sequence=0;Serial=FakeSerial{};
    startEvent=emergencyEvent=faultOnUpdate=false;ps3Command={0,0,false,true};wheelState={};
    events.push_back("reset");
    Serial.observe=[](const char* event) {
        events.emplace_back(event);
        if(std::string(event)=="uart.write") {
            std::string hex="tx:";
            const char* digits="0123456789abcdef";
            for(auto byte:Serial.output){hex+=digits[byte>>4];hex+=digits[byte&15];}
            events.push_back(hex);
        }
    };
    controller=basesafety::Controller{};decoder=basewire::Decoder{};recorder=RecordState{};
    bootId=txSequence=wheelAt=statusAt=helloAt=0;recordAck=0;setup();
    wheelAttempts=wheelSent=wheelTxDropped=txDropped=0;
    lastLoopAt=maxLoopGapMs=diagnosticsAt=0;diagnosticsPending=false;
    assert(Serial.baud==460800);
    std::vector<uint8_t> hb(5);basewire::put32(hb.data(),BASE_GEOMETRY_ID);receive(basewire::HEARTBEAT,hb);
}
int main(int argc,char** argv) {
    using namespace basewire;
    reset();triangle=true;loop();now+=1000;loop();assert(sent(REC_START)==2);
    square=true;loop();assert(sent(REC_STOP)==1);
    for(int i=0;i<5;++i){now+=1000;loop();}assert(sent(REC_START)==2);
    ack(REC_STARTED);assert(recorder.busy() && led==HIGH);
    ack(REC_SAVED);assert(!recorder.busy() && led==LOW);
    int stops=sent(REC_STOP);now+=10000;loop();assert(sent(REC_START)==2 && sent(REC_STOP)==stops);
    triangle=true;loop();assert(sent(REC_START)==3);

    reset();triangle=true;loop();ack(REC_STARTED);now+=1000;loop();ack(REC_STARTED);
    assert(sent(REC_START)==1 && sent(REC_STOP)==0 && led==HIGH);
    square=true;loop();assert(sent(REC_STOP)==1 && led==HIGH);ack(REC_SAVED);assert(led==LOW);

    reset();triangle=square=true;loop();assert(sent(REC_START)==0 && sent(REC_STOP)==1);ack(REC_SAVED);
    reset();triangle=true;loop();now+=30000;loop();assert(sent(REC_START)==1 && sent(REC_STOP)==1);
    ack(REC_STARTED);now+=1000;loop();assert(sent(REC_START)==1);
    ack(REC_ERROR);assert(!recorder.busy() && led==LOW);
    reset();ack(REC_STARTED);assert(recorder.busy() && sent(REC_STOP)==1);

    // Integration beyond the pure RecordState: wrong-session and replay ACKs ignored.
    reset();triangle=true;loop();
    Packet wrong;wrong.type=RECORD_STATUS;wrong.size=1;wrong.payload[0]=REC_STARTED;wrong.session=8;wrong.sequence=99;
    uint8_t bytes[MAX_ENCODED];size_t n=encode(wrong,bytes);Serial.input.insert(Serial.input.end(),bytes,bytes+n);loop();assert(led==LOW);
    ack(REC_STARTED);assert(led==HIGH);ack(REC_SAVED);assert(!recorder.busy());
    wrong.session=7;wrong.sequence=sequence-1;n=encode(wrong,bytes);
    Serial.input.insert(Serial.input.end(),bytes,bytes+n);loop();assert(!recorder.busy() && led==LOW);
    now+=100;loop();bool wheels=false,status=false;
    for(const auto& p:packets()) {
        if(p.type==WHEEL_STATE){wheels=true;assert(int32_t(get32(p.payload))==11 && int32_t(get32(p.payload+4))==-12);}
        if(p.type==MODE_STATUS)status=true;
    }
    assert(wheels && status && Serial.text.empty());
    // Preserve the live loop ordering around AUTO, post-PI faults and local clearing.
    reset();ps3Command={0,0,true,false};now=101;
    std::vector<uint8_t> hello={VERSION,VERSION,0,0,0,0};put32(hello.data()+2,CAPABILITIES);receive(HELLO,hello);
    std::vector<uint8_t> heartbeat(5);put32(heartbeat.data(),BASE_GEOMETRY_ID);heartbeat[4]=1;receive(HEARTBEAT,heartbeat);
    now=102;std::vector<uint8_t> request(5);request[0]=basesafety::AUTO;put32(request.data()+1,41);receive(MODE_REQUEST,request);
    assert(controller.mode==basesafety::AUTO && wheelState.leftTargetRpm==0);
    now=103;std::vector<uint8_t> velocity(8);put32(velocity.data(),41);put16(velocity.data()+4,50);receive(CMD_VEL,velocity);
    assert(wheelState.leftTargetRpm>0);
    faultOnUpdate=true;now=104;loop();assert(controller.mode==basesafety::ESTOP && ps3Command.locked);
    faultOnUpdate=false;ps3Command.locked=false;startEvent=true;now=204;loop();
    assert(controller.mode==basesafety::IDLE && !wheelState.fault);
    ps3Command={30,15,true,false,true};now=205;loop();assert(controller.mode==basesafety::MANUAL);
    emergencyEvent=true;now=206;loop();assert(controller.mode==basesafety::ESTOP);
    if(argc==2 && std::string(argv[1])=="--trace") {for(const auto& event:events)std::cout<<event<<'\n';return 0;}
    if(argc==2 && std::string(argv[1])=="--diagnostics") {
        reset();ps3Command={0,0,true,false};now=1001;
        std::vector<uint8_t> hi={VERSION,VERSION,0,0,0,0};put32(hi.data()+2,CAPABILITIES);receive(HELLO,hi);
        const uint32_t attempts=wheelAttempts, sentBefore=wheelSent;
        Serial.txSpace=0;now+=20;loop();
        assert(wheelAttempts==attempts+1 && wheelSent==sentBefore && wheelTxDropped==1);
        assert(txDropped>=1 && controller.mode==basesafety::IDLE);
        Serial.txSpace=256;now+=20;loop();assert(wheelSent==sentBefore+1);
        receive(LINK_DIAGNOSTICS,{});
        unsigned reports=0;
        for(const auto& p:packets())if(p.type==LINK_DIAGNOSTICS) {
            ++reports;assert(p.size==20);
            assert(get32(p.payload)==wheelAttempts && get32(p.payload+4)==wheelSent);
            assert(get32(p.payload+8)==1 && get32(p.payload+12)==txDropped);
            assert(get32(p.payload+16)==maxLoopGapMs);
        }
        assert(reports==1 && controller.mode==basesafety::IDLE);
        receive(LINK_DIAGNOSTICS,{});now+=999;loop();
        unsigned count=0;for(const auto& p:packets())count+=p.type==LINK_DIAGNOSTICS;
        assert(count==1);now+=1;loop();
        count=0;for(const auto& p:packets())count+=p.type==LINK_DIAGNOSTICS;
        assert(count==2);
        Packet replay;replay.type=LINK_DIAGNOSTICS;replay.session=7;replay.sequence=sequence;
        uint8_t frame[MAX_ENCODED];const size_t length=encode(replay,frame);
        Serial.input.insert(Serial.input.end(),frame,frame+length);now+=1000;loop();
        assert(!diagnosticsPending);
        replay.session=99;replay.sequence=sequence+1;const size_t other=encode(replay,frame);
        Serial.input.insert(Serial.input.end(),frame,frame+other);loop();assert(!diagnosticsPending);
        auto arm=[&]() {
            reset();ps3Command={0,0,true,false};now=101;receive(HELLO,hi);
            std::vector<uint8_t> hb(5);put32(hb.data(),BASE_GEOMETRY_ID);hb[4]=1;receive(HEARTBEAT,hb);
            std::vector<uint8_t> request(5);request[0]=basesafety::AUTO;put32(request.data()+1,123);
            now=102;receive(MODE_REQUEST,request);assert(controller.mode==basesafety::AUTO);
            std::vector<uint8_t> cmd(8);put32(cmd.data(),123);put16(cmd.data()+4,50);
            now=103;receive(CMD_VEL,cmd);return cmd;
        };
        auto command=arm();
        for(now=123;now<=423;now+=20) {
            std::vector<uint8_t> hb(5);put32(hb.data(),BASE_GEOMETRY_ID);hb[4]=1;receive(HEARTBEAT,hb);
            receive(LINK_DIAGNOSTICS,{});
        }
        assert(controller.mode==basesafety::IDLE && controller.reason==basesafety::COMMAND_TIMEOUT);
        command=arm();
        for(now=123;now<=423;now+=20) {receive(CMD_VEL,command);receive(LINK_DIAGNOSTICS,{});}
        assert(controller.mode==basesafety::IDLE && controller.reason==basesafety::HEARTBEAT_TIMEOUT);
        std::cout<<"PASS: full TX buffer counted without blocking; optional diagnostics rate limited; wheel payload unchanged\n";
        return 0;
    }
    std::cout<<"PASS: binary loop recording migration, retries, late/replayed ACKs, LED and telemetry\n";
}

#include <Arduino.h>
#include <esp_system.h>
#include "config.h"
#include "motor.h"
#include "encoder.h"
#include "wheel_control.h"
#include "ps3_control.h"
#include "base_safety.h"
#include "record_state.h"

static basesafety::Controller controller;
static basewire::Decoder decoder;
static RecordState recorder;
static bool ready=false;
static uint32_t bootId=0, txSequence=0, wheelAt=0, statusAt=0, helloAt=0;
static uint8_t recordAck=0;
// Optional diagnostics query; does not change wheel/status packet layouts.
static uint32_t wheelAttempts=0, wheelSent=0, wheelTxDropped=0, txDropped=0;
static uint32_t lastLoopAt=0, maxLoopGapMs=0, diagnosticsAt=0;
static bool diagnosticsPending=false;

static int16_t centiRpm(float rpm) {
    if(!isfinite(rpm)) return 0;
    return int16_t(lroundf(fmaxf(-32767.f,fminf(32767.f,rpm*100.f))));
}

static void send(uint8_t kind, const uint8_t* payload, size_t size) {
    basewire::Packet p;
    p.type=kind;p.size=size;p.sequence=++txSequence;p.session=bootId;p.uptime=millis();
    memcpy(p.payload,payload,size);
    uint8_t bytes[basewire::MAX_ENCODED];
    const size_t length=basewire::encode(p,bytes);
    // Never block the control loop waiting for a diagnostic/telemetry write.
    const bool wheel=kind==basewire::WHEEL_STATE;
    if(wheel) ++wheelAttempts;
    const bool written=Serial.availableForWrite()>=int(length) && Serial.write(bytes,length)==length;
    if(written) {if(wheel) ++wheelSent;}
    else {++txDropped;if(wheel) ++wheelTxDropped;}
}

void setup() {
    motorInit(); encoderInit();
    pinMode(RECORD_STATUS_LED_PIN,OUTPUT);digitalWrite(RECORD_STATUS_LED_PIN,LOW);
    Serial.begin(460800);
    bootId=esp_random();if(!bootId) bootId=1;
    const bool speedReady=speedControlInit();
    ps3ControlInit(); // Optional manual controller; AUTO does not require Bluetooth.
    ready=speedReady;
}

// Keep the stage order and the single loop timestamp below unchanged.
static void receiveUart(uint32_t now) {
    basewire::Packet packet;
    // Bound UART work even when a cable/peer produces an uninterrupted stream.
    for(unsigned budget=0; budget<256 && Serial.available()>0; ++budget) {
        if(decoder.feed(uint8_t(Serial.read()),packet)) {
            if(packet.type==basewire::LINK_DIAGNOSTICS) {
                // Diagnostic requests never renew command/heartbeat consent.
                if(controller.diagnosticsRequest(packet,now))
                    diagnosticsPending=true;
            } else if(controller.recordAck(packet,now)) recordAck=packet.payload[0];
            else controller.packet(packet,now);
        }
    }
}

static basesafety::Inputs updateControlState(uint32_t now, const Ps3DriveCommand& ps3) {
    const WheelSpeedState before=speedControlRead();
    basesafety::Inputs input;
    input.connected=ps3.connected;input.locked=ps3.locked;input.manual=ps3.manualRequested;
    input.start=ps3ControlTakeStartEvent();input.emergency=ps3ControlTakeEmergencyEvent();
    input.fault=!ready || before.fault;
    input.recording=recorder.busy();
    input.leftRpm=ps3.leftRpm;input.rightRpm=ps3.rightRpm;
    input.leftMeasured=before.leftMeasuredRpm;input.rightMeasured=before.rightMeasuredRpm;
    // A fault is acknowledged locally with START at rest; never over UART.
    if(before.fault && input.start && ps3.connected && !ps3.locked && !input.manual &&
       fabsf(before.leftMeasuredRpm)<=3 && fabsf(before.rightMeasuredRpm)<=3) {
        speedControlClearFault();input.fault=!ready || speedControlRead().fault;
    }
    const basesafety::Mode previous=controller.mode;
    const bool wasHandover=controller.handoverActive();
    controller.tick(now,input);
    if((previous!=controller.mode && !controller.handoverActive()) ||
       (wasHandover && !controller.handoverActive())) speedControlStop();
    return input;
}

static WheelSpeedState controlWheels(uint32_t now, const basesafety::Inputs& input) {
    if(controller.mode==basesafety::AUTO || controller.mode==basesafety::MANUAL)
        speedControlSetTargets(controller.left,controller.right);
    else speedControlStop();
    speedControlUpdate();
    const WheelSpeedState state=speedControlRead();
    if(state.fault) {
        basesafety::Inputs fault=input;fault.fault=true;controller.tick(now,fault);
        speedControlStop();ps3ControlEmergencyStop();
    }
    return state;
}

static void updateRecording(uint32_t now) {
    const bool recordStart=ps3ControlTakeRecordStartEvent();
    const uint8_t recordEvent=recorder.update(now,recordStart && controller.mode!=basesafety::AUTO,
                                            ps3ControlTakeRecordStopEvent(),recordAck);
    recordAck=0;
    if(recordEvent) send(basewire::RECORD_CONTROL,&recordEvent,1);
    digitalWrite(RECORD_STATUS_LED_PIN,recorder.led()?HIGH:LOW);
}

static void publishTelemetry(uint32_t now, const Ps3DriveCommand& ps3, const WheelSpeedState& state) {
    const uint8_t flags=(ps3.connected?1:0)|(ps3.locked?2:0)|(state.fault?4:0)|
                        (controller.pending?8:0)|(recorder.led()?16:0)|(recorder.busy()?32:0)|
                        (controller.negotiated?64:0)|(controller.handoverActive()?128:0);
    if(now-helloAt>=(controller.negotiated?1000u:100u)) {
        helloAt=now;uint8_t p[6]={basewire::VERSION,basewire::VERSION};
        basewire::put32(p+2,basewire::CAPABILITIES);send(basewire::HELLO,p,sizeof(p));
    }
    if(now-statusAt>=100) {
        statusAt=now;
        uint8_t p[16];basewire::put32(p,BASE_GEOMETRY_ID);basewire::put32(p+4,controller.session);
        basewire::put32(p+8,controller.nonce);p[12]=controller.mode;p[13]=flags;
        basewire::put16(p+14,controller.reason);send(basewire::MODE_STATUS,p,sizeof(p));
    }
    if(now-wheelAt>=20) {
        wheelAt=now;const EncoderCounts count=encoderReadCounts();
        uint8_t p[20];basewire::put32(p,uint32_t(count.left));basewire::put32(p+4,uint32_t(count.right));
        basewire::put16(p+8,centiRpm(state.leftMeasuredRpm));
        basewire::put16(p+10,centiRpm(state.rightMeasuredRpm));
        basewire::put16(p+12,centiRpm(state.leftTargetRpm));
        basewire::put16(p+14,centiRpm(state.rightTargetRpm));
        p[16]=controller.mode;p[17]=flags;basewire::put16(p+18,controller.reason);
        send(basewire::WHEEL_STATE,p,sizeof(p));
    }
    if(diagnosticsPending && now-diagnosticsAt>=1000) {
        diagnosticsPending=false;diagnosticsAt=now;
        uint8_t p[20];basewire::put32(p,wheelAttempts);basewire::put32(p+4,wheelSent);
        basewire::put32(p+8,wheelTxDropped);basewire::put32(p+12,txDropped);
        basewire::put32(p+16,maxLoopGapMs);send(basewire::LINK_DIAGNOSTICS,p,sizeof(p));
    }
}

void loop() {
    const uint32_t now=millis();
    if(lastLoopAt && now-lastLoopAt>maxLoopGapMs) maxLoopGapMs=now-lastLoopAt;
    lastLoopAt=now;
    receiveUart(now);
    const Ps3DriveCommand ps3=ps3ControlRead();
    const basesafety::Inputs input=updateControlState(now,ps3);
    const WheelSpeedState state=controlWheels(now,input);
    updateRecording(now);
    publishTelemetry(now,ps3,state);
}

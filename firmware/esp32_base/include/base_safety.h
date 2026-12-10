#pragma once
#include <math.h>
#include "base_geometry.h"
#include "base_protocol.h"

namespace basesafety {
enum Mode : uint8_t { IDLE=0, MANUAL=1, AUTO=2, ESTOP=3 };
enum Reason : uint16_t { OK=0, COMMAND_TIMEOUT=1, HEARTBEAT_TIMEOUT=2,
    PS3_LOST=3, PS3_TAKEOVER=4, EMERGENCY=5, MOTOR_FAULT=6,
    PERMIT_REVOKED=7, NEW_SESSION=8, GEOMETRY_MISMATCH=9, CONTROL_LATE=10, PROTOCOL_MISMATCH=11 };
constexpr uint32_t CMD_TIMEOUT_MS=300, HEARTBEAT_TIMEOUT_MS=300, ARM_TIMEOUT_MS=5000;
// Stage 0-2 intentionally retains the measured RECORD operating envelope.
// Faster AUTO profiles are enabled only after stage 4 motor characterization.
constexpr float AUTO_MAX_RPM=30.f, AUTO_ACCEL_RPM_S=30.f;
struct Inputs {
    bool connected=false, locked=true, manual=false, start=false, emergency=false, fault=false, recording=false;
    float leftRpm=0, rightRpm=0, leftMeasured=0, rightMeasured=0;
};
class Controller {
    uint32_t sequence=0, heartbeatAt=0, commandAt=0, armedAt=0, requestAt=0;
    uint32_t lastTick=0, stillSince=0;
    uint32_t estopAt=0;
    bool haveSequence=false, haveHeartbeat=false, haveCommand=false, permit=false;
    bool manualTakeover=false, still=false;
    uint32_t lastRequestedNonce=0;
    float desiredLeft=0, desiredRight=0;
    void leave(Reason why) {
        mode=IDLE; reason=why; nonce=0; pending=false; haveCommand=false; manualTakeover=false;
        left=right=desiredLeft=desiredRight=0;
    }
    void expire(uint32_t now) {
        if(pending && now-requestAt>=ARM_TIMEOUT_MS) {pending=false;nonce=0;}
        if(mode!=AUTO && !pending) return;
        if(!haveHeartbeat || now-heartbeatAt>=HEARTBEAT_TIMEOUT_MS) leave(HEARTBEAT_TIMEOUT);
        else if(!permit) leave(PERMIT_REVOKED);
        else if(mode==AUTO && now-(haveCommand?commandAt:armedAt)>=CMD_TIMEOUT_MS) leave(COMMAND_TIMEOUT);
    }
public:
    Mode mode=IDLE; Reason reason=OK;
    uint32_t session=0, nonce=0;
    bool pending=false, negotiated=false;
    float left=0, right=0;
    bool handoverActive() const { return manualTakeover; }
    bool diagnosticsRequest(const basewire::Packet& p, uint32_t now) {
        expire(now);
        if(p.type!=basewire::LINK_DIAGNOSTICS || p.size!=0 || !negotiated ||
           p.session!=session || !session ||
           (haveSequence && !basewire::newer(p.sequence,sequence))) return false;
        sequence=p.sequence;haveSequence=true;
        return true; // Never renew heartbeat, command, permit or arming leases.
    }
    void packet(const basewire::Packet& p, uint32_t now) {
        expire(now);
        const bool heartbeat=p.type==basewire::HEARTBEAT && p.size==5 && p.session!=0;
        if(p.session!=session) {
            if(!heartbeat) return;
            const Mode old=mode;
            leave(NEW_SESSION); if(old==ESTOP) mode=ESTOP; else if(old==MANUAL) mode=MANUAL;
            session=p.session; haveSequence=false; permit=false; haveHeartbeat=false;
            negotiated=false;
            lastRequestedNonce=0;
        }
        if(!session || (haveSequence && !basewire::newer(p.sequence,sequence))) return;
        // Validate packet shape before consuming sequence/freshness.
        if(!heartbeat && !(p.type==basewire::CMD_VEL && p.size==8) &&
           !(p.type==basewire::HELLO && p.size==6) &&
           !(p.type==basewire::MODE_REQUEST && p.size==5)) return;
        sequence=p.sequence; haveSequence=true;
        if(p.type==basewire::HELLO) {
            constexpr uint32_t required=basewire::CAP_AUTO_SAFETY|basewire::CAP_REMOTE_AUTO_ARM;
            negotiated=p.payload[0]<=basewire::VERSION && basewire::VERSION<=p.payload[1] &&
                       (basewire::get32(p.payload+2)&required)==required;
            if(!negotiated && (mode==AUTO || pending)) leave(PROTOCOL_MISMATCH);
        } else if(heartbeat) {
            if(basewire::get32(p.payload)!=BASE_GEOMETRY_ID) {
                permit=false;
                if(mode==AUTO || pending) leave(GEOMETRY_MISMATCH);
                return;
            }
            heartbeatAt=now;haveHeartbeat=true;permit=p.payload[4]==1 && negotiated;
            if(!permit && (mode==AUTO || pending)) leave(PERMIT_REVOKED);
        } else if(p.type==basewire::MODE_REQUEST) {
            if(p.payload[0]==ESTOP) {
                leave(EMERGENCY);mode=ESTOP;estopAt=now;
            } else if(p.payload[0]==IDLE) {
                const Mode old=mode;
                leave(PERMIT_REVOKED);
                if(old==ESTOP) mode=ESTOP; else if(old==MANUAL) mode=MANUAL;
            } else if(p.payload[0]==AUTO && mode!=AUTO && mode!=ESTOP && !manualTakeover &&
                      permit && haveHeartbeat && now-heartbeatAt<HEARTBEAT_TIMEOUT_MS) {
                const uint32_t requested=basewire::get32(p.payload+1);
                // A button request has one nonce; retries cannot renew consent.
                if(requested && requested!=lastRequestedNonce) {
                    pending=true; nonce=requested; requestAt=now;
                    lastRequestedNonce=requested;
                }
            }
        } else if(mode==AUTO && basewire::get32(p.payload)==nonce) {
            const float v=int16_t(basewire::get16(p.payload+4))*.001f;
            const float w=int16_t(basewire::get16(p.payload+6))*.001f;
            if(v<0 || v>.11f || fabsf(w)>1.f) return;
            const float factor=60.f/(2.f*3.14159265359f*BASE_WHEEL_RADIUS_M);
            desiredLeft=(v-w*BASE_WHEEL_TRACK_M*.5f)*factor;
            desiredRight=(v+w*BASE_WHEEL_TRACK_M*.5f)*factor;
            const float maximum=fmaxf(fabsf(desiredLeft),fabsf(desiredRight));
            if(maximum>AUTO_MAX_RPM) {
                desiredLeft*=AUTO_MAX_RPM/maximum; desiredRight*=AUTO_MAX_RPM/maximum;
            }
            commandAt=now; haveCommand=true;
        }
    }
    bool recordAck(const basewire::Packet& p, uint32_t now) {
        expire(now);
        if(!session || p.session!=session || p.type!=basewire::RECORD_STATUS || p.size!=1 ||
           p.payload[0]<basewire::REC_STARTED || p.payload[0]>basewire::REC_ERROR ||
           (haveSequence && !basewire::newer(p.sequence,sequence))) return false;
        sequence=p.sequence;haveSequence=true;return true;
    }
    void tick(uint32_t now, const Inputs& input) {
        const uint32_t dt=now-lastTick;
        if((mode==AUTO || manualTakeover) && lastTick && dt>100) {
            leave(CONTROL_LATE); lastTick=now; return;
        }
        lastTick=now;
        const bool stopped=fabsf(input.leftMeasured)<=3.f && fabsf(input.rightMeasured)<=3.f;
        if(!stopped) still=false;
        else if(!still) {still=true;stillSince=now;}
        const bool stationary=still && now-stillSince>=100;
        expire(now);
        if(input.emergency || input.fault || !isfinite(input.leftMeasured) || !isfinite(input.rightMeasured)) {
            leave(input.emergency?EMERGENCY:MOTOR_FAULT);mode=ESTOP;estopAt=now;return;
        }
        if(mode==ESTOP) {
            left=right=0;
            if(now!=estopAt && input.start && input.connected && !input.locked && !input.manual && stationary) leave(OK);
            return;
        }
        const bool manualReady=input.connected && !input.locked;
        // AUTO uses the host permit/watchdogs; PS3 is an optional manual input.
        // Loss of manual control must still stop MANUAL, including a handover.
        if(!manualReady && mode!=AUTO && !pending) {
            leave(PS3_LOST); manualTakeover=false; return;
        }
        if(mode==AUTO && input.recording) {leave(PERMIT_REVOKED);return;}
        if(mode==AUTO && input.connected && (input.manual || input.start)) {
            const float oldLeft=left, oldRight=right;
            leave(PS3_TAKEOVER); mode=MANUAL; manualTakeover=true;
            left=oldLeft;right=oldRight;
        }
        if(pending) {
            // RViz supplies consent. Check stillness again at the motor controller;
            // reject a moving/manual request instead of arming later after it stops.
            const bool neutralTargets=isfinite(input.leftRpm) && isfinite(input.rightRpm) &&
                fabsf(input.leftRpm)<.01f && fabsf(input.rightRpm)<.01f &&
                fabsf(left)<.01f && fabsf(right)<.01f;
            const bool manualConflict=input.connected && (input.start || input.manual);
            if(!manualTakeover && !manualConflict && !input.recording && stationary && neutralTargets) {
                mode=AUTO; reason=OK; pending=false; haveCommand=false; armedAt=now;
                left=right=desiredLeft=desiredRight=0; manualTakeover=false;
            } else {
                leave(PERMIT_REVOKED);
            }
        }
        if(mode==AUTO || manualTakeover) {
            const float step=AUTO_ACCEL_RPM_S*(dt>20?20:dt)*.001f;
            const float change=fmaxf(fabsf(desiredLeft-left),fabsf(desiredRight-right));
            const float ratio=change>step && change>0 ? step/change : 1.f;
            left+=(desiredLeft-left)*ratio; right+=(desiredRight-right)*ratio;
            if(manualTakeover && fabsf(left)<.001f && fabsf(right)<.001f && stationary) {
                manualTakeover=false;left=right=0;
            }
        } else {
            manualTakeover=false;
            if(mode!=MANUAL && !input.manual && !input.start) {left=right=0;return;}
            mode=MANUAL;reason=OK;
            // The existing PS3 mapping and PI profile remain unchanged.
            left=input.leftRpm; right=input.rightRpm;
        }
    }
};
} // namespace basesafety

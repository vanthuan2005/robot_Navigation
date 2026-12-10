#pragma once
#include <stdint.h>
#include "base_protocol.h"

// The legacy Triangle/Square/ACK behavior, transported as binary messages.
class RecordState {
    bool recording=false, starting=false, stopping=false;
    uint32_t startAt=0, retryAt=0;
public:
    bool led() const { return recording; }
    bool busy() const { return recording || starting || stopping; }
    uint8_t update(uint32_t now, bool start, bool stop, uint8_t ack=0) {
        using namespace basewire;
        uint8_t event=0;
        if(stop) {starting=false;stopping=true;retryAt=now;event=REC_STOP;}
        else if(start && !recording && !starting && !stopping) {
            starting=true;startAt=retryAt=now;event=REC_START;
        }
        if(ack==REC_STARTED) {
            if(!starting && !recording) stopping=true;
            recording=true;starting=false;
            if(stopping) {event=REC_STOP;retryAt=now;}
        } else if(ack==REC_SAVED || ack==REC_ERROR) {
            recording=starting=stopping=false;retryAt=0;
        }
        if(starting && now-startAt>=30000) {
            starting=false;stopping=true;retryAt=now;event=REC_STOP;
        }
        if((starting || stopping) && now-retryAt>=1000) {
            retryAt=now;event=stopping?REC_STOP:REC_START;
        }
        return event;
    }
};

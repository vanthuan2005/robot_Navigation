#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace basewire {
constexpr uint8_t VERSION = 1;
constexpr uint32_t CAP_TELEMETRY=1, CAP_RECORD=2, CAP_AUTO_SAFETY=4;
constexpr uint32_t CAP_REMOTE_AUTO_ARM=8;
constexpr uint32_t CAP_PS3_OPTIONAL=16;
constexpr uint32_t CAPABILITIES=CAP_TELEMETRY|CAP_RECORD|CAP_AUTO_SAFETY|CAP_REMOTE_AUTO_ARM|CAP_PS3_OPTIONAL;
constexpr size_t HEADER = 16, MAX_PAYLOAD = 64, MAX_RAW = HEADER + MAX_PAYLOAD + 2;
constexpr size_t MAX_ENCODED = MAX_RAW + 2;
enum Type : uint8_t { HEARTBEAT=1, CMD_VEL=2, MODE_REQUEST=3, MODE_STATUS=4,
                     WHEEL_STATE=5, RECORD_CONTROL=6, RECORD_STATUS=7, HELLO=8,
                     LINK_DIAGNOSTICS=9 };
enum Record : uint8_t { REC_START=1, REC_STOP=2, REC_STARTED=3, REC_SAVED=4, REC_ERROR=5 };
struct Packet {
    uint8_t type=0;
    uint16_t size=0;
    uint32_t sequence=0, session=0, uptime=0;
    uint8_t payload[MAX_PAYLOAD] = {};
};
inline uint16_t get16(const uint8_t* p) { return uint16_t(p[0]) | uint16_t(p[1])<<8; }
inline uint32_t get32(const uint8_t* p) { return uint32_t(p[0]) | uint32_t(p[1])<<8 | uint32_t(p[2])<<16 | uint32_t(p[3])<<24; }
inline void put16(uint8_t* p, uint16_t v) { p[0]=v; p[1]=v>>8; }
inline void put32(uint8_t* p, uint32_t v) { for (int i=0;i<4;++i) p[i]=v>>(i*8); }
inline bool newer(uint32_t value, uint32_t previous) {
    const uint32_t delta=value-previous;
    return delta != 0 && delta < 0x80000000u;
}
inline uint16_t crc16(const uint8_t* data, size_t length) {
    uint16_t crc=0xffff;
    for(size_t i=0;i<length;++i) {
        crc ^= uint16_t(data[i])<<8;
        for(int b=0;b<8;++b) crc=(crc&0x8000) ? uint16_t((crc<<1)^0x1021) : uint16_t(crc<<1);
    }
    return crc;
}
inline size_t encode(const Packet& p, uint8_t* output) {
    if(p.size>MAX_PAYLOAD) return 0;
    uint8_t raw[MAX_RAW]={VERSION,p.type};
    put16(raw+2,p.size); put32(raw+4,p.sequence); put32(raw+8,p.session); put32(raw+12,p.uptime);
    memcpy(raw+HEADER,p.payload,p.size);
    put16(raw+HEADER+p.size,crc16(raw,HEADER+p.size));
    const size_t size=HEADER+p.size+2;
    size_t codeAt=0, write=1; uint8_t code=1;
    for(size_t i=0;i<size;++i) {
        if(raw[i]==0) { output[codeAt]=code; codeAt=write++; code=1; }
        else { output[write++]=raw[i]; ++code; }
    }
    output[codeAt]=code; output[write++]=0;
    return write;
}
inline bool decode(const uint8_t* input, size_t size, Packet& p) {
    uint8_t raw[MAX_RAW]; size_t read=0, write=0;
    if(size==0 || size>=MAX_ENCODED) return false;
    while(read<size) {
        const uint8_t code=input[read++];
        if(!code || read+code-1>size) return false;
        for(unsigned n=1;n<code;++n) {
            if(write>=MAX_RAW || input[read]==0) return false;
            raw[write++]=input[read++];
        }
        if(code!=255 && read<size) { if(write>=MAX_RAW) return false; raw[write++]=0; }
    }
    if(write<HEADER+2 || raw[0]!=VERSION) return false;
    const uint16_t payload=get16(raw+2);
    if(payload>MAX_PAYLOAD || write!=HEADER+payload+2 || crc16(raw,write-2)!=get16(raw+write-2)) return false;
    p.type=raw[1]; p.size=payload; p.sequence=get32(raw+4); p.session=get32(raw+8); p.uptime=get32(raw+12);
    memcpy(p.payload,raw+HEADER,payload); return true;
}
class Decoder {
    uint8_t bytes[MAX_ENCODED]; size_t size=0; bool discard=false;
public:
    bool feed(uint8_t byte, Packet& packet) {
        if(byte==0) { const bool ok=!discard && decode(bytes,size,packet); size=0; discard=false; return ok; }
        if(!discard) { if(size>=MAX_ENCODED-1) {discard=true;size=0;} else bytes[size++]=byte; }
        return false;
    }
};
} // namespace basewire

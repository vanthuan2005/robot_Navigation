"""Binary contract shared with firmware/base_protocol.h; no ROS dependency."""
from dataclasses import dataclass
from enum import IntEnum
import struct

VERSION, MAX_PAYLOAD = 1, 64
CAP_TELEMETRY, CAP_RECORD, CAP_AUTO_SAFETY = 1, 2, 4
CAP_REMOTE_AUTO_ARM = 8
CAP_PS3_OPTIONAL = 16
CAPABILITIES = CAP_TELEMETRY|CAP_RECORD|CAP_AUTO_SAFETY|CAP_REMOTE_AUTO_ARM|CAP_PS3_OPTIONAL
HEADER = struct.Struct('<BBHIII')
MAX_ENCODED = HEADER.size+MAX_PAYLOAD+4


class Type(IntEnum):
    HEARTBEAT=1
    CMD_VEL=2
    MODE_REQUEST=3
    MODE_STATUS=4
    WHEEL_STATE=5
    RECORD_CONTROL=6
    RECORD_STATUS=7
    HELLO=8
    LINK_DIAGNOSTICS=9


class Mode(IntEnum):
    IDLE=0
    MANUAL=1
    AUTO=2
    ESTOP=3


class Record(IntEnum):
    START=1
    STOP=2
    STARTED=3
    SAVED=4
    ERROR=5


def crc16(data):
    value=0xffff
    for byte in data:
        value ^= byte<<8
        for _ in range(8):
            value=((value<<1)^0x1021 if value&0x8000 else value<<1)&0xffff
    return value


def newer(value, previous):
    return 0 < (value-previous)&0xffffffff < 0x80000000


def cobs_encode(data):
    output=bytearray([0]); index=0; code=1
    for byte in data:
        if byte==0:
            output[index]=code; index=len(output); output.append(0); code=1
        else:
            output.append(byte); code+=1
            if code==255:
                output[index]=code; index=len(output); output.append(0); code=1
    output[index]=code
    return bytes(output)


def cobs_decode(data):
    output=bytearray(); index=0
    while index<len(data):
        code=data[index]; index+=1
        if not code or index+code-1>len(data):
            raise ValueError('Invalid COBS')
        block=data[index:index+code-1]
        if 0 in block:
            raise ValueError('Zero inside COBS')
        output.extend(block); index+=code-1
        if code!=255 and index<len(data):
            output.append(0)
    return bytes(output)


@dataclass(frozen=True)
class Packet:
    type: int
    sequence: int
    session: int
    uptime: int
    payload: bytes=b''

    def encode(self):
        if len(self.payload)>MAX_PAYLOAD:
            raise ValueError('Oversize payload')
        raw=HEADER.pack(VERSION,self.type,len(self.payload),self.sequence,self.session,self.uptime)+self.payload
        return cobs_encode(raw+struct.pack('<H',crc16(raw)))+b'\0'

    @classmethod
    def decode(cls, data):
        if not data or len(data)>=MAX_ENCODED:
            raise ValueError('Invalid frame size')
        raw=cobs_decode(data)
        if len(raw)<HEADER.size+2:
            raise ValueError('Truncated frame')
        version,kind,size,seq,session,uptime=HEADER.unpack_from(raw)
        if version!=VERSION or size>MAX_PAYLOAD or len(raw)!=HEADER.size+size+2:
            raise ValueError('Invalid header')
        if crc16(raw[:-2])!=struct.unpack_from('<H',raw,len(raw)-2)[0]:
            raise ValueError('CRC mismatch')
        return cls(kind,seq,session,uptime,raw[HEADER.size:-2])


class Decoder:
    def __init__(self):
        self.buffer=bytearray(); self.discard=False; self.errors=0
        self.error_kinds={}; self.last_error=None

    def invalid(self, reason, data):
        self.errors+=1
        self.error_kinds[reason]=self.error_kinds.get(reason,0)+1
        self.last_error=dict(reason=reason, encoded_size=len(data), encoded_prefix_hex=bytes(data[:64]).hex())

    def feed(self, data):
        packets=[]
        for byte in data:
            if byte==0:
                if self.buffer and not self.discard:
                    try:
                        packets.append(Packet.decode(bytes(self.buffer)))
                    except ValueError as error:
                        self.invalid(str(error), self.buffer)
                self.buffer.clear(); self.discard=False
            elif not self.discard:
                if len(self.buffer)>=MAX_ENCODED-1:
                    self.invalid('Oversize encoded frame', self.buffer)
                    self.buffer.clear(); self.discard=True
                else:
                    self.buffer.append(byte)
        return packets

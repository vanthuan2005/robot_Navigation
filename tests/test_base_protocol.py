"""Fault-oriented transport/host tests plus C++/Python wire interoperability."""
import importlib.util
import json
import os
from pathlib import Path
import random
import socket
import struct
import subprocess
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[1]
SCRIPTS=ROOT/'ros2_ws/src/rn_base/scripts'
sys.path.insert(0,str(SCRIPTS))
from base_protocol import CAPABILITIES, CAP_PS3_OPTIONAL, VERSION, Decoder,Mode,Packet,Record,Type,cobs_encode,cobs_decode,crc16,newer
from base_host import HELLO, LINK_DIAGNOSTICS, HostPolicy,SerialPort,STATUS


class WireTest(unittest.TestCase):
    def test_decoder_distinguishes_crc_and_framing_without_accepting_bad_data(self):
        packet=Packet(Type.WHEEL_STATE,1,42,100,b'wheel')
        raw=bytearray(cobs_decode(packet.encode()[:-1]));raw[-1]^=1
        decoder=Decoder()
        self.assertEqual(decoder.feed(cobs_encode(raw)+b'\0'),[])
        self.assertEqual(decoder.error_kinds,{'CRC mismatch':1})
        self.assertEqual(decoder.feed(b'\x05\x01\0'),[])
        self.assertEqual(decoder.error_kinds['Invalid COBS'],1)
        self.assertEqual(decoder.errors,2)
        self.assertEqual(decoder.last_error['encoded_prefix_hex'],'0501')
        self.assertEqual(decoder.feed(packet.encode()),[packet])

    @classmethod
    def setUpClass(cls):
        cls.tmp=tempfile.TemporaryDirectory()
        cls.harness=Path(cls.tmp.name)/'harness'
        subprocess.run(['g++','-std=c++17','-Wall','-Wextra','-Werror','-fsanitize=undefined',
                        '-I'+str(ROOT/'firmware/esp32_base/include'),
                        str(ROOT/'firmware/esp32_base/test/base_v2/harness.cpp'),'-o',str(cls.harness)],check=True)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_native_safety_invariants(self):
        subprocess.run([str(self.harness)],check=True,capture_output=True)

    def test_cpp_and_python_have_identical_frames_including_zeros(self):
        rng=random.Random(73)
        packets=[Packet(Type.CMD_VEL,i,0xffffffff,i*100,bytes(rng.randrange(256) for _ in range(i%65))) for i in range(260)]
        frames=[p.encode() for p in packets]
        result=subprocess.run([str(self.harness),'--echo'],input='\n'.join(f.hex() for f in frames)+'\n',
                              capture_output=True,text=True,check=True)
        self.assertEqual(result.stdout.splitlines(),[f.hex() for f in frames])
        decoder=Decoder()
        self.assertEqual(decoder.feed(b''.join(frames)),packets)

    def test_crc_vector_corruption_and_stream_resynchronization(self):
        self.assertEqual(crc16(b'123456789'),0x29b1)
        packet=Packet(Type.HEARTBEAT,1,7,99,b'\x00abc\x00')
        frame=packet.encode()
        for index in range(len(frame)-1):
            damaged=bytearray(frame);damaged[index]^=0x10
            decoder=Decoder()
            self.assertEqual(decoder.feed(bytes(damaged)+frame),[packet])
        decoder=Decoder()
        self.assertEqual(decoder.feed(b'x'*10000+b'\0'+frame),[packet])
        self.assertLessEqual(len(decoder.buffer),84)

    def test_shared_golden_vectors_and_seeded_noisy_stream(self):
        vectors=json.loads((ROOT/'firmware/esp32_base/test/base_v2/wire_vectors.json').read_text())
        frames=[]
        for row in vectors:
            frame=bytes.fromhex(row['frame_hex']);frames.append(frame)
            packet=Packet(row['type'],row['sequence'],row['session'],row['uptime'],bytes.fromhex(row['payload_hex']))
            self.assertEqual(packet.encode(),frame)
        rng=random.Random(20261205)
        streams=[]
        for _ in range(300):
            frame=rng.choice(frames)
            # Garbage/truncated frame must be discarded before the valid delimiter-framed packet.
            noise=bytes(rng.randrange(1,256) for _ in range(rng.randrange(200)))
            stream=noise+b'\0'+frame[:rng.randrange(len(frame))]+b'\0'+frame
            streams.append(stream)
            self.assertEqual(Decoder().feed(stream)[-1].encode(),frame)
        result=subprocess.run([str(self.harness),'--echo'],input='\n'.join(s.hex() for s in streams)+'\n',
                              capture_output=True,text=True,check=True)
        self.assertEqual(result.stdout.splitlines(),[Decoder().feed(s)[-1].encode().hex() for s in streams])

    def test_fragmentation_and_sequence_wrap(self):
        packet=Packet(Type.MODE_REQUEST,0,1,0,b'\2\0\0\0\1')
        decoder=Decoder();received=[]
        for byte in packet.encode():
            received.extend(decoder.feed(bytes([byte])))
        self.assertEqual(received,[packet])
        self.assertTrue(newer(0,0xffffffff));self.assertFalse(newer(0,0));self.assertFalse(newer(7,8))

    def test_reject_length_version_and_oversize(self):
        for raw in (b'',b'\0',b'\2'*17):
            with self.assertRaises(ValueError):Packet.decode(cobs_encode(raw))
        with self.assertRaises(ValueError):Packet(1,1,1,1,b'x'*65).encode()


class HostDeadmanTest(unittest.TestCase):
    def test_optional_ps3_requires_firmware_capability(self):
        self.status(1.01,Mode.IDLE,flags=64|2)
        self.assertTrue(self.host.request_auto(1.02))
        self.host.cancel()
        self.hello(1.03,capabilities=CAPABILITIES & ~CAP_PS3_OPTIONAL)
        self.status(1.04,Mode.IDLE,flags=64|2)
        self.assertFalse(self.host.request_auto(1.05))
        self.status(1.06,Mode.IDLE,flags=65)
        self.assertTrue(self.host.request_auto(1.07))

    def test_optional_ps3_still_blocks_estop_fault_recording_and_handover(self):
        for mode,flags in [(Mode.ESTOP,64|2),(Mode.IDLE,64|4),(Mode.IDLE,64|32),(Mode.MANUAL,64|128)]:
            self.setUp();self.status(1.01,mode,flags=flags)
            self.assertFalse(self.host.request_auto(1.02))
        self.host.disconnect()
        self.assertFalse(self.host.ps3_optional)

    def setUp(self):
        self.host=HostPolicy(123,enable_auto=True,session=7)
        self.seq=0
        self.hello(0.9)
        self.status(1.,Mode.IDLE)
        self.host.permit_input(True,1.)

    def status(self,now,mode,nonce=0,boot=42,geometry=123,flags=65):
        self.seq+=1
        return self.host.receive(Packet(Type.MODE_STATUS,self.seq,boot,int(now*1000),
            STATUS.pack(geometry,7,nonce,mode,flags,0)),now)

    def hello(self, now, minimum=VERSION, maximum=VERSION, capabilities=CAPABILITIES):
        self.seq+=1
        return self.host.receive(Packet(Type.HELLO,self.seq,42,int(now*1000),
            HELLO.pack(minimum,maximum,capabilities)),now)

    def arm(self):
        self.assertTrue(self.host.request_auto(1.01))
        nonce=self.host.nonce
        self.status(1.02,Mode.AUTO,nonce)
        return nonce

    def test_optional_uart_diagnostics_cannot_renew_safety_leases(self):
        status_at=self.host.status_at;odom_at=self.host.odom_at
        payload=LINK_DIAGNOSTICS.pack(51,50,1,1,22)
        self.seq+=1
        packet=Packet(Type.LINK_DIAGNOSTICS,self.seq,42,2000,payload)
        self.assertTrue(self.host.receive(packet,2.))
        self.assertEqual(self.host.status_at,status_at)
        self.assertEqual(self.host.odom_at,odom_at)
        self.assertFalse(self.host.ready(2.))
        self.assertFalse(self.host.receive(packet,2.01))
        self.assertFalse(self.host.receive(Packet(Type.LINK_DIAGNOSTICS,self.seq+1,99,2000,payload),2.02))
        self.assertFalse(self.host.receive(Packet(Type.LINK_DIAGNOSTICS,self.seq+1,42,2000,payload[:-1]),2.02))

    def test_missing_or_incompatible_hello_blocks_auto(self):
        for minimum,maximum,capabilities in ((2,2,CAPABILITIES),(1,1,2),(1,1,7)):
            self.setUp();self.hello(1.01,minimum,maximum,capabilities)
            self.assertFalse(self.host.request_auto(1.02))
        self.setUp();self.host.protocol_compatible=False
        self.assertFalse(self.host.request_auto(1.02))
        self.setUp();self.status(1.01,Mode.MANUAL,flags=65|128)
        self.assertFalse(self.host.request_auto(1.02))

    def test_auto_requires_fresh_permit_and_explicit_opt_in(self):
        self.host.enable_auto=False
        self.assertFalse(self.host.request_auto(1.01))
        self.host.enable_auto=True
        self.assertFalse(self.host.request_auto(1.25))

    def test_odometry_lease_blocks_and_revokes_auto(self):
        self.host.require_odometry=True
        self.assertFalse(self.host.request_auto(1.01))
        self.host.odometry_input(True,1.01)
        self.arm()
        self.host.command_input(.05,0,1.04)
        self.host.odometry_input(False,1.05)
        self.assertEqual(self.host.nonce,0)
        self.assertEqual(self.host.heartbeat(1.06)[-1],0)
        self.host.odometry_input(True,1.07)
        self.assertEqual(self.host.nonce,0)
        self.host.permit_input(True,1.28);self.status(1.28,Mode.IDLE)
        self.assertFalse(self.host.request_auto(1.28))
        self.host.disconnect()
        self.assertTrue(self.host.require_odometry)
        self.assertFalse(self.host.odom_valid)

    def test_pre_arm_velocity_is_not_used_and_first_command_has_grace(self):
        self.assertFalse(self.host.command_input(.1,0,1.005))
        nonce=self.arm()
        self.assertEqual(self.host.heartbeat(1.03)[-1],1)
        self.assertIsNone(self.host.velocity(1.03))
        self.assertTrue(self.host.command_input(.1,0,1.04))
        self.assertEqual(struct.unpack('<Ihh',self.host.velocity(1.05)),(nonce,100,0))

    def test_heartbeat_cannot_keep_old_velocity_alive(self):
        self.arm();self.host.command_input(.1,0,1.04)
        self.host.permit_input(True,1.24);self.status(1.24,Mode.AUTO,self.host.nonce)
        self.assertEqual(self.host.heartbeat(1.25)[-1],0)
        self.assertIsNone(self.host.velocity(1.25));self.assertEqual(self.host.nonce,0)

    def test_invalid_input_and_missing_local_permit_revoke_auto(self):
        for v,w in ((float('nan'),0),(.2,0),(-.01,0),(.05,float('inf'))):
            self.setUp()
            self.arm();self.assertFalse(self.host.command_input(v,w,1.04));self.assertEqual(self.host.nonce,0)
        self.setUp()
        self.arm();self.host.permit_input(False,1.04);self.assertEqual(self.host.nonce,0)

    def test_reboot_or_session_disconnect_never_rearms(self):
        self.arm();self.host.command_input(.1,0,1.04)
        self.status(1.05,Mode.IDLE,boot=43)
        self.assertEqual(self.host.nonce,0);self.assertFalse(self.host.permit)
        self.host.disconnect();self.assertEqual(self.host.nonce,0);self.assertIsNone(self.host.boot)

    def test_recording_and_geometry_mismatch_block_arming(self):
        self.status(1.01,Mode.MANUAL,flags=1|32)
        self.assertFalse(self.host.request_auto(1.02))
        self.status(1.03,Mode.IDLE,geometry=0)
        self.assertFalse(self.host.request_auto(1.04))

    def test_replayed_status_does_not_refresh_health(self):
        packet=Packet(Type.MODE_STATUS,self.seq,42,1100,STATUS.pack(123,7,0,Mode.IDLE,1,0))
        self.assertFalse(self.host.receive(packet,1.29));self.assertFalse(self.host.ready(1.31))


class LocalTransportTest(unittest.TestCase):
    def test_reopening_serial_discards_old_receive_queue(self):
        master,slave=os.openpty()
        port=None
        try:
            port=SerialPort(os.ttyname(slave))
            os.write(master,b'old-telemetry\0')
            port.close()
            port=SerialPort(os.ttyname(slave))
            self.assertEqual(port.read(),b'')
            os.write(master,b'new-telemetry\0')
            self.assertEqual(port.read(),b'new-telemetry\0')
        finally:
            if port:port.close()
            os.close(master);os.close(slave)


    def test_serial_pty_exclusive_owner_and_bidirectional_bytes(self):
        master,slave=os.openpty()
        try:
            port=SerialPort(os.ttyname(slave))
            try:
                with self.assertRaises(OSError):SerialPort(os.ttyname(slave))
                port.write(b'abc\0');self.assertEqual(os.read(master,4),b'abc\0')
                os.write(master,b'def\0');self.assertEqual(port.read(),b'def\0')
            finally:port.close()
        finally:os.close(master);os.close(slave)




if __name__=='__main__':unittest.main()

"""Host deadman, bounded serial I/O; independent of ROS."""
import fcntl
import math
import os
from pathlib import Path
import secrets
import socket
import stat
import struct
import termios
from collections import deque
from statistics import median

from base_protocol import CAP_AUTO_SAFETY, CAP_REMOTE_AUTO_ARM, CAP_PS3_OPTIONAL, VERSION, Mode, Record, Type, newer

STATUS = struct.Struct('<IIIBBH')
WHEELS = struct.Struct('<iihhhhBBH')
HELLO = struct.Struct('<BBI')
LINK_DIAGNOSTICS = struct.Struct('<IIIII')


class McuClock:
    """Continuous MCU acquisition clock with bounded frequency compensation.

    Freeze locks the epoch/phase, not the oscillator rate. Only low-delay
    observations train a lower-envelope clock fit; queued packets retain their
    projected acquisition time. Rate changes affect future MCU intervals only.
    """
    MODEL_VERSION = 2
    MAX_RATE_PPM = 1000.
    MAX_PHASE_SLEW_PPM = 500.
    SYNC_AGE_NS = 10_000_000
    def __init__(self, max_delay=.1):
        self.max_delay_ns = round(max_delay*1e9)
        self.boot = None
        self.uptime = None
        self.elapsed_ms = 0
        self.frozen = False
        self._bins = deque(maxlen=120)
        self._bin = None
        self.rate_ns_per_ms = self.base_rate_ns_per_ms = 1_000_000.
        self.fraction_ns = 0.
        self.fit_count = self.sync_rejected = 0

    def diagnostics(self):
        return dict(model_version=self.MODEL_VERSION, rate_ppm=self.rate_ns_per_ms-1_000_000.,
                    base_rate_ppm=self.base_rate_ns_per_ms-1_000_000.,
                    fit_count=self.fit_count, sync_rejected=self.sync_rejected)

    def _learn_rate(self, receipt_ns, mapped_ns, age_ns):
        # Do not teach the oscillator to explain a UART backlog. The unchanged
        # max_delay gate is evaluated before this method, including on failure.
        if abs(age_ns) > self.SYNC_AGE_NS:
            self.sync_rejected += 1
            return
        bucket = self.elapsed_ms//1000
        point = (self.elapsed_ms, receipt_ns, mapped_ns)
        residual = receipt_ns-self.elapsed_ms*1_000_000
        if self._bin is None:
            self._bin = (bucket, residual, point)
            return
        if bucket == self._bin[0]:
            if residual < self._bin[1]:self._bin = (bucket, residual, point)
            return
        previous = self._bin
        self._bin = (bucket, residual, point)
        latest = previous[2]
        # Median of long baselines tolerates occasional delayed observations;
        # one minimum-residual observation per MCU second bounds storage/load.
        slopes = [(latest[1]-old[1])/(latest[0]-old[0]) for old in self._bins
                  if 10_000 <= latest[0]-old[0] <= 120_000]
        if slopes:
            estimate = median(slopes)
            if abs(estimate-1_000_000.) <= self.MAX_RATE_PPM:
                change = max(-100.,min(100.,estimate-self.base_rate_ns_per_ms))
                self.base_rate_ns_per_ms += change
                self.fit_count += 1
        self._bins.append(latest)
        if not self.frozen:return
        # Correct an optimistic phase gradually by slowing the clock. Never
        # jump the epoch, clamp a sample to its receipt, or advance old data to
        # erase a positive transport delay. 1 ms covers MCU tick quantization.
        phase = min(0., (latest[1]-latest[2]-1_000_000)/30_000.)
        phase = max(-self.MAX_PHASE_SLEW_PPM,phase)
        self.rate_ns_per_ms = self.base_rate_ns_per_ms+phase

    def freeze(self):
        self.frozen = True

    def observe(self, boot, uptime, ros_ns, monotonic_ns, refine=False):
        if boot != self.boot:
            self.boot, self.uptime = boot, uptime
            self.elapsed_ms = 0
            self.ros_anchor = ros_ns
            self.monotonic_anchor = monotonic_ns
            self.first_receipt_ns = monotonic_ns
            self.frozen = False
            self._bins.clear();self._bin = None
            self.rate_ns_per_ms = self.base_rate_ns_per_ms = 1_000_000.
            self.fraction_ns = 0.
            self.fit_count = self.sync_rejected = 0
            self.mapped_monotonic_ns = monotonic_ns
        else:
            delta = (uptime-self.uptime+0x80000000) % 0x100000000-0x80000000
            if delta < 0:
                raise ValueError('MCU clock moved backwards')
            self.elapsed_ms += delta
            self.uptime = uptime
            increment = delta*self.rate_ns_per_ms+self.fraction_ns
            rounded = round(increment)
            self.fraction_ns = increment-rounded
            self.mapped_monotonic_ns += rounded
        mapped_monotonic = self.mapped_monotonic_ns
        age_ns = monotonic_ns-mapped_monotonic
        if refine and not self.frozen and age_ns < 0:
            # Before integration only: a newer packet can reveal that the
            # first UART batch had waited in RX. Keep the minimum receipt
            # offset. Never move an established trajectory's clock.
            self.monotonic_anchor += age_ns
            self.ros_anchor += age_ns
            mapped_monotonic += age_ns
            self.mapped_monotonic_ns = mapped_monotonic
            age_ns = 0
        if abs(age_ns) > self.max_delay_ns:
            raise ValueError(f'MCU telemetry backlog/clock drift: age_ms={age_ns/1e6:.1f}')
        self._learn_rate(monotonic_ns,mapped_monotonic,age_ns)
        return self.ros_anchor+mapped_monotonic-self.monotonic_anchor, mapped_monotonic, age_ns/1e6


class HostPolicy:
    def __init__(self, geometry_id, enable_auto=False, session=None, require_odometry=False):
        self.geometry_id=geometry_id
        self.enable_auto=enable_auto
        self.session=session or secrets.randbits(32) or 1
        self.boot=None; self.rx_sequence=None; self.status_at=-math.inf
        self.mode=Mode.IDLE; self.flags=0; self.reason=0; self.board_session=0
        self.geometry_matches=False; self.board_nonce=0
        self.protocol_compatible=False
        self.ps3_optional=False
        self.nonce=0; self.request_at=0.; self.request_seen=False
        self.permit=False; self.permit_at=-math.inf
        self.command=None; self.command_at=-math.inf
        self.auto_ack_at=-math.inf
        self.require_odometry=require_odometry
        self.odom_valid=False; self.odom_at=-math.inf

    def disconnect(self):
        self.__init__(self.geometry_id,self.enable_auto,require_odometry=self.require_odometry)

    def odometry_input(self, value, now):
        self.odom_valid=bool(value); self.odom_at=now
        if self.require_odometry and not value:
            self.cancel()

    def permit_input(self, value, now):
        self.permit=bool(value); self.permit_at=now
        if not value:
            self.cancel()

    def cancel(self):
        self.nonce=0; self.request_seen=False
        self.command=None; self.command_at=-math.inf

    def receive(self, packet, now):
        if ((packet.type==Type.MODE_STATUS and len(packet.payload)==STATUS.size) or
                (packet.type==Type.HELLO and len(packet.payload)==HELLO.size)):
            if not packet.session:
                return False
            if self.boot!=packet.session:
                if self.boot is not None:
                    self.cancel(); self.permit=False; self.permit_at=-math.inf
                self.boot=packet.session; self.rx_sequence=None
                self.protocol_compatible=False
                self.ps3_optional=False
        elif (packet.type not in (Type.WHEEL_STATE,Type.RECORD_CONTROL,Type.LINK_DIAGNOSTICS) or
              self.boot is None or packet.session!=self.boot):
            return False
        if packet.type==Type.WHEEL_STATE and len(packet.payload)!=WHEELS.size:
            return False
        if packet.type==Type.LINK_DIAGNOSTICS and len(packet.payload)!=LINK_DIAGNOSTICS.size:
            return False
        if packet.type==Type.RECORD_CONTROL and (len(packet.payload)!=1 or packet.payload[0] not in (Record.START,Record.STOP)):
            return False
        if self.rx_sequence is not None and not newer(packet.sequence,self.rx_sequence):
            return False
        self.rx_sequence=packet.sequence
        if packet.type==Type.HELLO:
            minimum,maximum,capabilities=HELLO.unpack(packet.payload)
            required=CAP_AUTO_SAFETY|CAP_REMOTE_AUTO_ARM
            self.protocol_compatible=minimum<=VERSION<=maximum and capabilities&required==required
            self.ps3_optional=self.protocol_compatible and bool(capabilities&CAP_PS3_OPTIONAL)
            if not self.protocol_compatible:
                self.cancel()
        elif packet.type==Type.MODE_STATUS:
            geometry,host,nonce,mode,flags,reason=STATUS.unpack(packet.payload)
            if mode not in tuple(Mode):
                return False
            previous=self.mode
            self.geometry_matches=geometry==self.geometry_id
            self.board_session=host; self.board_nonce=nonce
            self.mode=Mode(mode); self.flags=flags; self.reason=reason; self.status_at=now
            if not self.geometry_matches or host!=self.session or self.mode==Mode.ESTOP:
                self.cancel()
            elif self.nonce and nonce==self.nonce:
                self.request_seen=True
                if self.mode==Mode.AUTO and previous!=Mode.AUTO:
                    # Require a command generated after the board's AUTO ack.
                    self.command=None; self.command_at=-math.inf
                    self.auto_ack_at=now
            elif self.request_seen:
                self.cancel()
        return True

    def ready(self, now):
        return (self.boot is not None and 0<=now-self.status_at<.3 and
                self.geometry_matches and self.board_session==self.session and
                self.protocol_compatible and bool(self.flags&64) and
                (self.ps3_optional or bool(self.flags&1) and not self.flags&2) and
                not self.flags&(4|32|128) and self.mode!=Mode.ESTOP)

    def permission(self, now):
        odom_ok=not self.require_odometry or (self.odom_valid and 0<=now-self.odom_at<.2)
        return self.enable_auto and self.permit and 0<=now-self.permit_at<.2 and self.ready(now) and odom_ok

    def request_auto(self, now):
        if not self.permission(now):
            return False
        self.cancel(); self.nonce=secrets.randbits(32) or 1; self.request_at=now
        return True

    def command_input(self, v, w, now):
        if (not math.isfinite(v) or not math.isfinite(w) or v<0 or v>.1 or abs(w)>1.):
            self.cancel()
            return False
        if self.mode!=Mode.AUTO or not self.nonce or self.board_nonce!=self.nonce:
            return False
        self.command=(round(v*1000),round(w*1000)); self.command_at=now
        return True

    def heartbeat(self, now):
        if self.nonce and (not self.permission(now) or
                (self.mode!=Mode.AUTO and now-self.request_at>=5.) or
                (self.mode==Mode.AUTO and now-self.command_at>=.2 and now-self.auto_ack_at>=.2)):
            self.cancel()
        return struct.pack('<IB',self.geometry_id,int(bool(self.nonce) and self.permission(now)))

    def velocity(self, now):
        if (self.mode==Mode.AUTO and self.nonce and self.board_nonce==self.nonce and
                self.permission(now) and self.command is not None and 0<=now-self.command_at<.2):
            return struct.pack('<Ihh',self.nonce,*self.command)
        return None


class SerialPort:
    def __init__(self, path, baud=460800):
        actual=Path(path).resolve()
        for line in Path('/proc/consoles').read_text().splitlines():
            if line.split() and line.split()[0]==actual.name:
                raise OSError(f'{actual} is an active kernel console')
        if not stat.S_ISCHR(actual.stat().st_mode):
            raise OSError('Serial path must be a character device')
        self.fd=os.open(actual,os.O_RDWR|os.O_NOCTTY|os.O_NONBLOCK)
        try:
            fcntl.flock(self.fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
            attrs=termios.tcgetattr(self.fd)
            attrs[0]=attrs[1]=attrs[3]=0
            attrs[2]=termios.CS8|termios.CREAD|termios.CLOCAL
            attrs[4]=attrs[5]=getattr(termios,f'B{baud}')
            attrs[6][termios.VMIN]=0; attrs[6][termios.VTIME]=0
            termios.tcsetattr(self.fd,termios.TCSANOW,attrs)
            try:
                fcntl.ioctl(self.fd,termios.TIOCMBIC,struct.pack('I',termios.TIOCM_DTR|termios.TIOCM_RTS))
            except OSError:
                # PTYs/direct UART drivers may not implement modem control.
                # USB opening transients still require a bench validation.
                pass
            # A continuously transmitting MCU may have left old telemetry in
            # the kernel RX queue. Never timestamp that backlog as a new sample.
            termios.tcflush(self.fd,termios.TCIFLUSH)
        except Exception:
            os.close(self.fd); self.fd=-1
            raise

    def read(self):
        try:
            return os.read(self.fd,4096)
        except BlockingIOError:
            return b''

    def write(self, frame):
        # A full/partial write invalidates the link; never queue old velocities.
        if os.write(self.fd,frame)!=len(frame):
            raise OSError('Partial serial write; reconnect with a new session')

    def close(self):
        if self.fd>=0:
            os.close(self.fd); self.fd=-1



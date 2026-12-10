#!/usr/bin/env python3
"""One UART owner; AUTO is opt-in, fresh-permit and physical-confirmation gated."""
import json
import math
import os
import signal
import struct
import time
import threading
from collections import deque
from functools import wraps

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from base_protocol import CAPABILITIES, VERSION, Decoder, Mode, Packet, Record, Type
from base_host import HELLO, LINK_DIAGNOSTICS, HostPolicy, McuClock, SerialPort, STATUS, WHEELS
from base_publication import BasePublication


def serialized_io(method):
    @wraps(method)
    def call(self, *args, **kwargs):
        requested = time.monotonic_ns() if method.__name__ == 'poll' else 0
        with self.io_lock:
            if requested:
                self.poll_lock_wait_ns = time.monotonic_ns()-requested
            return method(self, *args, **kwargs)
    return call


class BaseDriver(Node):
    def __init__(self, wheel_sink=None, clock_locked=None, uart_threaded=False):
        super().__init__('base_driver')
        self.io_lock = threading.RLock()
        self.uart_stop = threading.Event()
        self.uart_thread = None
        self.uart_error = None
        self.pending_logs = deque(maxlen=16)
        self.wheel_sink = wheel_sink
        self.clock_locked = clock_locked
        self.transport=self.declare_parameter('transport','binary').value
        self.path=self.declare_parameter('serial_port','/dev/esp32_base').value
        self.baud=self.declare_parameter('baud',460800).value
        geometry=self.declare_parameter('geometry_id',0).value
        self.cpr=self.declare_parameter('counts_per_revolution',330).value
        self.radius=self.declare_parameter('wheel_radius_m',.0325).value
        self.track=self.declare_parameter('wheel_track_m',.273).value
        enabled=self.declare_parameter('enable_auto',False).value
        if self.transport != 'binary' or self.baud not in (460800,921600) or self.cpr<=0:
            raise ValueError('Navigation requires binary UART and valid geometry')
        self.policy=HostPolicy(geometry,enabled,require_odometry=
                              self.declare_parameter('require_odometry',False).value)
        self.port=None; self.decoder=Decoder(); self.sequence=0
        self.mcu_clock = McuClock()
        self.reconnect_at=0.; self.heartbeat_at=self.command_at=self.mode_at=self.ipc_at=-math.inf
        self.hello_at=-math.inf
        self.diagnostics_at=-math.inf
        self.uart_diagnostics=None;self.uart_diagnostics_received=-math.inf
        self.last_poll_timing = None
        self.poll_lock_wait_ns = self.reader_wakeup_lag_ns = 0
        self.current_poll_trace = {}
        self.reader_scheduler = {}
        self.last_poll_warning_ns = 0
        self.last_counts=None; self.count_boot=None; self.joint_counts=[0,0]
        self.publish_raw=self.declare_parameter('publish_raw_telemetry',False).value
        self.telemetry = BasePublication(self.publish_raw)
        self.telemetry_error_logged = False
        self.wheels = self.telemetry.publisher('/wheel_states')
        self.raw_wheels = self.telemetry.publisher('/base/wheel_state_raw')
        self.latest_wheels = self.telemetry.publisher('/base/wheel_state_latest')
        self.status = self.telemetry.publisher('/base/status')
        self.create_subscription(Twist,'/cmd_vel_safe',self.on_command,1)
        self.create_subscription(Bool,'/base/auto_permit',self.on_permit,1)
        if self.wheel_sink is None:
            self.create_subscription(Bool,'/base/odom_valid',lambda m:self.on_odom_valid(m.data),1)
        self.create_service(Trigger,'/base/request_auto',self.request_auto)
        self.create_service(Trigger,'/base/request_idle',lambda req,res:self.request_mode(Mode.IDLE,res))
        self.create_service(Trigger,'/base/estop',lambda req,res:self.request_mode(Mode.ESTOP,res))
        # The production reader must not wait for the ROS executor to dispatch
        # its timer. Keep the old executor mode for embedded/test callers.
        self.create_timer(.1, self.check_uart_and_logs)
        if uart_threaded:
            self.uart_thread = threading.Thread(target=self.run_uart, name='base-uart', daemon=True)
            self.uart_thread.start()
        else:
            self.create_timer(.01,self.poll)

    def run_uart(self):
        deadline = time.monotonic()
        sched_fd = None
        previous_sched = None
        try:
            sched_fd = os.open('/proc/thread-self/schedstat', os.O_RDONLY | os.O_CLOEXEC)
        except OSError:
            pass
        try:
            while not self.uart_stop.is_set():
                self.reader_wakeup_lag_ns = max(0, int((time.monotonic()-deadline)*1e9))
                if sched_fd is not None:
                    try:
                        values = [int(v) for v in os.pread(sched_fd, 128, 0).split()]
                        if len(values) != 3:
                            raise ValueError('Unavailable scheduler counters')
                        if previous_sched is not None:
                            self.reader_scheduler = dict(runtime_ns=values[0]-previous_sched[0],
                                runqueue_wait_ns=values[1]-previous_sched[1], switches=values[2]-previous_sched[2])
                        previous_sched = values
                    except (OSError, ValueError):
                        os.close(sched_fd)
                        sched_fd = None
                        self.reader_scheduler = dict(unavailable=True)
                self.poll()
                deadline += .01
                now = time.monotonic()
                if deadline < now:
                    deadline = now  # Do not replay overdue polls in a burst.
                self.uart_stop.wait(max(0., deadline-now))
        except Exception as exc:
            with self.io_lock:
                self.policy.cancel()
                self.uart_error = exc
            self.uart_stop.set()
        finally:
            if sched_fd is not None:
                os.close(sched_fd)

    def check_uart_and_logs(self):
        with self.io_lock:
            error = self.uart_error
            logs = list(self.pending_logs)
            self.pending_logs.clear()
        if error is not None:
            raise RuntimeError('UART loop stopped') from error
        # rosout/console output can block; neither belongs in the reader loop.
        for level, message in logs:
            # Humble caches severity by Python call site. Keep distinct sites
            # rather than dispatching different severities through getattr.
            if level == 'warning':
                self.get_logger().warning(message)
            elif level == 'error':
                self.get_logger().error(message)
            else:
                self.get_logger().info(message)

    @serialized_io
    def on_permit(self, message):
        self.policy.permit_input(message.data, time.monotonic())

    @serialized_io
    def on_odom_valid(self, valid):
        self.policy.odometry_input(valid, time.monotonic())

    def send(self, kind, payload):
        if self.port is None:
            return
        self.sequence=(self.sequence+1)&0xffffffff
        self.port.write(Packet(kind,self.sequence,self.policy.session,
                              int(time.monotonic()*1000)&0xffffffff,payload).encode())

    @serialized_io
    def on_command(self, message):
        v,w=message.linear,message.angular
        if any(not math.isfinite(x) or x!=0 for x in (v.y,v.z,w.x,w.y)):
            self.policy.cancel()
            return
        self.policy.command_input(v.x,w.z,time.monotonic())

    @serialized_io
    def request_auto(self, request, response):
        response.success=self.port is not None and self.policy.request_auto(time.monotonic())
        response.message=('Requested AUTO; waiting for stationary MCU acknowledgement, no PS3 START required'
                          if response.success else 'Requires enable_auto, fresh permit/odometry, matching geometry and live board; PS3 required only by legacy firmware')
        return response

    @serialized_io
    def request_mode(self, mode, response):
        self.policy.cancel()
        try:
            self.send(Type.MODE_REQUEST,struct.pack('<BI',mode,0))
            response.success=self.port is not None
        except OSError as exc:
            self.link_error(exc); response.success=False
        response.message='Request transmitted; verify /base/status acknowledgement' if response.success else 'No serial link; firmware watchdog stops AUTO'
        return response

    def link_error(self, error):
        if self.port:
            self.port.close()
        self.port=None; self.policy.disconnect(); self.decoder=Decoder()
        self.mcu_clock = McuClock()
        self.reconnect_at=time.monotonic()+1.
        self.telemetry.publish(self.status, String(data=json.dumps(dict(link=False,auto_enabled=self.policy.enable_auto))))
        self.pending_logs.append(('warning', f'Serial unavailable: {error}'))

    def receive(self, packet, now, read_monotonic_ns=None):
        previous_boot=self.policy.boot
        if not self.policy.receive(packet,now):
            return
        if self.policy.boot!=previous_boot:
            self.uart_diagnostics=None;self.uart_diagnostics_received=-math.inf
        receipt_ros_ns = self.get_clock().now().nanoseconds
        receipt_monotonic_ns = time.monotonic_ns()
        locked = self.clock_locked() if self.clock_locked is not None else (
            self.mcu_clock.boot is not None and
            receipt_monotonic_ns-self.mcu_clock.first_receipt_ns >= 500_000_000)
        sample_ros_ns, sample_monotonic_ns, uart_age_ms = self.mcu_clock.observe(
            packet.session, packet.uptime, receipt_ros_ns, receipt_monotonic_ns, refine=not locked)
        if locked:
            self.mcu_clock.freeze()
        if packet.type==Type.MODE_STATUS:
            geometry,host,nonce,mode,flags,reason=STATUS.unpack(packet.payload)
            self.telemetry.publish(self.status, String(data=json.dumps(dict(link=True,transport='binary',boot_id=packet.session,
                host_session=host,geometry_id=geometry,geometry_matches=self.policy.geometry_matches,
                mode=Mode(mode).name,flags=flags,reason=reason,pending_nonce=nonce,
                auto_enabled=self.policy.enable_auto,firmware_uptime_ms=packet.uptime,
                auto_ready=self.policy.permission(now),
                ps3_optional=self.policy.ps3_optional,
                sample_ros_ns=sample_ros_ns, uart_age_ms=uart_age_ms, clock_frozen=self.mcu_clock.frozen,
                clock=self.mcu_clock.diagnostics(),
                protocol_compatible=self.policy.protocol_compatible,
                telemetry_dropped=self.telemetry.dropped,
                telemetry_process_pid=self.telemetry.process.pid,
                wheel_process_pid=self.telemetry.wheel_process.pid,
                uart_diagnostics=self.uart_diagnostics,
                uart_diagnostics_age_s=(now-self.uart_diagnostics_received if self.uart_diagnostics else None),
                crc_errors=self.decoder.errors, uart_frame_errors=dict(self.decoder.error_kinds),
                uart_last_frame_error=self.decoder.last_error))))
        elif packet.type==Type.LINK_DIAGNOSTICS:
            self.uart_diagnostics=dict(zip(
                ('wheel_attempts','wheel_sent','wheel_tx_dropped','tx_dropped','max_loop_gap_ms'),
                LINK_DIAGNOSTICS.unpack(packet.payload)))
            self.uart_diagnostics_received=now
        elif packet.type==Type.WHEEL_STATE and self.policy.geometry_matches:
            left,right,lrpm,rrpm,ltarget,rtarget,mode,flags,reason=WHEELS.unpack(packet.payload)
            wheel_sample=dict(
                boot_id=packet.session,sequence=packet.sequence,mcu_uptime_ms=packet.uptime,
                receipt_ros_ns=receipt_ros_ns,receipt_monotonic_ns=receipt_monotonic_ns,
                sample_ros_ns=sample_ros_ns,sample_monotonic_ns=sample_monotonic_ns,uart_age_ms=uart_age_ms,
                clock_model_version=self.mcu_clock.MODEL_VERSION,
                uart_read_monotonic_ns=read_monotonic_ns,crc_errors=self.decoder.errors,
                uart_poll_trace=dict(self.current_poll_trace),
                counts=[left,right],rpm=[lrpm*.01,rrpm*.01],target_rpm=[ltarget*.01,rtarget*.01],
                geometry_id=self.policy.geometry_id,mode=mode,flags=flags,reason=reason)
            if self.wheel_sink is not None:
                self.wheel_sink(wheel_sample)
            wheel_message=String(data=json.dumps(wheel_sample))
            self.telemetry.publish(self.latest_wheels, wheel_message)
            if self.publish_raw:self.telemetry.publish(self.raw_wheels, wheel_message)
            counts=[left,right]
            if self.count_boot!=packet.session or self.last_counts is None:
                self.joint_counts=[0,0]; self.count_boot=packet.session
            else:
                for i in (0,1):
                    delta=(counts[i]-self.last_counts[i]+0x80000000)%0x100000000-0x80000000
                    self.joint_counts[i]+=delta
            self.last_counts=counts
            # PWM is not torque; do not put it in JointState.effort.
            if self.publish_raw:
                self.telemetry.publish_joint(self.wheels, sample_ros_ns,
                    ['left_wheel_link_joint','right_wheel_link_joint'],
                    [c*2*math.pi/self.cpr for c in self.joint_counts],
                    [lrpm*.01*2*math.pi/60,rrpm*.01*2*math.pi/60])
        elif packet.type==Type.RECORD_CONTROL:
            self.send(Type.RECORD_STATUS,bytes([Record.ERROR]))  # Recording is an external tool.

    @serialized_io
    def poll(self):
        self.telemetry.poll()
        if self.telemetry.error:
            self.policy.cancel()
            if not self.telemetry_error_logged:
                self.telemetry_error_logged = True
                self.pending_logs.append(('error', 'Telemetry output failed: '+self.telemetry.error))
        started = time.monotonic_ns()
        cpu_started = time.thread_time_ns()
        previous = self.last_poll_timing
        self.current_poll_trace = dict(
            poll_started_monotonic_ns=started,
            poll_period_ns=started-previous['start'] if previous else 0,
            io_lock_wait_ns=self.poll_lock_wait_ns,
            reader_wakeup_lag_ns=self.reader_wakeup_lag_ns,
            scheduler=self.reader_scheduler)
        timing = dict(start=started, read_ns=0, dispatch_ns=0)
        try:
            self.poll_uart(timing)
        finally:
            timing['end'] = time.monotonic_ns()
            timing['cpu_ns'] = time.thread_time_ns() - cpu_started
            self.last_poll_timing = timing
        if (previous is not None and started-previous['start'] >= 80_000_000
                and started-self.last_poll_warning_ns >= 1_000_000_000):
            self.last_poll_warning_ns = started
            self.pending_logs.append(('warning',
                'UART poll gap: period=%.1f ms between_polls=%.1f ms '
                'previous_poll=%.1f ms previous_cpu=%.1f ms read=%.1f ms dispatch=%.1f ms '
                'send=%.1f ms' % (
                    (started-previous['start'])/1e6, (started-previous['end'])/1e6,
                    (previous['end']-previous['start'])/1e6, previous['cpu_ns']/1e6,
                    previous['read_ns']/1e6, previous['dispatch_ns']/1e6,
                    previous.get('send_ns', 0)/1e6)))

    def poll_uart(self, timing):
        now=time.monotonic()
        if self.port is None:
            if now<self.reconnect_at:
                return
            try:
                self.port=SerialPort(self.path,self.baud)
                self.heartbeat_at=self.command_at=self.mode_at=-math.inf
                self.hello_at=-math.inf
                self.pending_logs.append(('info', f'Opened {self.path}; AUTO requires new consent'))
            except OSError as exc:
                self.link_error(exc); return
        try:
            read_started = time.monotonic_ns()
            data=self.port.read()
            read_finished = time.monotonic_ns()
            timing['read_ns'] = read_finished - read_started
            read_monotonic_ns=read_finished if data else None
            for packet in self.decoder.feed(data):
                self.receive(packet,now,read_monotonic_ns)
            timing['dispatch_ns'] = time.monotonic_ns() - read_finished
            send_started = time.monotonic_ns()
            now = time.monotonic()  # Recheck leases after receive/dispatch.
            if now-self.heartbeat_at>=.1:
                self.heartbeat_at=now
                self.send(Type.HEARTBEAT,self.policy.heartbeat(now))
            if now-self.hello_at>=1.:
                self.hello_at=now
                self.send(Type.HELLO,HELLO.pack(VERSION,VERSION,CAPABILITIES))
            if self.policy.nonce and self.policy.mode!=Mode.AUTO and now-self.mode_at>=.2:
                self.mode_at=now
                self.send(Type.MODE_REQUEST,struct.pack('<BI',Mode.AUTO,self.policy.nonce))
            if now-self.command_at>=1/25:
                self.command_at=now
                payload=self.policy.velocity(now)
                if payload is not None:
                    self.send(Type.CMD_VEL,payload)
            if self.policy.protocol_compatible and now-self.diagnostics_at>=1.:
                self.diagnostics_at=now
                self.send(Type.LINK_DIAGNOSTICS,b'')
            timing['send_ns'] = time.monotonic_ns() - send_started
        except (OSError,ValueError) as exc:
            self.link_error(exc)

    def close(self):
        self.uart_stop.set()
        if self.uart_thread is not None:
            self.uart_thread.join(timeout=2.)
            if self.uart_thread.is_alive():
                raise RuntimeError('UART loop did not stop; MCU watchdog remains authoritative')
        self.policy.cancel()
        try:
            self.send(Type.MODE_REQUEST,struct.pack('<BI',Mode.IDLE,0))
        except OSError:
            pass
        if self.port:
            self.port.close()
        self.telemetry.close()


def main():
    rclpy.init(); node=None
    try:
        node=BaseDriver(uart_threaded=True); rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT,signal.SIG_IGN)
        if node:
            node.close(); node.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':
    main()

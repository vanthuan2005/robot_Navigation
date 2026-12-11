"""ROS-independent fail-closed AUTO lease and command gate. Times are monotonic."""
import math


class NavigationPolicy:
    def __init__(self, max_speed=.10, max_turn=.4, radius=.0325, track=.273,
                 runtime_required=False, operator_required=False):
        if not 0 < max_speed <= .10 or not 0 < max_turn <= .4:
            raise ValueError('Limits exceed the initial MCU operating envelope')
        self.runtime_required = runtime_required
        self.operator_required = operator_required
        self.operator_session = None
        self.operator_sequence = -1
        self.max_speed, self.max_turn = max_speed, max_turn
        if not all(math.isfinite(v) and v > 0 for v in (radius, track)):
            raise ValueError('Invalid wheel geometry')
        self.wheel_limit, self.track = 30.*2.*math.pi*radius/60., track
        self.inputs = {}
        self.fault = ''
        self.prepared_at = None
        self.armed = False
        self.command = (0., 0.)
        self.command_at = -math.inf
        self.base_mode = 'IDLE'
        self.still = False

    def fail(self, reason):
        self.fault = self.fault or reason
        self.prepared_at = None
        self.armed = False
        self.command = (0., 0.)

    def observe(self, name, valid, now):
        self.inputs[name] = (bool(valid), now)
        shared = ('base', 'wheel', 'odom', 'scan') + (('operator',) if self.operator_required else ())
        required = ('tf', 'remote')
        if not valid and self.prepared_at is not None and name in (*shared, *required):
            self.fail(name + '_invalid')

    def operator(self, data, now, ros_now):
        try:
            session, sequence, stamp = data['session'], data['sequence'], data['stamp']
            if (data['version'] != 1 or not isinstance(session, str) or not session or
                    type(sequence) is not int or sequence < 0 or
                    not math.isfinite(stamp) or not -.05 <= ros_now-stamp <= .20):
                raise ValueError('Invalid operator heartbeat')
            if session == self.operator_session and sequence <= self.operator_sequence:
                return False
            if (self.operator_required and self.operator_session is not None and
                    session != self.operator_session and self.prepared_at is not None):
                self.fail('operator_restarted')
            self.operator_session, self.operator_sequence = session, sequence
            self.observe('operator', True, now)
            return True
        except (KeyError, TypeError, ValueError, OverflowError):
            self.observe('operator', False, now)
            return False

    def base(self, data, now):
        flags = data.get('flags', 0)
        ps3_ready = data.get('ps3_optional') is True or bool(flags & 1) and not bool(flags & 2)
        valid = (data.get('link') is True and data.get('geometry_matches') is True and
                 data.get('protocol_compatible') is True and ps3_ready and
                 data.get('auto_enabled') is True and not bool(flags & (4|32|128)) and
                 data.get('mode') in ('IDLE', 'MANUAL', 'AUTO'))
        self.observe('base', valid, now)
        self.base_mode = data.get('mode', 'UNKNOWN')
        if self.armed and self.base_mode != 'AUTO':
            # Revoke host motion consent without latching a navigation fault.
            # A valid MCU mode change alone must not cancel the active goal.
            # Invalid/stale telemetry still follows the normal fault path.
            self.prepared_at = None
            self.armed = False
            self.command = (0., 0.)
            self.command_at = -math.inf
        if self.prepared_at is not None and self.base_mode == 'AUTO' and not self.armed:
            self.command = (0., 0.)
            self.command_at = -math.inf
            self.armed = True

    def wheel(self, rpm, targets):
        valid = len(rpm) == len(targets) == 2 and all(math.isfinite(x) for x in (*rpm, *targets))
        self.still = (valid and
                      all(math.isfinite(x) and abs(x) <= 3 for x in rpm) and
                      all(math.isfinite(x) and abs(x) < .01 for x in targets))
        return valid

    def command_input(self, v, w, now):
        if not all(math.isfinite(x) for x in (v, w)) or v < 0:
            self.fail('invalid_or_reverse_command')
            return
        # No blind in-place spin in this release. RPP must follow forward arcs.
        if v < .005:
            # Independent smoother axes can leave a small angular tail at stop.
            # Suppress it without latching an otherwise healthy navigation session.
            self.command = (0., 0.)
            self.command_at = now
            return
        ratio = max(1., v/self.max_speed, abs(w)/self.max_turn)
        v, w = v/ratio, w/ratio
        w = max(-v/.35, min(v/.35, w))
        wheel_ratio = max(1., (v+abs(w)*self.track*.5)/self.wheel_limit)
        self.command = (v/wheel_ratio, w/wheel_ratio)
        self.command_at = now

    def health_reason(self, now):
        extra = (('camera', .35), ('runtime', .60)) if self.runtime_required else ()
        operator = (('operator', .30),) if self.operator_required else ()
        return self.check_sources(now, (('tf', .25), ('remote', .30), *operator, *extra))

    def check_sources(self, now, extra):
        for name, timeout in (('base', .30), ('wheel', .20), ('odom', .20),
                              ('scan', .25), *extra):
            valid, stamp = self.inputs.get(name, (False, -math.inf))
            if not valid or not 0 <= now - stamp < timeout:
                return name + '_unavailable'
        return ''

    def prepare(self, now):
        if self.prepared_at is not None:
            return False, 'motion_session_already_active'
        reason = self.fault or self.health_reason(now)
        if reason or not self.still or self.base_mode not in ('IDLE', 'MANUAL'):
            return False, reason or 'release_controls_and_stop_wheels'
        self.command = (0., 0.)
        self.command_at = -math.inf
        self.prepared_at = now
        return True, 'Awaiting stationary base acknowledgement; no PS3 START required'

    def reset(self, now):
        health = self.health_reason(now)
        if self.base_mode == 'AUTO' or not self.still or health:
            return False
        self.fault = ''
        self.prepared_at = None
        self.armed = False
        return True

    def tick(self, now):
        reason = self.health_reason(now)
        if self.prepared_at is not None:
            if reason:
                self.fail(reason)
            elif not self.armed and now-self.prepared_at > 5.:
                self.fail('base_acknowledgement_timeout')
            elif now-self.command_at >= .25 and any(abs(x) > 1e-6 for x in self.command):
                self.fail('command_chain_stale')
        permit = self.prepared_at is not None and not self.fault and not reason
        command = self.command if permit and self.armed and now-self.command_at < .25 else (0., 0.)
        return permit, command, self.fault or reason or ('AUTO' if self.armed else 'READY')

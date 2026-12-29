"""Tracer 2.0 V1.0.2 contracts. Importing this module never opens a device.

Manual V1.0.0 (2025-03), tables 3.1--3.4 and 3.7. The generic SDK's
0x0080 steering-encoder label does NOT apply: this model defines it as E-stop.
"""
from dataclasses import dataclass
import json
import math
from pathlib import Path
import re
import struct
import time

from bindu_contracts.devices import BaseReading
from bindu_contracts.profile import Profile

SYSTEM_ID, MOTION_ID, COMMAND_ID, MODE_ID = 0x211, 0x221, 0x111, 0x421
STANDBY, CAN_MODE, REMOTE = 0, 1, 3
ESTOP_MASK = 0x0080


def motion_frame(velocity):
    if (len(velocity) != 2 or any(type(v) not in (int, float) or not math.isfinite(v) for v in velocity)
            or abs(velocity[0]) > 1.8 or abs(velocity[1]) > 1.):
        raise ValueError('TRACER_PROTOCOL_VELOCITY')
    return COMMAND_ID, struct.pack('>hh4x', round(velocity[0]*1000), round(velocity[1]*1000))


def mode_frame(mode):
    if type(mode) is not int or mode not in (STANDBY, CAN_MODE):
        raise ValueError('TRACER_MODE_REQUEST')
    return MODE_ID, bytes([mode])


def decode_system(data,voltage_scale=.1):
    if len(data) != 8:
        raise ValueError('TRACER_SYSTEM_LAYOUT')
    if voltage_scale not in (.1,.01):
        raise ValueError('TRACER_VOLTAGE_SCALE')
    vehicle, mode, voltage, errors, reserved, count = struct.unpack('>BBHHBB', data)
    if vehicle not in (0, 1, 2) or mode not in (STANDBY, CAN_MODE, REMOTE):
        raise ValueError('TRACER_SYSTEM_VALUE')
    return vehicle, mode, voltage*voltage_scale, errors


def decode_motion(data):
    if len(data) != 8:
        raise ValueError('TRACER_MOTION_LAYOUT')
    v, w = struct.unpack_from('>hh', data)
    return v*.001, w*.001


@dataclass(frozen=True)
class TracerConfig:
    firmware: str
    interface: str
    bitrate: int
    rx_timestamp_mode: str
    voltage_scale: float
    profile: str
    odom_topic: str
    odom_source: str
    odom_frame: str
    base_frame: str
    length: float
    width: float
    send_period: float
    command_timeout: float
    feedback_timeout: float
    system_feedback_timeout: float
    arm_timeout: float

    @classmethod
    def load(cls, path):
        raw = json.loads(Path(path).read_text())
        if not isinstance(raw, dict) or set(raw) != set(cls.__dataclass_fields__):
            raise ValueError('TRACER_CONFIG_FIELDS')
        cfg = cls(**raw)
        if (cfg.firmware != '1.0.2' or type(cfg.bitrate) is not int or cfg.bitrate != 500000 or
                cfg.rx_timestamp_mode not in ('gs_usb_hardware','kernel_realtime') or
                type(cfg.voltage_scale) not in (int,float) or cfg.voltage_scale not in (.1,.01) or
                not isinstance(cfg.interface, str) or not re.fullmatch(r'[A-Za-z0-9_.-]{1,15}', cfg.interface)):
            raise ValueError('TRACER_FIRMWARE_OR_CAN')
        for name in ('odom_topic','odom_source'):
            v = getattr(cfg, name)
            if not isinstance(v, str) or not v.startswith('/') or v == '/' or '//' in v or any(c.isspace() for c in v):
                raise ValueError('TRACER_ODOM_SOURCE')
        if (any(not isinstance(v,str) or not v or '/' in v for v in (cfg.base_frame,cfg.odom_frame)) or
                cfg.base_frame == cfg.odom_frame or not isinstance(cfg.profile,str) or not cfg.profile):
            raise ValueError('TRACER_FRAME_OR_PROFILE')
        for name in ('length','width','send_period','command_timeout','feedback_timeout','system_feedback_timeout','arm_timeout'):
            v = getattr(cfg, name)
            if type(v) not in (int,float) or not math.isfinite(v) or v <= 0:
                raise ValueError('TRACER_CONFIG_LIMITS')
        if (not .005 <= cfg.send_period <= .02 or
                not 2*cfg.send_period <= cfg.command_timeout <= .2 or
                not .02 <= cfg.feedback_timeout <= .2 or
                not cfg.feedback_timeout <= cfg.system_feedback_timeout <= .45 or
                not .05 <= cfg.arm_timeout <= .5):
            raise ValueError('TRACER_TIMING_LIMITS')
        return cfg

    def load_profile(self, path):
        return Profile.load(Path(path).parent/self.profile)

    @property
    def footprint(self):
        # Geometric centre assumption must be checked against base_link on site.
        x, y = self.length/2, self.width/2
        return [[-x,-y],[x,-y],[x,y],[-x,y]]


class TracerBaseDriver:
    """BaseVelocityDriver with independent monotonic reference watchdog.

    A real transport is supplied explicitly. Read-only mode performs ZERO CAN
    writes, including stop/close. Mode changes and fault clears are never sent
    on construction. Arming is a separate explicit operator action.
    """
    simulated = False

    def __init__(self, config, profile, transport, now, *, command_enabled=False, steady=time.monotonic):
        if type(command_enabled) is not bool or not profile.base_only:
            raise ValueError('TRACER_REQUIRES_BASE_ONLY_PROFILE')
        if (profile.base_speed('linear') > 1.8 or profile.base_speed('angular') > 1. or
                profile.control_period > config.send_period or profile.max_tick_gap > config.command_timeout):
            raise ValueError('TRACER_PROFILE_LIMITS')
        self.config, self.profile, self.transport = config, profile, transport
        self.now, self.steady, self.command_enabled = now, steady, command_enabled
        self.system = self.motion = self.odom = None
        self.fault = ''
        self.armed = self.arming = False
        self.arm_stamp = self.arm_deadline = 0.
        self.target = (0.,0.)
        self.deadline = None
        self.last_send = self.last_service = None
        self.tx_count = 0
        self.feedback_ready = False

    def _send(self, frame):
        if not self.command_enabled:
            raise RuntimeError('TRACER_COMMANDS_DISABLED')
        try:
            self.transport.send(*frame)
            self.tx_count += 1
        except OSError as exc:
            self.armed = self.arming = False
            self.fault = 'TRACER_CAN_TX_FAILED'
            raise RuntimeError(self.fault) from exc

    def _can_stop(self):
        return (self.command_enabled and self.system is not None and
                self.system[2][0] == 0 and self.system[2][1] == CAN_MODE and
                0 <= self.now()-self.system[0] <= self.config.system_feedback_timeout)

    def _trip(self, code):
        owned = self.armed
        self.fault = self.fault or code
        self.armed = self.arming = False
        self.target, self.deadline = (0.,0.), None
        # Never fight the remote or another command producer. With stale mode
        # feedback, stop transmitting and rely on the documented hardware timeout.
        if owned and self._can_stop() and code != 'TRACER_COMMAND_CONFLICT':
            try:
                self._send(motion_frame((0.,0.)))
                self._send(mode_frame(STANDBY))
            except RuntimeError:
                pass  # _send has already latched TX failure and closed the gate.

    def receive_can(self, identifier, data, stamp):
        if identifier & 0xE0000000:
            self._trip('TRACER_CAN_ERROR_OR_LAYOUT')
            return
        if identifier in (COMMAND_ID,MODE_ID):
            if self.armed or self.arming:
                self._trip('TRACER_COMMAND_CONFLICT')
            return
        if identifier not in (SYSTEM_ID,MOTION_ID):
            return
        timeout = self.config.system_feedback_timeout if identifier == SYSTEM_ID else self.config.feedback_timeout
        age = self.now()-stamp
        if math.isfinite(stamp) and age>timeout and not self.feedback_ready and not self.armed and not self.arming:
            return  # Drop queued startup data, without treating it as fresh.
        if not math.isfinite(stamp) or not 0 <= age <= timeout:
            self._trip('TRACER_CAN_STALE_OR_FUTURE:age='+str(age))
            return
        try:
            value = decode_system(data,self.config.voltage_scale) if identifier == SYSTEM_ID else decode_motion(data)
        except ValueError as exc:
            self._trip(str(exc))
            return
        previous = self.system if identifier == SYSTEM_ID else self.motion
        if previous and stamp < previous[0]:
            self._trip('TRACER_CAN_TIME_REGRESSION')
            return
        if previous and stamp == previous[0]:
            return
        entry = stamp, self.steady(), value
        if identifier == SYSTEM_ID:
            self.system = entry
            vehicle, mode, voltage, errors = value
            if self.armed and (vehicle != 0 or errors or mode != CAN_MODE):
                self._trip('TRACER_REMOTE_OR_MODE_CHANGED' if mode != CAN_MODE else 'TRACER_SYSTEM_FAULT')
            if self.arming and stamp > self.arm_stamp and mode == CAN_MODE and vehicle == 0 and errors == 0:
                self.armed, self.arming = True, False
        else:
            self.motion = entry

    def receive_odometry(self, stamp, x, y, yaw, velocity):
        values = (stamp,x,y,yaw,*velocity)
        if (len(velocity) != 2 or any(type(v) not in (int,float) or not math.isfinite(v) for v in values)
                or stamp <= 0):
            self._trip('TRACER_ODOM_INVALID_OR_STALE')
            return
        age = self.now() - stamp
        starting = self.odom is None and not (self.feedback_ready or self.armed or self.arming)
        discard_expired = age > self.config.feedback_timeout and (starting or not self.command_enabled)
        if not discard_expired and not 0 <= age <= self.config.feedback_timeout:
            self._trip(f'TRACER_ODOM_INVALID_OR_STALE:age={age:.6f}')
            return
        if self.odom and stamp <= self.odom[0]:
            if stamp < self.odom[0]:
                self._trip('TRACER_ODOM_TIME_REGRESSION')
            return
        if discard_expired:
            return  # Keep the previous timestamp so _healthy() still reports a gap.
        self.odom = stamp, self.steady(), (x,y,yaw,tuple(velocity))

    def _poll(self):
        receive_policy = getattr(self.transport, 'set_receive_active', None)
        if receive_policy is not None:
            receive_policy(self.armed or self.arming)
        for _ in range(64):
            try:
                frame = self.transport.receive()
            except (OSError,RuntimeError) as exc:
                self._trip('TRACER_CAN_RX_ERROR')
                raise RuntimeError('TRACER_CAN_RX_ERROR') from exc
            if frame is None:
                break
            self.receive_can(*frame)

    def _healthy(self, now, *, can_mode=False):
        if self.fault:
            raise RuntimeError(self.fault+':RESTART_REQUIRED')
        for name, entry in (('SYSTEM',self.system),('MOTION',self.motion),('ODOM',self.odom)):
            timeout = self.config.system_feedback_timeout if name == 'SYSTEM' else self.config.feedback_timeout
            if entry is None:
                raise RuntimeError('TRACER_'+name+'_UNAVAILABLE_OR_STALE:missing')
            source_age, receive_age = now-entry[0], self.steady()-entry[1]
            if not (0 <= source_age <= timeout and 0 <= receive_age <= timeout):
                raise RuntimeError('TRACER_'+name+'_UNAVAILABLE_OR_STALE:'
                    f'source_age_ms={source_age*1000:.3f},receive_age_ms={receive_age*1000:.3f},'
                    f'limit_ms={timeout*1000:.3f}')
        vehicle, mode, voltage, errors = self.system[2]
        if vehicle != 0 or errors:
            raise RuntimeError('TRACER_SYSTEM_FAULT:'+hex(errors))
        if not 18. <= voltage <= 30.:
            raise RuntimeError('TRACER_PROTOCOL_VOLTAGE_MISMATCH:configured_scaled='+str(voltage))
        if can_mode and mode != CAN_MODE:
            raise RuntimeError('TRACER_CAN_MODE_REQUIRED')
        self.feedback_ready = True

    def arm(self):
        if not self.command_enabled:
            raise RuntimeError('TRACER_COMMANDS_DISABLED')
        self._poll()
        self._healthy(self.now())
        if self.armed or self.arming or self.system[2][1] != STANDBY:
            raise RuntimeError('TRACER_ARM_REQUIRES_STANDBY')
        tolerances = (self.profile.feedback_tolerances['base_linear_velocity'],
                      self.profile.feedback_tolerances['base_angular_velocity'])
        if any(abs(v)>tol for pair in (self.motion[2],self.odom[2][3]) for v,tol in zip(pair,tolerances)):
            raise RuntimeError('TRACER_ARM_REQUIRES_STATIONARY_FEEDBACK')
        self.arm_stamp, self.arm_deadline = self.now(), self.steady()+self.config.arm_timeout
        self.arming = True
        self._send(mode_frame(CAN_MODE))

    def write_velocity(self, velocity):
        if not self.command_enabled:
            raise RuntimeError('TRACER_COMMANDS_DISABLED')
        self._healthy(self.now(), can_mode=True)
        if not self.armed:
            raise RuntimeError('TRACER_NOT_ARMED')
        motion_frame(velocity)  # Validate before touching the pending reference.
        if any(abs(v)>self.profile.base_speed(axis)+1e-12 for v,axis in zip(velocity,('linear','angular'))):
            self._trip('TRACER_TEST_SPEED_LIMIT')
            raise RuntimeError(self.fault)
        self.target = tuple(velocity)
        self.deadline = self.steady()+self.config.command_timeout if any(velocity) else None

    def request_stop(self):
        self.target, self.deadline = (0.,0.), None
        if self.armed and self._can_stop():
            self._send(motion_frame(self.target))

    def service(self):
        self._poll()
        if not self.command_enabled:
            return
        tick = self.steady()
        if self.arming and tick >= self.arm_deadline:
            self._trip('TRACER_MODE_ACK_TIMEOUT')
        if not self.armed:
            return
        try:
            self._healthy(self.now(),can_mode=True)
        except RuntimeError as exc:
            self._trip(str(exc))
            return
        if self.last_service is not None and tick-self.last_service > self.config.command_timeout:
            self._trip('TRACER_WRITER_OVERRUN')
            return
        self.last_service = tick
        if self.deadline is not None and tick >= self.deadline:
            self._trip('TRACER_REFERENCE_TIMEOUT')
            return
        if self.last_send is None or tick-self.last_send >= self.config.send_period-1e-9:
            self._send(motion_frame(self.target))
            self.last_send = tick

    def read(self, now, dt):
        self._poll()
        # Frames can arrive after the executor captured its tick time.
        # Check their age after polling, without hiding a later caller time.
        self._healthy(max(now, self.now()))
        x,y,yaw,velocity = self.odom[2]
        # System-mode freshness has its own bound; pose/velocity provenance
        # remains the actual motion/odometry measurement time.
        return BaseReading(min(self.motion[0],self.odom[0]),x,yaw,
                           self.motion[2],False,y=y)

    def close(self):
        try:
            if self.armed and self._can_stop():
                self._send(motion_frame((0.,0.)))
                self._send(mode_frame(STANDBY))
        finally:
            self.armed = self.arming = False
            self.transport.close()

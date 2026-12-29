"""S600 position mapping, feedback and real-time session."""
from collections import deque
from dataclasses import dataclass, field, replace
import math
import time
from .body_controls import BodyControls
from . import timing_trace as trace

class SoemFeedbackGate:
    def __init__(self, mapping, max_age=0.2, future_tolerance=0.05):
        if not 0 < max_age <= 1 or not 0 <= future_tolerance <= max_age:
            raise ValueError('SOEM_FEEDBACK_TIME_CONFIG')
        self.mapping = mapping
        self.max_age = max_age
        self.future_tolerance = future_tolerance
        self.status_time = None
        self.status = {}
        self.raw_positions = None
        self.status_healthy = False
        self.sample = None
        self.last_stamp = 0.

    def observe_status(self, report, received_at):
        self.status_healthy = False
        self.status = {}
        if not math.isfinite(received_at):
            raise ValueError('SOEM_STATUS_TIME')
        fields = {}
        for token in report.split():
            if '=' in token:
                key, value = token.split('=', 1)
                if key in fields:
                    self.sample = None
                    raise ValueError('SOEM_STATUS_DUPLICATE')
                fields[key] = value
        self.status_time = received_at
        self.status = fields
        self.status_healthy = all(fields.get(k) == v for k, v in (
            ('alive', '1'), ('ready', '1'), ('error', '0'), ('hand_held_mask', '0')))
        if not self.status_healthy:
            self.sample = None

    def observe_joint_state(self, names, positions, stamp, received_at):
        if (not isinstance(stamp, (int, float)) or not math.isfinite(stamp) or
                not isinstance(received_at, (int, float)) or not math.isfinite(received_at) or
                stamp <= 0 or stamp <= self.last_stamp or
                stamp - received_at > self.future_tolerance or
                received_at - stamp > self.max_age or
                len(names) != len(positions) or len(set(names)) != len(names) or
                set(names) != set(self.mapping.channels)):
            self.sample = None
            raise ValueError('SOEM_JOINT_STATE_INVALID')
        try:
            raw = dict(zip(names, positions))
            mapped = self.mapping.decode(raw)
        except ValueError as exc:
            self.sample = None
            raise ValueError('SOEM_JOINT_STATE_INVALID') from exc
        self.last_stamp = stamp
        self.sample = (stamp, mapped)
        self.raw_positions = raw

    def latest(self, now):
        if not math.isfinite(now):
            raise ValueError('SOEM_FEEDBACK_TIME')
        if (not self.status_healthy or self.status_time is None or
                now - self.status_time > self.max_age or
                self.status_time - now > self.future_tolerance or
                self.sample is None):
            return None
        stamp, positions = self.sample
        if (now - stamp > self.max_age or
                stamp - now > self.future_tolerance):
            return None
        return stamp, positions

@dataclass(frozen=True)
class Dexbot2Status:
    state: int
    accepted: int
    upstream_sample: int
    arm_mode: int
    write_enable: int
    error: int
    sim_restart: bool
    hand_reset: bool

    @classmethod
    def parse(cls, fields):
        return cls(*(int(fields[name]) for name in ('state', 'accepted', 'upstream_sample',
                    'arm_mode', 'write_enable', 'error')), fields['sim_restart'] == '1', fields['hand_reset'] == '1')


@dataclass(frozen=True)
class Dexbot2Feedback:
    stamp: float
    positions: dict
    status: Dexbot2Status

    @property
    def measured_at(self):
        return self.stamp  # The simulator stamps the joint observation itself.


class Dexbot2Device:
    """Capture held channels and encode arm or arm-and-waist targets."""

    def __init__(self, mapping, arm_names, waist_names=()):
        self.gate = SoemFeedbackGate(mapping)
        self.mapping = mapping
        self.arm_names = frozenset(arm_names)
        self.waist_names = frozenset(waist_names)
        self.context = None

    def snapshot(self, now):
        fields = self.gate.status
        status = None
        if fields and 0 <= now - self.gate.status_time <= self.gate.max_age:
            status = Dexbot2Status.parse(fields)
        sample = self.gate.latest(now)
        if sample is None or status is None:
            return status, None
        sample_stamp, positions = sample
        return status, Dexbot2Feedback(sample_stamp, self._with_passive_joints(positions), status)

    def capture(self, measured=None):
        self.context = self.mapping.capture(self.gate.raw_positions if measured is None else measured)

    def model_positions(self, measured):
        return self._with_passive_joints(self.mapping.decode(measured))

    @staticmethod
    def _with_passive_joints(positions):
        return {**positions, 'xiaotui_joint': -.5 * positions['datui_joint']}

    def invalidate(self):
        self.context = None
        self.mapping.invalidate()

    def encode(self, targets, *, left_hand=(), right_hand=()):
        if targets.keys() not in (self.arm_names, self.arm_names | self.waist_names):
            raise ValueError('DEXBOT2_WIRE_JOINT_LAYOUT')
        if self.context is None:
            raise ValueError('DEXBOT2_WIRE_NOT_CAPTURED')
        positions = dict(self.context)
        positions.update(targets)
        wire = self.mapping.encode(positions)
        if not left_hand and not right_hand:
            return wire
        return (*wire[:18], *(left_hand or wire[18:33]), *(right_hand or wire[33:]))


@dataclass(frozen=True)
class Dexbot2RtFeedback:
    stamp: float
    rt_ns: int
    identity: tuple
    upstream_stamp_ns: int
    accepted_stamp_ns: int
    csp_mask: int
    drive_csp_kp: tuple[float, ...] | None
    status: Dexbot2Status
    hand_pose: bool
    right_hand: tuple[int, int, int] | None
    measured: dict | None
    observed_positions: dict | None
    reference: dict | None
    velocities: dict = field(default_factory=dict)
    source_stamp_ns: int = 0  # unmodified bridge stamp, for ordering and diagnostics
    arm_profile: tuple[float, float] | None = None

    @property
    def measured_at(self):
        return self.stamp

    @property
    def positions(self):
        """Control uses positions only with an admissible full wire frame."""
        return self.observed_positions if self.measured is not None else None

    def acknowledges(self, stamp_ns):
        return 0 < stamp_ns <= self.accepted_stamp_ns


def receipt_state(sample, identity, now_ns, timeout):
    if (sample is None or sample.identity != identity or sample.status.state != Dexbot2RealSession.ACTIVE
            or not sample.status.write_enable or getattr(sample.status, 'error', 0)):
        return 'invalid'
    if not sample.accepted_stamp_ns:
        return 'unconfirmed'
    age_ns = now_ns - sample.accepted_stamp_ns
    if age_ns < -1000:
        return 'future'
    if age_ns >= 200_000_000:
        return 'expired'
    return 'ok' if age_ns <= round(timeout * 1e9) else 'late'


class Dexbot2RtObserver:
    """Consume the bridge's timestamped, single-slot RT observation."""

    def __init__(self, device, *, clock_budget=0.):
        self.clock_budget_ns = round(clock_budget * 1e9)
        self.device = device
        self.sample = None
        self.expires_at = 0.
        self.age_limit = device.gate.max_age
        self.channels = device.mapping.channels
        self.reference_layout = {
            name: (self.channels.index(channel), scale, offset)
            for name, (channel, scale, offset) in device.mapping.transforms.items()
        }

    def observe(self, msg, wall_ns, mono, *, accepted_ns=None, arm_profile=None):
        if not msg.alive:
            self.sample = None
            return
        if arm_profile is not None:
            speed, accel = arm_profile
            if (not 0 <= speed <= math.radians(80.) or not 0 <= accel <= math.radians(300.)
                    or (speed == 0.) != (accel == 0.)):
                raise ValueError('DEXBOT2_RT_PROFILE_INVALID')
        stamp = msg.joints.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        age = (wall_ns - stamp_ns) * 1e-9
        prior = self.latest(mono)
        if (prior is not None and prior.positions is not None and
                prior.identity == (msg.session, msg.writer) and
                ((0 < msg.rt_ns < prior.rt_ns and 0 < stamp_ns < prior.source_stamp_ns) or
                 (msg.rt_ns == prior.rt_ns and msg.rt_ns > 0 and 0 < stamp_ns <= prior.source_stamp_ns
                  and prior.status.state == Dexbot2RealSession.ACTIVE and msg.accepted == prior.status.accepted
                  and msg.upstream_sample == prior.status.upstream_sample
                  and tuple(msg.right_hand) == prior.right_hand)) and
                0 <= msg.accepted <= prior.status.accepted and
                msg.upstream_sample <= prior.status.upstream_sample and
                msg.ready and msg.write_enable and prior.status.write_enable and
                not msg.error and not prior.status.error and msg.hand_reset and not msg.hand_held_mask and
                msg.arm_csp_mask == prior.csp_mask and msg.arm_mode == prior.status.arm_mode and
                msg.state == prior.status.state):
            # Do not overwrite, acknowledge, renew or reprocess an obsolete sample.
            return False
        if not -.1 <= age <= self.age_limit:
            raise ValueError('DEXBOT2_RT_OBSERVATION_STALE')
        identity = msg.session, msg.writer
        previous = self.sample
        if previous is not None and previous.identity != identity:
            previous = None
        status = Dexbot2Status(msg.state, msg.accepted, msg.upstream_sample, msg.arm_mode,
                               msg.write_enable, msg.error, False, msg.hand_reset)
        if previous is not None:
            if msg.rt_ns < previous.rt_ns:
                raise ValueError('DEXBOT2_RT_OBSERVATION_ORDER')
            if msg.rt_ns == previous.rt_ns:
                if (not status.error and not previous.status.error and previous.status.write_enable
                        and status.write_enable and (not msg.ready or not msg.hand_reset or
                        msg.hand_held_mask or msg.arm_csp_mask != previous.csp_mask or
                        status.arm_mode != previous.status.arm_mode or status.state != previous.status.state)):
                    raise ValueError('DEXBOT2_RT_CSP_LOST')
                # A repeated sample cannot renew feedback. Never let a cached
                # healthy sample conceal a newly reported device fault.
                if status.error and not previous.status.error:
                    raise ValueError(f'DEXBOT2_RT_REPORTED:{status.error}')
                if not status.write_enable and previous.status.write_enable:
                    self.sample = replace(previous, status=status, accepted_stamp_ns=0)
                return

        accepted_stamp = 0
        if status.write_enable and status.accepted:
            if accepted_ns is not None:
                # An explicit zero is unknown. Never substitute a different
                # sample's time or advance the receipt on repeated feedback.
                if (status.accepted <= status.upstream_sample and
                        0 < accepted_ns <= msg.upstream_stamp_ns and
                        (status.accepted == status.upstream_sample) == (accepted_ns == msg.upstream_stamp_ns)
                        and (previous is None or not previous.status.write_enable or
                             status.accepted > previous.status.accepted and accepted_ns > previous.accepted_stamp_ns or
                             status.accepted == previous.status.accepted and
                             previous.accepted_stamp_ns in (0, accepted_ns))):
                    accepted_stamp = accepted_ns
            elif status.accepted == status.upstream_sample:
                accepted_stamp = msg.upstream_stamp_ns
            elif previous is not None and previous.status.write_enable and status.accepted >= previous.status.accepted:
                # The current bridge write can be newer than the frame RT accepted.
                accepted_stamp = previous.accepted_stamp_ns
                if 0 < previous.status.upstream_sample <= status.accepted:
                    accepted_stamp = max(accepted_stamp, previous.upstream_stamp_ns)

        measured = positions = reference = gains = None
        velocities = {}
        if msg.joints.name:
            if tuple(msg.joints.name) != tuple(self.channels):
                raise ValueError('DEXBOT2_RT_OBSERVATION_LAYOUT')
            raw = dict(zip(self.channels, msg.joints.position, strict=True))
            positions = self.device.model_positions(raw)
            velocities = {
                name: msg.joints.velocity[i] / scale
                for name, (i, scale, _) in self.reference_layout.items()
                if i < len(msg.joints.velocity) and math.isfinite(msg.joints.velocity[i])
            }
            if 'datui_joint' in velocities:
                velocities['xiaotui_joint'] = -.5 * velocities['datui_joint']
            if msg.ready and not msg.error and not msg.hand_held_mask and msg.hand_reset:
                measured = raw
                reference = {
                    name: (msg.csp_reference[i] - offset) / scale
                    for name, (i, scale, offset) in self.reference_layout.items()
                    if i < len(msg.csp_reference) and math.isfinite(msg.csp_reference[i])
                }
                gains = tuple(msg.drive_csp_kp) or None

        # Mirror the monotonic expiry below. Never move an old sample
        # forward, and never re-stamp a duplicate at a later reception.
        control_ns = wall_ns if 0 < stamp_ns - wall_ns <= self.clock_budget_ns else stamp_ns
        self.sample = Dexbot2RtFeedback(control_ns * 1e-9, msg.rt_ns, identity,
                                       msg.upstream_stamp_ns, accepted_stamp, msg.arm_csp_mask,
                                       gains, status, msg.hand_pose, tuple(msg.right_hand),
                                       measured, positions, reference, velocities, stamp_ns, arm_profile)
        if (accepted_ns is not None and previous is not None and
                0 < previous.status.upstream_sample < status.accepted < status.upstream_sample):
            trace.mark('rt_receipt_gap', self.sample.stamp, identity=identity, rt_ns=msg.rt_ns,
                       previous_upstream=previous.status.upstream_sample,
                       previous_ns=previous.upstream_stamp_ns, accepted=status.accepted,
                       accepted_ns=accepted_stamp, upstream=status.upstream_sample,
                       upstream_ns=msg.upstream_stamp_ns)
        if arm_profile is not None and (previous is None or previous.arm_profile != arm_profile):
            trace.mark('rt_arm_profile', self.sample.stamp, rt_ns=msg.rt_ns,
                       speed_rad_s=speed, accel_rad_s2=accel)
        self.expires_at = mono + self.age_limit - max(age, 0.)

    def latest(self, mono):
        if self.sample is not None and mono <= self.expires_at:
            return self.sample
        return None


class Dexbot2RealSession:
    ZERO, CSP = 0, 2
    DISARMED, WAITING, ACTIVE, FAULT, STOPPED = range(1, 6)
    ALL_CSP = (1 << 14) - 1
    REST_NS = 200_000_000
    MAX_ARM_LEAD, MAX_BODY_DRIFT = map(math.radians, (3., 3.))
    MAX_BODY_TRACKING_ERROR = BodyControls.TRACKING_LIMIT
    MPC_ARM_LEAD = MAX_ARM_LEAD - math.radians(1.)
    HAND_LOW = (0., 0., math.radians(-15.))
    HAND_HIGH = tuple(map(math.radians, (60., 75., 15.)))
    ARM_LIMIT = math.radians(120.)
    HAND_DONE = 4

    def __init__(self, profile, device, drive_gains, send, drop, *, right_hand_release=()):
        self.last_body_error = None
        self.teleop_drive_tracking = False
        self._tracking_runs = {}
        self._tracked_sample = None
        self._tracked_names = set()
        self._tracking_window_ns = round(2 * profile.control_period * 1e9)
        self.profile, self.device, self.send, self.drop = profile, device, send, drop
        self.names = tuple(profile.groups['left_arm']) + tuple(profile.groups['right_arm'])
        self.tolerances = profile.feedback_tolerances
        self.drive_gains = tuple(drive_gains)
        self.history = deque()
        self.phase, self.identity = 'idle', None
        self.requested_release = False
        self.release_confirmed = False
        self.deadline = self.mark = self.stop_rt_ns = 0
        self.hold = self.last_target = None
        if right_hand_release and (len(right_hand_release) != 15 or any(
                not self.HAND_LOW[i % 3] <= angle <= self.HAND_HIGH[i % 3]
                for i, angle in enumerate(right_hand_release))):
            raise ValueError('DEXBOT2_RIGHT_HAND_RELEASE_POSE')
        self.right_hand_release = tuple(right_hand_release)
        self.hand_action = self.hand_mark = 0
        self.hand_outcome = None
        self.hand_valid_until = None
        self.grippers = None

    @property
    def hand_pending(self):
        return self.hand_outcome == 'sent'

    def open_right_hand(self, sample, *, valid_until=None):
        if not self.right_hand_release or self.phase != 'holding' or self.hand_pending:
            raise ValueError('DEXBOT2_RIGHT_HAND_REQUIRES_IDLE_CSP_HOLD')
        sample = self._bound_sample(sample)
        self._check_csp(sample)
        if (not sample.hand_pose or sample.right_hand is None or
                sample.right_hand[0] != self.hand_action or sample.right_hand[1] not in (0, self.HAND_DONE)):
            raise ValueError('DEXBOT2_RIGHT_HAND_NOT_IN_STANDBY')
        self.hand_action += 1
        self.hand_outcome = 'sent'
        self.hand_valid_until = valid_until
        self.hand_mark = self._write(self.hold, self.CSP)

    def _observe_hand(self, sample):
        if not self.hand_pending or not sample.acknowledges(self.hand_mark):
            return
        if sample.right_hand is None or sample.right_hand[0] != self.hand_action:
            raise ValueError('DEXBOT2_RIGHT_HAND_ACTION_NOT_ACKNOWLEDGED')
        self.hand_valid_until = None  # This one-shot ID has now reached RT.
        _, phase, result = sample.right_hand
        if phase == self.HAND_DONE:
            self.hand_outcome = {1: 'reached', 2: 'stopped_short', 3: 'timeout'}.get(result, 'failed')

    def interrupt_hand(self):
        if self.hand_pending:
            self.hand_outcome = 'interrupted'

    def _enter(self, phase, mono, *, mark=0, timeout=None):
        self.phase, self.mark = phase, mark
        self.deadline = mono + (self.profile.stop_timeout if timeout is None else timeout)
        self.history.clear()

    def prepare(self, sample, mono):
        if (self.phase not in ('idle', 'fault') or sample is None or sample.positions is None or not sample.hand_pose or
                sample.status.state != self.DISARMED or sample.status.write_enable):
            raise ValueError('DEXBOT2_PREPARE_REQUIRES_CLEAN_DISARMED_RT')
        if sample.drive_csp_kp is None:
            raise ValueError('DEXBOT2_RT_CSP_FEEDBACK_REQUIRED')
        self._first_frame(sample)
        self.reset_tracking()
        if self.grippers:
            self.grippers.reset()
        self.identity, self.requested_release, self.last_target = sample.identity, False, None
        self.release_confirmed = False
        self.hand_action = self.hand_mark = 0
        self.hand_outcome = self.hand_valid_until = None
        self._enter('waiting_local_arm', mono, timeout=60.)  # SDK local-arm wait.

    def request_stop(self, sample, mono, *, release=False):
        if self.grippers:
            self.grippers.cancel()
        self.requested_release |= release
        if self.phase in ('idle', 'fault', 'releasing', 'stopping') or (self.phase == 'holding' and not release):
            return
        if self.phase == 'active':
            self._check_csp(self._bound_sample(sample))
            self.hold = {name: sample.reference[name] for name in self.last_target}
            self._enter('stopping', mono, mark=self._write(self.hold, self.CSP))
        else:
            self._release(sample, mono)

    def _release(self, sample, mono):
        self.release_confirmed = False
        self.stop_rt_ns = sample.rt_ns if sample is not None else 0
        self.drop()
        self._enter('releasing', mono)

    def _bound_sample(self, sample):
        if sample is None or sample.positions is None or sample.identity != self.identity:
            raise ValueError('DEXBOT2_RT_OBSERVATION_LOST')
        return sample

    def _first_frame(self, sample):
        q = dict(sample.measured)
        # Capture finite-pose hand targets with the SDK's first-frame projection.
        for i, name in enumerate(self.device.mapping.hold_channels):
            original = q[name]
            axis = i % 3
            q[name] = min(self.HAND_HIGH[axis], max(self.HAND_LOW[axis], original))
            if abs(q[name] - original) > math.radians(5.) + 1e-10:
                raise ValueError('DEXBOT2_HAND_CAPTURE_LIMIT:' + name)
        for name, (channel, _, _) in self.device.mapping.transforms.items():
            low, high = self.profile.limits[name]
            if (not low <= sample.positions[name] <= high or
                    (name in self.device.arm_names and not abs(q[channel]) <= self.ARM_LIMIT)):
                raise ValueError('DEXBOT2_RT_FIRST_FRAME_LIMIT:' + channel)
        return q

    def _capture(self, sample):
        self.device.capture(self._first_frame(sample))

    def _write(self, target, mode):
        # Startup and stop references bypass the source executor's limit check.
        for name, pos in target.items():
            low, high = self.profile.limits[name]
            if not low <= pos <= high:
                raise ValueError('DEXBOT2_RT_ARM_LIMIT:' + name)
        return self._send_target(target, mode)

    def _send_target(self, target, mode, *, valid_until=None):
        hand = self.right_hand_release if self.hand_action else ()
        if self.hand_pending and self.hand_valid_until is not None:
            valid_until = self.hand_valid_until if valid_until is None else min(self.hand_valid_until, valid_until)
        if self.grippers:
            left, right, ids = self.grippers.targets(time.monotonic(), self.phase=='active' and mode==self.CSP)
            args = self.device.encode(target, left_hand=left, right_hand=right), mode, ids
        else:
            args = self.device.encode(target, right_hand=hand), mode, (0, self.hand_action)
        stamp = self.send(*args) if valid_until is None else self.send(*args, valid_until=valid_until)
        if mode == self.CSP:
            self.last_target = target
        return stamp

    def _rest(self, sample, target=None):
        if self.history and sample.rt_ns == self.history[-1]:
            return False
        names = self.names if target is None else target
        if (not all(abs(sample.velocities.get(n, math.inf)) <= self.tolerances['joint_velocity'] for n in names)
                or (target is not None and not all(
                    abs(sample.reference.get(n, math.nan) - q) <= self.tolerances['joint_position']
                    for n, q in target.items()))):
            self.history.clear()
            return False
        self.history.append(sample.rt_ns)
        return len(self.history) >= 3 and sample.rt_ns - self.history[0] >= self.REST_NS

    def _check_csp(self, sample):
        status = sample.status
        if (status.state != self.ACTIVE or status.arm_mode != self.CSP or
                sample.csp_mask != self.ALL_CSP or sample.drive_csp_kp != self.drive_gains or
                not status.write_enable):
            raise ValueError('DEXBOT2_RT_CSP_LOST')
        if self.last_target:
            if not self.last_target.keys() <= sample.reference.keys():
                raise ValueError('DEXBOT2_RT_WAIST_REFERENCE_LOST')
            self._check_lead(self.last_target, sample, 'DEXBOT2_RT_TRACKING_ERROR')
        for name in self.device.context.keys() - self.last_target.keys():
            if abs(sample.positions[name] - self.device.context[name]) > self.MAX_BODY_DRIFT:
                raise ValueError('DEXBOT2_RT_BODY_DRIFT:' + name)

    def reset_tracking(self):
        self._tracking_runs.clear()
        self._tracked_sample = None
        self._tracked_names.clear()

    def _tracking_trip(self, name, rt_ns, error, outside):
        """One vote per joint per RT sample, shared by observation and send."""
        if not outside:
            self._tracking_runs.pop(name, None)
            return False
        previous = self._tracking_runs.get(name)
        if previous is None:
            self._tracking_runs[name] = (rt_ns, rt_ns, error, 0, False)
            return False
        first, last, magnitude, rises, tripped = previous
        if rt_ns <= last or tripped:
            return tripped
        rises = rises + 1 if error > magnitude else 0
        # Elapsed RT time, never callback count. Two consecutive increases
        # among three over-limit samples can trip before the window expires.
        tripped = rt_ns - first >= self._tracking_window_ns or rises >= 2
        self._tracking_runs[name] = (first, rt_ns, error, rises, tripped)
        return tripped

    def _check_lead(self, target, sample, code):
        arms, body = self.device.arm_names, self.device.waist_names
        # One immutable RT observation can be consumed by observation, preview
        # and write. Only the measured-to-CSP comparison is shared. Always
        # validate the new target, including on the final write.
        if not all(map(math.isfinite, target.values())):
            raise ValueError(code)
        if self.teleop_drive_tracking:
            if self._tracked_sample is not sample:
                self._tracked_sample = sample
                self._tracked_names.clear()
            elif target.keys() <= self._tracked_names:
                return
        if self.teleop_drive_tracking and trace._enabled:
            for stage, group in (('arm_tracking', arms), ('body_tracking', body)):
                names = [n for n in target if n in group and n not in self._tracked_names]
                if names:
                    trace.mark(stage, sample.measured_at, check=code, rt_ns=sample.rt_ns,
                               names=names, target_rad=[target[n] for n in names],
                               measured_rad=[sample.positions[n] for n in names],
                               csp_rad=[sample.reference.get(n) for n in names])
        for name, position in target.items():
            if not self.teleop_drive_tracking or (name not in arms and name not in body):
                limit = self.MAX_ARM_LEAD if name in arms else self.MAX_BODY_DRIFT
                if not abs(position - sample.positions[name]) <= limit:
                    raise ValueError(code)
                continue
            if name in self._tracked_names:
                continue
            # Both groups use the same RT sample. Their boundary operators differ.
            is_body = name in body
            csp = sample.reference.get(name, math.nan)
            measured = sample.positions.get(name, math.nan)
            if not math.isfinite(csp) or not math.isfinite(measured):
                fault = 'DEXBOT2_INVALID_BODY_FEEDBACK' if is_body else 'DEXBOT2_INVALID_DRIVE_FEEDBACK'
            else:
                error = abs(csp - measured)
                outside = error >= self.MAX_BODY_TRACKING_ERROR - 1.e-12 if is_body else error > self.MAX_ARM_LEAD
                if not self._tracking_trip(name, sample.rt_ns, error, outside):
                    self._tracked_names.add(name)
                    continue
                fault = 'DEXBOT2_BODY_RT_TO_MEASURED' if is_body else 'DEXBOT2_RT_DRIVE_TRACKING_ERROR'
            reason = fault + ':' + name
            if is_body:
                self.last_body_error = reason
                trace.mark('body_error', sample.measured_at, check=reason, rt_ns=sample.rt_ns)
            raise ValueError(reason)

    def limit_mpc_position(self, name, position, sample):
        if name in self.device.arm_names:
            lead = self.MPC_ARM_LEAD
            current = sample.reference[name]
            measured = sample.positions[name]
            low = max(current - lead, math.nextafter(measured - self.MAX_ARM_LEAD, measured))
            high = min(current + lead, math.nextafter(measured + self.MAX_ARM_LEAD, measured))
            if low <= high:
                return min(high, max(low, position))
            # Preserve the RT bound so the send guard rejects a disjoint range.
            return min(current + lead, max(current - lead, position))
        return position

    def check_target(self, target, sample):
        if not target.keys() <= sample.reference.keys():
            raise ValueError('DEXBOT2_RT_WAIST_REFERENCE_LOST')
        self._check_lead(target, sample, 'DEXBOT2_RT_TARGET_LEAD')

    def publish_target(self, target, *, valid_until=None):
        return self._send_target(target, self.CSP, valid_until=valid_until)

    def step(self, sample, mono):
        phase = self.phase
        if phase in ('idle', 'fault'):
            return
        if phase not in ('holding', 'active') and mono > self.deadline:
            raise ValueError('DEXBOT2_RT_' + phase.upper() + '_TIMEOUT')
        if phase == 'releasing':
            if sample is not None and sample.identity != self.identity:
                self.phase = 'fault'
            elif sample is not None and sample.rt_ns > self.stop_rt_ns:
                state = sample.status.state
                if state == self.DISARMED and not sample.status.write_enable:
                    self.release_confirmed = True
                    self.phase, self.identity = 'idle', None
                elif state in (self.FAULT, self.STOPPED):
                    self.phase = 'fault'
            return

        sample = self._bound_sample(sample)
        status = sample.status
        if phase == 'waiting_local_arm':
            if status.state == self.DISARMED:
                return
            if status.state != self.WAITING:
                raise ValueError('DEXBOT2_RT_EXPECTED_LOCAL_ARM')
            self._capture(sample)
            zero = {n: sample.positions[n] for n in self.names}
            self._enter('capturing', mono, mark=self._write(zero, self.ZERO))
            return
        if phase == 'capturing':
            if status.state not in (self.WAITING, self.ACTIVE) or status.arm_mode != self.ZERO:
                raise ValueError('DEXBOT2_RT_CAPTURE_LOST')
            zero = {n: sample.positions[n] for n in self.names}
            if status.state == self.ACTIVE and sample.acknowledges(self.mark) and self._rest(sample):
                self._capture(sample)
                self.hold = zero
                self._enter('enabling_csp', mono, mark=self._write(zero, self.CSP))
            else:
                self._write(zero, self.ZERO)
            return
        if phase == 'enabling_csp':
            if status.state != self.ACTIVE:
                raise ValueError('DEXBOT2_RT_CSP_ENABLE_LOST')
            if (status.arm_mode == self.CSP and sample.csp_mask == self.ALL_CSP and
                    sample.drive_csp_kp and all(sample.drive_csp_kp) and sample.acknowledges(self.mark)):
                if sample.drive_csp_kp != self.drive_gains:
                    raise ValueError('DEXBOT2_RT_CSP_GAIN_MISMATCH')
                if self._rest(sample, self.hold):
                    self.phase = 'holding'
            else:
                self.history.clear()
            self._write(self.hold, self.CSP)
            return

        self._check_csp(sample)
        self._observe_hand(sample)
        if phase == 'active':
            return
        if phase == 'stopping' and sample.acknowledges(self.mark) and self._rest(sample, self.hold):
            if self.requested_release:
                self._release(sample, mono)
                return
            self.device.context.update({n: self.hold[n] for n in self.device.waist_names & self.hold.keys()})
            self.phase = 'holding'
        self._write(self.hold, self.CSP)

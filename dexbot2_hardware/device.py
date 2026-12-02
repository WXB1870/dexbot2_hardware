"""S600 position mapping, feedback and real-time session."""
from collections import deque
from dataclasses import dataclass, field, replace
import math
from bindu_contracts.profile import FEEDBACK_MAX_AGE

class SoemFeedbackGate:
    def __init__(self, mapping, max_age=FEEDBACK_MAX_AGE, future_tolerance=0.05):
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
        self.last_published_stamp = 0.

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

    def take(self, now):
        sample = self.latest(now)
        if sample is None or sample[0] <= self.last_published_stamp:
            return None
        self.last_published_stamp = sample[0]
        return sample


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

    def encode(self, targets, *, right_hand=()):
        if targets.keys() not in (self.arm_names, self.arm_names | self.waist_names):
            raise ValueError('DEXBOT2_WIRE_JOINT_LAYOUT')
        if self.context is None:
            raise ValueError('DEXBOT2_WIRE_NOT_CAPTURED')
        positions = dict(self.context)
        positions.update(targets)
        wire = self.mapping.encode(positions)
        return (*wire[:-15], *right_hand) if right_hand else wire


@dataclass(frozen=True)
class Dexbot2RtFeedback:
    stamp: float
    measured_at: float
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

    @property
    def positions(self):
        """Control uses positions only with an admissible full wire frame."""
        return self.observed_positions if self.measured is not None else None

    def acknowledges(self, stamp_ns):
        return 0 < stamp_ns <= self.accepted_stamp_ns


class Dexbot2RtObserver:
    """Consume the bridge's timestamped, single-slot RT observation."""

    def __init__(self, device):
        self.device = device
        self.sample = None
        self.expires_at = 0.
        self.age_limit = device.gate.max_age
        arm_channels = device.mapping.channels[:14]
        self.arm_layout = {name: (arm_channels.index(channel), scale, offset)
                           for name, (channel, scale, offset) in device.mapping.transforms.items()
                           if name in device.arm_names}
        body_channels = device.mapping.channels[14:18]
        self.waist_layout = {name: (body_channels.index(channel), scale, offset)
                             for name, (channel, scale, offset) in device.mapping.transforms.items()
                             if name in device.waist_names}

    def observe(self, report, wall_ns, mono):
        self.device.gate.observe_status(report, mono)
        fields = self.device.gate.status
        if fields.get('arm_observation') != '1':
            self.sample = None
            return
        status = Dexbot2Status.parse(fields)
        rt_ns, session, writer, bridge_ns, rt_age_ns, upstream_stamp_ns = (
            int(fields[name]) for name in ('rt_ns', 'rt_session', 'writer', 'bridge_ns',
                                           'rt_age_ns', 'upstream_stamp_ns'))
        age = (wall_ns - bridge_ns) * 1e-9
        if min(rt_ns, session, writer, bridge_ns) <= 0 or not -.1 <= age <= self.age_limit:
            raise ValueError('DEXBOT2_RT_OBSERVATION_CLOCK')
        identity = session, writer
        previous = self.sample
        if previous is not None and previous.identity != identity:
            previous = None
        if previous is not None:
            if rt_ns < previous.rt_ns:
                raise ValueError('DEXBOT2_RT_OBSERVATION_ORDER')
            if rt_ns == previous.rt_ns:
                if not status.write_enable and previous.status.write_enable:
                    self.sample = replace(previous, status=status, accepted_stamp_ns=0)
                return
        accepted_stamp_ns = 0
        if status.write_enable == 1 and status.accepted:
            if status.accepted == status.upstream_sample:
                accepted_stamp_ns = upstream_stamp_ns
            elif previous is not None and previous.status.write_enable and status.accepted >= previous.status.accepted:
                # The bridge can report a newer write alongside this RT cycle.
                # A previously observed sequence supplies a lower bound on the applied stamp.
                accepted_stamp_ns = previous.accepted_stamp_ns
                if 0 < previous.status.upstream_sample <= status.accepted:
                    accepted_stamp_ns = max(accepted_stamp_ns, previous.upstream_stamp_ns)
        measured = positions = reference = drive_csp_kp = None
        csp_mask = 0
        total_age = rt_age_ns * 1e-9 + max(age, 0.)
        control_ready = self.device.gate.status_healthy and status.hand_reset
        # The paired bridge emits q48 only for a coherent, measured frame.
        if control_ready or (fields.get('alive') == '1' and fields.get('ready') == '1' and 'q48' in fields):
            if not 0 <= total_age <= self.age_limit:
                raise ValueError('DEXBOT2_RT_OBSERVATION_STALE')
            q = tuple(map(float, fields['q48'].split(',')))
            if len(q) != len(self.device.mapping.channels):
                raise ValueError('DEXBOT2_RT_OBSERVATION_LAYOUT')
            raw = dict(zip(self.device.mapping.channels, q))
            positions = self.device.model_positions(raw)
            if control_ready:
                measured = raw
        if control_ready:
            r = tuple(map(float, fields['csp_reference'].split(',')))
            if len(r) != 14:
                raise ValueError('DEXBOT2_RT_OBSERVATION_LAYOUT')
            reference = {n: (r[i]-offset)/scale for n, (i, scale, offset) in self.arm_layout.items()}
            if not all(math.isfinite(v) for v in reference.values()):
                raise ValueError('DEXBOT2_RT_REFERENCE_INVALID')
            if 'body_reference' in fields:
                body = tuple(map(float, fields['body_reference'].split(',')))
                if len(body) == 4:
                    reference.update({n: (body[i]-offset)/scale for n, (i, scale, offset) in self.waist_layout.items()
                                      if math.isfinite(body[i])})
            csp_mask = int(fields['arm_csp_mask'])
            if 'drive_csp_kp' in fields:
                drive_csp_kp = tuple(map(float, fields['drive_csp_kp'].split(',')))
                if len(drive_csp_kp) != 14 or not all(0 <= kp <= 300 for kp in drive_csp_kp):
                    raise ValueError('DEXBOT2_RT_CSP_GAIN_INVALID')
        right_hand = (tuple(int(fields['hand_r_' + key]) for key in ('action', 'phase', 'result'))
                      if 'hand_r_action' in fields else None)
        dt = (rt_ns - previous.rt_ns) * 1e-9 if previous is not None else 0.
        velocities = ({n: (p - previous.observed_positions[n]) / dt for n, p in positions.items()}
                      if 0. < dt <= self.age_limit and positions and previous.observed_positions else {})
        self.sample = Dexbot2RtFeedback(bridge_ns * 1e-9, (bridge_ns - rt_age_ns) * 1e-9,
                                       rt_ns, identity, upstream_stamp_ns, accepted_stamp_ns,
                                       csp_mask, drive_csp_kp, status, fields['hand_pose'] == '1',
                                       right_hand, measured, positions, reference, velocities)
        self.expires_at = mono + self.age_limit - total_age

    def latest(self, mono):
        if self.sample is not None and mono <= self.expires_at:
            return self.sample
        return None


class Dexbot2RealSession:
    ZERO, CSP = 0, 2
    DISARMED, WAITING, ACTIVE, FAULT, STOPPED = range(1, 6)
    ALL_CSP = (1 << 14) - 1
    REST_NS = 200_000_000
    MAX_ARM_LEAD, MAX_BODY_DRIFT = map(math.radians, (3., 1.))
    MPC_ARM_LEAD = MAX_ARM_LEAD - math.radians(1.)
    HAND_LOW = (0., 0., math.radians(-15.))
    HAND_HIGH = tuple(map(math.radians, (60., 75., 15.)))
    ARM_LIMIT = math.radians(120.)
    HAND_DONE = 4

    def __init__(self, profile, device, drive_gains, send, drop, *, right_hand_release=()):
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
        self.identity, self.requested_release, self.last_target = sample.identity, False, None
        self.release_confirmed = False
        self.hand_action = self.hand_mark = 0
        self.hand_outcome = self.hand_valid_until = None
        self._enter('waiting_local_arm', mono, timeout=60.)  # SDK local-arm wait.

    def request_stop(self, sample, mono, *, release=False):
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
        args = self.device.encode(target, right_hand=hand), mode, (0, self.hand_action)
        stamp = self.send(*args) if valid_until is None else self.send(*args, valid_until=valid_until)
        if mode == self.CSP:
            self.last_target = target
        return stamp

    def _rest(self, sample, target=None):
        if self.history and sample.rt_ns == self.history[-1]:
            return False
        names = self.names if target is None else target
        if (any(abs(sample.velocities.get(n, math.inf)) > self.tolerances['joint_velocity'] for n in names)
                or (target is not None and any(abs(sample.reference[n] - q) > self.tolerances['joint_position']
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

    def _check_lead(self, target, sample, code):
        for name, position in target.items():
            limit = self.MAX_ARM_LEAD if name in self.device.arm_names else self.MAX_BODY_DRIFT
            if abs(position - sample.positions[name]) > limit:
                raise ValueError(code)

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

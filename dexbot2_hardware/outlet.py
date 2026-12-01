"""Orin command outlet shared by real and simulated device sessions."""
import json
import math
import os
import time

from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import MultiDOFJointTrajectory

from bindu_contracts.resources import package_share
from bindu_contracts.teleoperation import VRFrame
from bindu_interfaces.msg import VRInput
from bindu_interfaces.srv import GripperControl
from bindu_runtime.common import seconds, spin
from bindu_runtime.robot_setup import RobotSetup

from .device import Dexbot2Device, Dexbot2RealSession, Dexbot2RtObserver
from .sources import Dexbot2Mpc, Dexbot2MpcReference, Dexbot2Teleop
from .tracer import Dexbot2Tracer


class Dexbot2Execution:
    """Serial execution contract; publish only a new, live source update.

    The ROS application performs device start/stop and selects the
    post-handoff positions from which command generation begins.
    """

    def __init__(self, profile, publish, *, publish_mobile=None, limit_mpc_position=None):
        self.profile = profile
        self.publish = publish
        self.publish_mobile = publish_mobile
        self.limit_mpc_position = limit_mpc_position
        self.arm_names = tuple(profile.groups['left_arm']) + tuple(profile.groups['right_arm'])
        self.mode = None
        self.epoch = 0
        self.reference = {}
        self.started_at = self.last_observed = 0.
        self.last_progress = 0.

    def begin(self, mode, positions, now, monotonic_now, *, joints=None):
        if self.mode is not None:
            raise ValueError('DEXBOT2_BEGIN_STATE')
        self.reference = {name: positions[name] for name in (self.arm_names if joints is None else joints)}
        self.started_at = self.last_observed = now
        self.last_progress = monotonic_now
        self.epoch += 1
        self.mode = mode
        return self.epoch

    def end(self):
        self.mode = None
        self.reference = {}

    @property
    def active_epoch(self):
        return self.epoch if self.mode is not None else None

    def expired(self, monotonic_now):
        return (self.mode is not None and
                monotonic_now - self.last_progress > self.profile.max_tick_gap)

    def _current(self, session, source, observed, valid_until, now, monotonic_now):
        return (session == self.epoch and self.mode == source and
                self.last_observed < observed <= now <= valid_until and
                not self.expired(monotonic_now))

    def submit_teleop(self, session, target, observed, valid_until, now, monotonic_now):
        if not self._current(session, 'teleop', observed, valid_until, now, monotonic_now):
            return False
        if not target or not target.keys() <= self.reference.keys():
            raise ValueError('DEXBOT2_TELEOP_JOINTS')
        reference = {**self.reference, **target}
        self._submit(reference, observed, monotonic_now)
        return True

    def submit_mpc(self, session, velocities, observed, valid_until, now, monotonic_now, *, base_velocity=None):
        if not self._current(session, 'mpc', observed, valid_until, now, monotonic_now):
            return False
        dt = observed - self.last_observed
        if dt > self.profile.max_tick_gap or velocities.keys() != self.reference.keys():
            raise ValueError('DEXBOT2_MPC_JOINTS_OR_INTERVAL')
        reference = {}
        for name, velocity in velocities.items():
            if not math.isfinite(velocity):
                raise ValueError('DEXBOT2_MPC_VELOCITY:' + name)
            speed = self.profile.speed(name)
            low, high = self.profile.limits[name]
            position = self.reference[name] + min(speed, max(-speed, velocity)) * dt
            if self.limit_mpc_position is not None:
                position = self.limit_mpc_position(name, position)
            reference[name] = min(high, max(low, position))
        self._submit(reference, observed, monotonic_now, base_velocity)
        return True

    def _submit(self, reference, observed, monotonic_now, base_velocity=None):
        for name, position in reference.items():
            low, high = self.profile.limits[name]
            if not math.isfinite(position) or not low <= position <= high:
                raise ValueError('DEXBOT2_TARGET_LIMIT:' + name)
        if base_velocity is None:
            self.publish(reference)
        else:
            self.publish_mobile(reference, base_velocity)
        self.reference = reference
        self.last_observed = observed
        self.last_progress = monotonic_now


class Dexbot2Node(Node):
    def __init__(self, runtime_mode, *, publish_mobile=None, limit_mpc_position=None):
        self.runtime_mode = runtime_mode
        super().__init__('dexbot2_' + ('real' if runtime_mode == 'real' else 'sim'))
        from soem_shm_control.msg import RobotCommand

        self.command_type = RobotCommand
        share = package_share('dexbot2_hardware')
        default_robot = share / 'config/robot_wheel_gen2.json'
        robot_config = self.declare_parameter('robot_config', str(default_robot),
                                              descriptor=ParameterDescriptor(read_only=True)).value
        self.robot = RobotSetup.load(robot_config)
        self.device = Dexbot2Device(self.robot.position_mapping,
                                    self.robot.active_joints, self.robot.profile.groups.get('waist', ()))
        self.execution = Dexbot2Execution(self.robot.profile, self._publish_target, publish_mobile=publish_mobile,
                                          limit_mpc_position=limit_mpc_position)
        namespace = '/robot' if runtime_mode == 'real' else '/dexbot2_sim'
        self.command_topic = namespace + '/joint_position_command'
        self.status_topic = namespace + '/shm_status'

        self.create_subscription(String, self.status_topic, self._observe_status, 1)
        self.create_subscription(VRInput, 'teleop/vr/input', self._on_frame, 5)
        state_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(String, '~/state', state_qos)
        for mode in ('teleop', 'mpc', 'cancel'):
            self.create_service(Trigger, '~/' + mode, lambda request, reply, m=mode: self._select(m, reply))

        self.command_pub = self.teleop = self.mpc = None
        self.mpc_configuration_errors = {}
        self.requested = self.future = None
        self.phase, self.reason = 'idle', ''
        self.frames = {}
        self.last_stamp_ns = 0
        self.sent_count = 0
        self.report = None
        self.create_timer(self.robot.profile.control_period, self._tick)
        self.get_logger().info(f'{self.robot.robot_id} configuration {self.robot.digest}')

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _observe_status(self, msg):
        raise NotImplementedError

    def _on_frame(self, msg):
        if msg.runtime_mode != self.runtime_mode or msg.side not in self.robot.single_arm:
            return
        frame = VRFrame(msg.source_id, msg.seq, seconds(msg.stamp), msg.side, tuple(msg.pose),
                        msg.grip, msg.trigger, msg.init, msg.stop, msg.valid, msg.clutch_seq,
                        head_pose=tuple(msg.head_pose), head_stamp=seconds(msg.head_stamp),
                        head_age_s=msg.head_age_s, head_source_id=msg.head_source_id, head_seq=msg.head_seq)
        self.frames[msg.side] = frame

    def _select(self, mode, reply):
        try:
            if mode in self.mpc_configuration_errors:
                raise ValueError(self.mpc_configuration_errors[mode])
            self._request_source(mode)
        except (ValueError, RuntimeError) as exc:
            reply.success, reply.message = False, str(exc)
            return reply
        reply.success, reply.message = True, 'Requested ' + mode
        return reply

    def _ready(self, now, feedback):
        if self.requested == 'teleop':
            if self.teleop is None:
                self.teleop = Dexbot2Teleop(self.robot.single_arm_configs)
            self.teleop.frames = self.frames
            return self.teleop.ready(now)
        if self.mpc is None:
            self.mpc = self._make_mpc(feedback)
        return self.mpc.ready()

    def _begin_source(self, positions, now, monotonic_now):
        mode = 'mpc' if self.requested == 'mpc_fixed' else self.requested
        joints = self.mpc.command_joints if mode == 'mpc' else self.execution.arm_names
        self.execution.begin(mode, positions, now, monotonic_now, joints=joints)
        if mode == 'teleop':
            self.teleop.reset()
        self.phase, self.reason = 'active', ''

    def _advance_source(self, feedback, now, monotonic_now):
        if self.execution.expired(monotonic_now):
            raise ValueError('DEXBOT2_SOURCE_INTERRUPTED')
        source = self.teleop if self.execution.mode == 'teleop' else self.mpc
        source.tick(self.execution, feedback, now, monotonic_now)

    def _publish_target(self, reference):
        self._publish(self.device.encode(reference))

    def _publish(self, positions, *, arm_mode=0, kp=None, hand_action=(0, 0)):
        if self.count_publishers(self.command_topic) != 1 or self.command_pub.get_subscription_count() == 0:
            raise RuntimeError('DEXBOT2_COMMAND_GRAPH_CHANGED')
        now_ns = self.get_clock().now().nanoseconds
        if now_ns <= self.last_stamp_ns:
            raise RuntimeError('DEXBOT2_COMMAND_CLOCK')
        msg = self.command_type()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(now_ns, 1_000_000_000)
        msg.name = list(self.device.mapping.channels)
        msg.position = list(positions)
        msg.arm_mode = arm_mode
        msg.arm_kp = [0.] * 14 if kp is None else kp
        msg.arm_kd = [0.] * 14
        msg.hand_action = list(hand_action)
        self.command_pub.publish(msg)
        self.last_stamp_ns = now_ns
        self.sent_count += 1
        return now_ns

    def _open_publisher(self):
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.command_pub = self.create_publisher(self.command_type, self.command_topic, qos)

    def _drop_publisher(self):
        if self.command_pub is not None:
            self.destroy_publisher(self.command_pub)
            self.command_pub = None
        self.device.invalidate()

    def _clear_mpc(self):
        if self.mpc is not None:
            self.mpc.close()
            self.mpc = None

    def _abort(self, reason):
        self.get_logger().warn(reason)
        self.execution.end()
        self.requested = self.future = None
        self._drop_publisher()
        self._clear_mpc()
        self.phase, self.reason = 'idle', reason

    def _snapshot(self, now, monotonic_now):
        return self.device.snapshot(now)

    def _tick(self):
        status = None
        try:
            now = self._now()
            if self.get_parameter('use_sim_time').value:
                raise RuntimeError('DEXBOT2_REQUIRES_WALL_CLOCK')
            monotonic_now = time.monotonic()
            status, feedback = self._snapshot(now, monotonic_now)
            self._advance(feedback, now, monotonic_now)
        except (KeyError, OSError, RuntimeError, ValueError) as exc:
            if self.reason != str(exc) or self.phase != 'idle':
                self._abort(str(exc))
        report = dict(phase=self.phase, requested=self.requested, reason=self.reason,
                      epoch=self.execution.epoch, sent=self.sent_count,
                      sent_stamp_ns=self.last_stamp_ns, rt_state=status.state if status else None,
                      rt_error=status.error if status else None,
                      accepted=status.accepted if status else None,
                      upstream_sample=status.upstream_sample if status else None,
                      write_enable=status.write_enable if status else None)
        report.update(self._device_report())
        if report != self.report:
            self.state_pub.publish(String(data=json.dumps(report)))
            self.report = report

    def _device_report(self):
        return {}

    def destroy_node(self):
        self.execution.end()
        self._drop_publisher()
        if self.teleop is not None:
            self.teleop.close()
        self._clear_mpc()
        return super().destroy_node()


class Dexbot2Real(Dexbot2Node):
    def __init__(self, compliance_factory=None, *, tracer_factory=Dexbot2Tracer):
        super().__init__('real', publish_mobile=self._publish_mobile, limit_mpc_position=self._limit_mpc_position)
        readonly = ParameterDescriptor(read_only=True)
        self.enabled = self.declare_parameter('command_enabled', False, descriptor=readonly).value
        gains = self.declare_parameter('arm_kp_raw', [0], descriptor=readonly).value
        if self.enabled and (len(gains) != 14 or any(not 1 <= gain <= 300 for gain in gains)):
            raise ValueError('DEXBOT2_REAL_CONFIGURE_14_DRIVE_CSP_GAINS')
        self.gains = [float(gain) for gain in gains]
        self.displacement = self.declare_parameter(
            'right_wrist_displacement_m', [0., 0., 0.], descriptor=readonly).value
        if len(self.displacement) != 3 or not all(map(math.isfinite, self.displacement)):
            raise ValueError('DEXBOT2_MPC_WRIST_DISPLACEMENT')
        self.ocs2_bridge = self.declare_parameter('ocs2_bridge', '', descriptor=readonly).value
        mobile = self.declare_parameter('tracer_enabled', False, descriptor=readonly).value
        self.nominal_base = self.declare_parameter('mpc_nominal_base', False, descriptor=readonly).value
        self.waist_enabled = self.declare_parameter('tracer_waist_enabled', False, descriptor=readonly).value
        if self.waist_enabled and not mobile:
            raise ValueError('DEXBOT2_WAIST_MPC_REQUIRES_TRACER')
        if self.nominal_base and not mobile:
            raise ValueError('DEXBOT2_NOMINAL_BASE_REQUIRES_TRACER')
        task_file = 'mpc_tracer_waist.info' if self.waist_enabled else (
            'mpc_tracer.info' if mobile else 'mpc_fixed_base_sim.info')
        task = str(self.robot.path.parent / task_file)
        self.mpc_tasks = {'mpc': self.declare_parameter('mpc_task', task, descriptor=readonly).value}
        self.reference_topic = self.declare_parameter('mpc_reference_topic', '', descriptor=readonly).value
        self.mpc_reference = None
        self.reference_after = self.mpc_selected_at = self.hand_request_after = 0.
        if self.reference_topic:
            self.create_subscription(MultiDOFJointTrajectory, self.reference_topic,
                                     lambda msg: self._on_mpc_reference(msg, 'mpc'), 1)
        if self.ocs2_bridge:
            import pinocchio  # Load native dependencies before opening a command endpoint.
        self.observer = Dexbot2RtObserver(self.device)
        hand_release = self.declare_parameter('right_hand_release_rad', [], descriptor=ParameterDescriptor(
            read_only=True, dynamic_typing=True)).value
        self.real_session = Dexbot2RealSession(
            self.robot.profile, self.device, self.gains, self._send, self._drop_publisher,
            right_hand_release=hand_release)
        if (compliance_factory is not None or mobile) and not self.reference_topic:
            raise ValueError('DEXBOT2_REQUIRES_ONLINE_MPC_REFERENCE')
        self.base = tracer_factory(self) if mobile else None
        self.compliance = compliance_factory(self) if compliance_factory is not None else None
        if getattr(self.compliance, 'motion_reference', None) is not None and not (
                self.nominal_base and self.waist_enabled):
            raise ValueError('DEXBOT2_MPC_GATED_MOTION_REQUIRES_NOMINAL_BASE_AND_WAIST')
        self.base_observation = None
        if mobile:
            fixed_task = str(self.robot.path.parent / 'mpc_fixed_base_sim.info')
            self.mpc_tasks['mpc_fixed'] = self.declare_parameter(
                'mpc_fixed_task', fixed_task, descriptor=readonly).value
            self.create_subscription(MultiDOFJointTrajectory, 'mpc/fixed_reference',
                                     lambda msg: self._on_mpc_reference(msg, 'mpc_fixed'), 1)
            self.create_service(Trigger, '~/mpc_fixed', lambda request, reply: self._select('mpc_fixed', reply))
        bridge_available = os.access(self.ocs2_bridge, os.X_OK)
        self.mpc_configuration_errors = {mode: 'DEXBOT2_CONFIGURE_OCS2_BRIDGE_AND_TASK'
                                         for mode, task in self.mpc_tasks.items()
                                         if not bridge_available or not os.path.isfile(task)}
        self.create_service(Trigger, '~/prepare', self._prepare)
        self.create_service(Trigger, '~/release', lambda request, reply: self._select('release', reply))
        if hand_release:
            self.create_service(GripperControl, '~/open_right_hand', self._open_right_hand)

    def _on_mpc_reference(self, msg, source):
        if self.requested != source:
            return
        stamp = seconds(msg.header.stamp)
        now = self._now()
        if not self.reference_after < stamp <= now:
            return
        self.reference_after = stamp
        try:
            mobile = self.base is not None and source == 'mpc'
            frame = self.base.odom_frame if mobile else self.robot.base_frame
            planar = self.base.base_frame if mobile and self.nominal_base else None
            self.mpc_reference = Dexbot2MpcReference.from_trajectory(stamp, msg, frame, planar_frame=planar)
        except ValueError as exc:
            self.mpc_reference = None
            if self.phase == 'active':
                self._abort(str(exc))
            else:
                self.reason = str(exc)

    def _observe_status(self, msg):
        try:
            self.observer.observe(msg.data, self.get_clock().now().nanoseconds, time.monotonic())
        except (KeyError, ValueError) as exc:
            self.observer.sample = None
            if self.command_pub is not None:
                self._abort(str(exc))

    def _snapshot(self, now, monotonic_now):
        sample = self.observer.latest(monotonic_now)
        return (sample.status if sample else None), sample

    def _prepare(self, request, reply):
        if not self.enabled:
            reply.success, reply.message = False, 'DEXBOT2_COMMAND_DISABLED'
            return reply
        mono = time.monotonic()
        sample = self.observer.latest(mono)
        try:
            if self.base is not None and self.base.phase not in ('idle', 'stopped'):
                raise ValueError('DEXBOT2_TRACER_STOP_UNCONFIRMED')
            if self.count_publishers(self.command_topic):
                raise ValueError('DEXBOT2_EXISTING_COMMAND_PUBLISHER')
            status_sources = self.get_publishers_info_by_topic(self.status_topic)
            receivers = self.get_subscriptions_info_by_topic(self.command_topic)
            if (len(status_sources) != 1 or status_sources[0].node_name != 'soem_shm_bridge' or
                    sum((n.node_name, n.node_namespace) ==
                        (status_sources[0].node_name, status_sources[0].node_namespace) for n in receivers) != 1):
                endpoints = [(n.node_name, n.node_namespace) for n in status_sources + receivers]
                raise ValueError('DEXBOT2_EXPECTED_S600_BRIDGE:' + repr(endpoints))
            self.real_session.prepare(sample, mono)
            self._open_publisher()
            self.reason = 'WAITING_FOR_S600_LOCAL_ARM'
        except (RuntimeError, ValueError) as exc:
            reply.success, reply.message = False, str(exc)
            return reply
        reply.success, reply.message = True, self.reason
        return reply

    def _open_right_hand(self, request, reply):
        now, stamp = self._now(), seconds(request.stamp)
        if ((request.operation, request.side) != ('open', 'right') or request.epoch != self.execution.epoch or
                not 0. < request.valid_for <= .4 or not self.hand_request_after < stamp <= now or
                now - stamp > request.valid_for):
            reply.code = 'DEXBOT2_RIGHT_HAND_STALE_REQUEST'
            return reply
        base = self.base
        try:
            if self.requested is not None or (base is not None and (
                    base.phase not in ('idle', 'stopped') or not base.still(base.latest(now)))):
                raise ValueError('DEXBOT2_RIGHT_HAND_REQUIRES_IDLE_CSP_HOLD')
            self.real_session.open_right_hand(self.observer.latest(time.monotonic()))
        except ValueError as exc:
            reply.code = str(exc)
        except (OSError, RuntimeError) as exc:
            self._abort(str(exc))
            reply.code = str(exc)
        else:
            self.hand_request_after = stamp
            reply.accepted, reply.code = True, 'DEXBOT2_RIGHT_HAND_SENT'
        return reply

    def _request_source(self, mode):
        session = self.real_session
        release = mode == 'release' or (mode == 'cancel' and session.hand_pending)
        requested = None if release or mode == 'cancel' else mode
        if requested and session.hand_pending:
            raise ValueError('DEXBOT2_RIGHT_HAND_IN_PROGRESS')
        if requested and (session.phase not in ('holding', 'stopping', 'active') or session.requested_release):
            raise ValueError('DEXBOT2_SOURCE_REQUIRES_CSP_HOLD')
        if requested == self.requested and not release and (
                requested or session.phase in ('idle', 'holding', 'fault', 'releasing')):
            return
        now, mono = self._now(), time.monotonic()
        if self.base is not None:
            self.base.stop(now, mono)
        self.requested = requested
        self.mpc_reference = None
        self.reference_after = self.mpc_selected_at = self.hand_request_after = now
        self.execution.end()
        self._clear_mpc()
        try:
            session.request_stop(self.observer.latest(mono), mono, release=release)
        except ValueError as exc:
            self._abort(str(exc))
            raise
        self.phase = session.phase

    def _send(self, positions, arm_mode, hand_action):
        return super()._publish(positions, arm_mode=arm_mode,
                                kp=self.gains if arm_mode == Dexbot2RealSession.CSP else None,
                                hand_action=hand_action)

    def _drop_publisher(self):
        super()._drop_publisher()
        self.real_session.interrupt_hand()

    def _publish_target(self, reference):
        self.real_session.publish_target(reference, self.observer.sample)

    def _limit_mpc_position(self, name, position):
        return self.real_session.limit_mpc_position(name, position, self.observer.sample)

    def _publish_mobile(self, reference, velocity):
        msg = self.base.command(velocity)
        self._publish_target(reference)
        self.base.pub.publish(msg)

    def _abort(self, reason):
        if self.base is not None:
            self.base.stop(self._now(), time.monotonic(), fault=True)
        super()._abort(reason)
        self.real_session.phase = self.phase = 'fault'

    def _ready(self, now, feedback):
        mobile = self.base is not None and self.requested == 'mpc'
        base = None
        if mobile:
            if self.waist_enabled and not self.device.waist_names <= feedback.reference.keys():
                self.reason = 'DEXBOT2_RT_WAIST_REFERENCE_REQUIRED'
                return False
            base = self.base.latest(now)
            if not self.base.still(base):
                return False
            if self.mpc is None:
                self.mpc = self._make_mpc(feedback, base=base)
        if self.requested == 'mpc_fixed' and not self.base.still(self.base.latest(now)):
            return False
        ready = super()._ready(now, feedback)
        if self.requested == 'teleop' or not self.reference_topic:
            return ready
        if (not ready or self.mpc_reference is None or now >= self.mpc_reference.expires or
                (self.requested == 'mpc' and self.compliance is not None and not self.compliance.ready(feedback, now))):
            return False
        if mobile:
            if self.base.pub is None:
                self.base.open(base)
            return self.base.ready()
        return True

    def _clear_mpc(self):
        super()._clear_mpc()
        if self.compliance is not None:
            self.compliance.reset()

    def _make_mpc(self, feedback, *, base=None):
        reference = (lambda: self.mpc_reference) if self.reference_topic else None
        tracer = self.base if base is not None else None
        return Dexbot2Mpc.from_measured(
            self.ocs2_bridge, self.mpc_tasks[self.requested], self.robot, feedback.positions, self.displacement,
            reference=reference, compliance=self.compliance if self.requested == 'mpc' else None,
            tracer=tracer, base=base,
            waist=self.waist_enabled and tracer is not None, nominal_base=self.nominal_base and tracer is not None)

    def _advance(self, feedback, now, monotonic_now):
        if self.nominal_base:
            self.base_observation = self.base.latest(now)
        if self.base is not None:
            self.base.step_stop(now, monotonic_now)
            if self.base.phase == 'unconfirmed' and self.phase != 'fault':
                self._abort('DEXBOT2_TRACER_STOP_UNCONFIRMED')
        previous = self.real_session.phase
        self.real_session.step(feedback, monotonic_now)
        self.phase = self.real_session.phase
        if previous != self.phase:
            if self.phase == 'holding':
                self.hand_request_after = now
            self.reason = {'idle': 'RT_RELEASE_CONFIRMED', 'fault': 'RT_RELEASE_ENDED_IN_FAULT',
                           'holding': 'RT_CSP_HOLD_OBSERVED'}.get(self.phase, self.reason)
        base_stopping = self.base is not None and self.base.phase == 'stopping'
        if self.phase == 'holding' and self.requested and not base_stopping and self._ready(now, feedback):
            # OCS2 observes measured joints. Integrate its velocity from the current
            # RT hold so that taking over preserves the position setpoint under load.
            positions = feedback.reference if self.requested in ('mpc', 'mpc_fixed') else feedback.positions
            self._begin_source(positions, now, monotonic_now)
            self.real_session.phase = self.phase
        elif self.phase == 'active':
            if self.requested == 'mpc_fixed':
                base = self.base.latest(now)
                if base is None:
                    raise ValueError('DEXBOT2_FIXED_BASE_FEEDBACK_LOST')
                if not self.base.still(base):
                    raise ValueError('DEXBOT2_FIXED_BASE_MOVED')
            self._advance_source(feedback, now, monotonic_now)

    def _device_report(self):
        report = {'base_phase': self.base.phase} if self.base is not None else {}
        if self.nominal_base:
            base = self.base_observation
            report['base_observation'] = (dict(pose=base.pose, velocity=base.velocity,
                                               stamp=base.stamp, can_stamp=base.can_stamp) if base else None)
        session = self.real_session
        if session.right_hand_release:
            ack = self.observer.sample.right_hand if self.observer.sample is not None else None
            report['right_hand'] = dict(action=session.hand_action, outcome=session.hand_outcome,
                                        rt_ack=ack)
        if self.reference_topic and self.requested in ('mpc', 'mpc_fixed'):
            report.update(mpc_selected_at=self.mpc_selected_at,
                          mpc_applied_reference=self.mpc.applied_reference if self.mpc is not None else None)
        return report

    def destroy_node(self):
        if self.base is not None:
            self.base.close()
        return super().destroy_node()


def main():
    spin(Dexbot2Real, threaded=False)


if __name__ == '__main__':
    main()

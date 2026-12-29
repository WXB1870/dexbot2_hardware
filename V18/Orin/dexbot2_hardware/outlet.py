"""Orin command outlet shared by real and simulated device sessions."""
from contextlib import contextmanager
from dataclasses import replace
import errno
import json
import math
import os
import signal
import socket
import time
from . import timing_trace
from .timing_trace import mark
import uuid

from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from std_srvs.srv import Trigger

from bindu_contracts.contracts import Feedback, Motion
from bindu_contracts.resources import package_share
from bindu_contracts.teleoperation import VRFrame
from bindu_execution.executor import Rejected, StreamingExecutor
from bindu_execution.interpolation import PreparedSegment, State
from bindu_interfaces.msg import ExecutionState, MotionCommand, RuntimeEvent, VRInput
from bindu_interfaces.srv import ControlExecution, GripperControl, Lease, SubmitMotion
from bindu_runtime.common import EVENT_QOS, seconds, spin, stamp
from bindu_runtime.execution_protocol import decode_motion, encode_motion, execution_state
from bindu_runtime.plugins import load_provider
from bindu_runtime.robot_setup import RobotSetup

from .device import Dexbot2Device, Dexbot2RealSession, Dexbot2RtObserver, receipt_state


class Dexbot2Executor(StreamingExecutor):
    sampled_stream = True
    fixed_joints = frozenset()
    frame_paths = None

    def _submit(self, motion, now):
        receipt = super()._submit(motion, now)
        if self.io.pending_base is not None and self.io.pending_base[1] is not self.active:
            self.io.pending_base = None
        return receipt

    def initial_reference(self, names, switch):
        if self.path is not None or self.held_references:
            return super().initial_reference(names, switch)
        anchor = self.io._anchor(self.io.observer.sample)
        return State.rest(anchor[name] for name in names)

    def prepare_path(self, motion, now):
        if motion.mode not in ('joint_target', 'whole_body_target'):
            return super().prepare_path(motion, now)
        if self.frame_paths is not None:
            # The guard may have tried multiple scales or either arm. Only
            # the segment for the exact admitted point can be committed.
            key = (now, motion.names, motion.positions)
            if key not in self.frame_paths:
                raise ValueError('DEXBOT2_UNCHECKED_TELEOP_PATH')
            return self.frame_paths[key]
        if self.io.requested not in ('mpc', 'mpc_fixed'):
            return self.teleop_path(motion.names, motion.positions, now,
                                    recovery=self.io.requested == 'teleop_recovery')
        previous = self.applied
        if self.active is not None and motion.positions == self.active.positions:
            return self.path
        initial = self.initial_reference(motion.names, now)
        # As in Snowbot, use committed goals at source time and reserve speed
        # for catching up. The current curve's derivative carries continuity.
        hint = (0.,) * len(motion.names)
        if previous is not None and previous.epoch == motion.epoch:
            dt = motion.stamp - previous.stamp
            if .005 <= dt <= min(.1, self.profile.max_tick_gap):
                weight = dt / (dt + .04)
                hint = []
                for name, goal, prior, speed in zip(motion.names, motion.positions, previous.positions, initial.v):
                    cap = .8 * self.profile.speed(name)
                    trend = max(-cap, min(cap, (goal - prior) / dt))
                    estimate = speed + weight * (trend - speed)
                    hint.append(0. if goal == prior else max(-cap, min(cap, estimate)))
        return PreparedSegment.tracking_target(self.profile, motion.names, initial, motion.positions, hint, now)

    def teleop_path(self, names, positions, now, *, recovery=False):
        initial = None
        if not recovery and self.io.requested == 'teleop':
            teleop = getattr(self.io, 'teleop', None)
            body = getattr(teleop, 'body', None)
            sample = self.io.observer.sample if body is not None else None
            check_body = sample is not None and sample.reference and sample.positions
            # Refit a released axis from rest on every *changed* combined
            # path. Do not feed roundoff in its derivatives into the next fit.
            # The accepted point is held until superseded. RT owns all
            # interpolation for these axes. Unselected axes retain
            # the original sampled path and the same stream timeout checks.
            pins = self.fixed_joints
            if pins or self.active is None or positions != self.active.positions:
                pins = pins.union(getattr(teleop, 'grip_holds', ()))
            if pins or check_body:
                old = self.initial_reference(names, now)
                q, v, a = list(old.q), list(old.v), list(old.a)
                reset = False
                for i, n in enumerate(names):
                    if n in pins:
                        # Drop the upstream curve, including its derivatives. RT
                        # still brakes from its own current position and velocity.
                        q[i], v[i], a[i] = positions[i], 0., 0.
                        reset = True
                        continue
                    if not check_body or n not in body.names:
                        continue
                    # Preserve the body16 reset only for motion clipped by RT.
                    csp = sample.reference[n]
                    lag = csp - sample.positions[n]
                    lo, hi = self.profile.limits[n]
                    if (abs(lag) >= body.SATURATED and lo <= csp <= hi
                            and (q[i] - csp) * lag > 0):
                        q[i], v[i], a[i] = csp, 0., 0.
                        reset = True
                if reset:
                    initial = State(tuple(q), tuple(v), tuple(a))
        if initial is None and self.active is not None and positions == self.active.positions:
            return self.path
        profile = self.profile
        if recovery:
            cap = self.io.teleop.config['collision_recovery']['max_joint_speed_rad_s']
            dynamics = {n: {**profile.joint_dynamics.get(n, {}), 'velocity': min(cap, profile.speed(n))}
                        for n in names}
            profile = replace(profile, joint_dynamics={**profile.joint_dynamics, **dynamics})
        return PreparedSegment.stream_target(profile, names, initial or self.initial_reference(names, now),
                                             positions, now)


class Dexbot2Execution:
    """Generate joint references from local sources and submit them to Bindu."""

    def __init__(self, profile, publish, *, limit_mpc_position=None, submit_motion=None):
        self.profile = profile
        self.publish = publish
        self.submit_motion = submit_motion
        self.engine = None
        self.limit_mpc_position = limit_mpc_position
        self.arm_names = tuple(profile.groups['left_arm']) + tuple(profile.groups['right_arm'])
        self.mode = None
        self._epoch = 0
        self.reference = {}
        self.started_at = self.last_observed = 0.
        self.last_progress = 0.
        self.teleop_source_gap = profile.max_tick_gap

    def begin(self, mode, positions, now, monotonic_now, *, joints=None):
        if self.mode is not None:
            raise ValueError('DEXBOT2_BEGIN_STATE')
        self.reference = {name: positions[name] for name in (self.arm_names if joints is None else joints)}
        self.started_at = self.last_observed = now
        self.last_progress = monotonic_now
        self._epoch += 1
        self.mode = mode
        return self.active_epoch

    def end(self):
        self.mode = None
        self.reference = {}

    @property
    def epoch(self):
        return self.engine.epoch if self.engine is not None else self._epoch

    @property
    def active_epoch(self):
        if self.mode is None:
            return None
        return (self.engine.lease_id, self.engine.epoch) if self.engine is not None else self.epoch

    def expired(self, monotonic_now):
        limit = self.teleop_source_gap if self.mode == 'teleop' else self.profile.max_tick_gap
        return self.mode is not None and monotonic_now - self.last_progress > limit

    def _current(self, session, source, observed, valid_until, now, monotonic_now, *, reuse_observation=False):
        same_observation = reuse_observation and self.engine is None and observed == self.last_observed
        return (session == self.active_epoch and self.mode == source and
                (same_observation or self.last_observed < observed) and observed <= now < valid_until and
                not self.expired(monotonic_now))

    def submit_teleop(self, session, target, observed, valid_until, now, monotonic_now, *, reuse_observation=False):
        if not self._current(session, 'teleop', observed, valid_until, now, monotonic_now,
                             reuse_observation=reuse_observation):
            return False
        if not target or not target.keys() <= self.reference.keys():
            raise ValueError('DEXBOT2_TELEOP_JOINTS')
        reference = {**self.reference, **target}
        return self._submit(reference, observed, valid_until, now, monotonic_now)

    def preview_teleop(self, now, *, recovery=False):
        if self.engine is None:
            return None
        names = tuple(self.reference) or self.arm_names
        return lambda target: (self.engine.teleop_path(names,
                               tuple(target[n] for n in names), now, recovery=recovery), now)

    @contextmanager
    def checked_frame(self, now, joints, *, release=False):
        """One serialized preview/commit for ordinary points and releases."""
        engine = self.engine
        if engine is None:
            if joints and not release:
                raise ValueError('DEXBOT2_INVALID_POSITION_FRAME')
            yield None
            return
        fixed = frozenset(joints)
        if (engine.frame_paths is not None or engine.io.requested != 'teleop'
                or not fixed.issubset(self.reference) or (release and not fixed)):
            raise ValueError('DEXBOT2_INVALID_RELEASE' if release else 'DEXBOT2_INVALID_POSITION_FRAME')
        names = tuple(self.reference)
        paths = {}
        def preview(target):
            positions = tuple(target[n] for n in names)
            segment = engine.teleop_path(names, positions, now)
            paths[now, names, positions] = segment
            return segment, now

        def pinned(target):
            # The RT controller owns interpolation; do not replay a buffered curve.
            engine.fixed_joints = frozenset(names)
            try:
                return preview(target)
            finally:
                engine.fixed_joints = fixed
        preview.pinned = pinned
        engine.fixed_joints, engine.frame_paths = fixed, paths
        try:
            yield preview
        finally:
            engine.fixed_joints, engine.frame_paths = frozenset(), None

    def submit_mpc(self, session, velocities, observed, valid_until, now, monotonic_now, *,
                   base_velocity=None, hold=False):
        if not self._current(session, 'mpc', observed, valid_until, now, monotonic_now):
            return False
        if hold:
            return self._submit(self.reference, observed, valid_until, now, monotonic_now, (0., 0.))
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
            if base_velocity is not None and not low <= position <= high:
                raise ValueError('DEXBOT2_MPC_JOINT_LIMIT:' + name)
            if self.limit_mpc_position is not None:
                position = self.limit_mpc_position(name, position)
            reference[name] = min(high, max(low, position))
        return self._submit(reference, observed, valid_until, now, monotonic_now, base_velocity)

    def _submit(self, reference, observed, valid_until, now, monotonic_now, base_velocity=None):
        if self.engine is None:
            for name, position in reference.items():
                low, high = self.profile.limits[name]
                if not low <= position <= high:
                    raise ValueError('DEXBOT2_TARGET_LIMIT:' + name)
            self.publish(reference)
        else:
            engine = self.engine
            groups = engine.stream_state.groups
            names = tuple(n for g in groups if g != 'base' for n in self.profile.groups[g])
            motion = Motion(f'{engine.epoch}:{observed}', engine.lease_id, engine.epoch, engine.profile.digest,
                            engine.owner, '', 'joint_target' if base_velocity is None else 'whole_body_target',
                            '', observed, valid_until - observed, names, tuple(reference[n] for n in names),
                            velocity=(0., 0.) if base_velocity is None else base_velocity,
                            schema_version=2, resource_groups=groups, runtime_mode='real')
            self.submit_motion(motion, now)
        self.reference = reference
        self.last_observed = observed
        self.last_progress = monotonic_now
        return True


def operator_reason(reason):
    code, _, detail = reason.partition(':')
    message = {
        'VR_CONNECTION_CHANGED': '手柄连接已更换',
        'VR_PAIR_INVALID': '未收到完整的双手输入',
        'VR_HEADSET_HEADING_UNDEFINED': '无法确定头显朝向',
        'DEXBOT2_RT_ACCEPTANCE_LOST': 'S600 指令回执中断',
        'VR_PAIR_MISMATCH': '左右手来源或帧序号不一致',
        'VR_PAIR_SKEW': '左右手数据的采集时间相差过大',
        'VR_TRACKING_INVALID': '手柄追踪失效',
        'VR_INVALID_POSE': '手柄位置或姿态数据无效',
        'VR_INVALID_ROTATION': '姿态矩阵无效',
        'VR_INVALID_BUTTON': '手柄按键数值异常',
        'VR_HEADSET_UNAVAILABLE': '头显朝向数据不可用或已过期',
        'VR_STOP': '收到停止指令',
        'DEXBOT2_HOME_BLOCKED': '回位路径受阻，已取消回位，请松开回位键',
        'DEXBOT2_TELEOP_QP_UNAVAILABLE': '运动求解持续失败，已停止',
        'DEXBOT2_TELEOP_CONTROL_CHANGED': '暂停期间控制权发生变化',
        'DEXBOT2_TELEOP_QP_NONFINITE': '运动求解结果无效',
        'VR_INPUT_UNORDERED': '手柄采样时间倒退',
        'VR_STICK_INVALID': '摇杆数据缺失或无效',
        'VR_PAIR_CONFLICT': '同一手柄帧序号出现不同数据',
        'DEXBOT2_SOURCE_INTERRUPTED': '操作输入或控制任务持续没有更新',
        'DEXBOT2_RT_OBSERVATION_LOST': 'S600 实际反馈停止更新',
        'DEXBOT2_RT_OBSERVATION_STALE': '收到迟到或时间异常的 S600 反馈',
        'VR_STALE_OR_INVALID_FRAME': '手柄数据无效或积压过久',
        'DEXBOT2_TELEOP_INPUT_OR_FEEDBACK_STALE': '手柄输入或关节反馈缺失或过期',
        'DEXBOT2_RT_DRIVE_TRACKING_ERROR': '手臂实测角度与实时参考偏差超限',
        'DEXBOT2_BODY_RT_TO_MEASURED': '身体实测角度与实时参考偏差超限',
        'DEXBOT2_SELF_COLLISION': '碰撞模型重叠，当前姿态未通过脱离条件',
        'DEXBOT2_COLLISION_CHECK_TIMEOUT': '碰撞检查未及时完成',
        'DEXBOT2_TELEOP_COLLISION_BLOCKED': '候选运动路径未通过碰撞检查',
        'DEXBOT2_BRIDGE_WRITE_DISABLED': 'S600 桥接写入已关闭，请查看桥接首条警告',
        'DEXBOT2_RT_REPORTED': 'S600 实时控制器报告故障，原始错误码',
        'DEXBOT2_RT_SESSION_CHANGED': 'S600 反馈会话或写入方已改变',
        'DEXBOT2_RT_CSP_LOST': '实时控制状态与接管条件不一致',
    }.get(code, '控制状态发生异常')
    location = {'left':'左手','right':'右手'}.get(detail,detail)
    if detail in ('left','right'):
        label=location[0]+message if message.startswith('手柄') else location+message
    else:
        label=(message+' '+location).strip()
    return f'{label} [{reason}]'


class Dexbot2Node(Node):
    def __init__(self, runtime_mode, *, limit_mpc_position=None, submit_motion=None):
        self.runtime_mode = runtime_mode
        super().__init__('dexbot2_' + ('real' if runtime_mode == 'real' else 'sim'))
        clock = self.get_parameter('use_sim_time')
        if clock.value:
            raise ValueError('DEXBOT2_REQUIRES_WALL_CLOCK')
        self.set_descriptor('use_sim_time', ParameterDescriptor(type=clock.type_.value, read_only=True))
        from soem_shm_control.msg import RobotCommand

        self.command_type = RobotCommand
        share = package_share('dexbot2_hardware')
        default_robot = share / 'config/robot_wheel_gen2.json'
        robot_config = self.declare_parameter('robot_config', str(default_robot),
                                              descriptor=ParameterDescriptor(read_only=True)).value
        defaults = [] if os.getenv('BINDU_EXECUTION_ONLY') == '1' else ['teleop', 'mpc']
        sources = self.declare_parameter('local_sources', defaults, descriptor=ParameterDescriptor(
            read_only=True, dynamic_typing=True)).value
        if not isinstance(sources, (list, tuple)) or set(sources) - {'teleop', 'mpc'}:
            raise ValueError('DEXBOT2_LOCAL_SOURCES')
        self.local_sources = tuple(sources)
        self.robot = RobotSetup.load(robot_config, load_teleop='teleop' in self.local_sources)
        self.execution = Dexbot2Execution(self.robot.profile, self._publish_target,
                                          limit_mpc_position=limit_mpc_position, submit_motion=submit_motion)
        if 'teleop' in self.local_sources and self.robot.tool_config is not None:
            tool = json.loads(self.robot.tool_config.read_text())
            limit = tool.get('teleop_source_gap_s', self.robot.profile.max_tick_gap)
            if not math.isfinite(limit) or not 0 < limit <= .5:
                raise ValueError('DEXBOT2_TELEOP_SOURCE_GAP')
            self.execution.teleop_source_gap = limit
        self.device = Dexbot2Device(self.robot.position_mapping, self.execution.arm_names,
                                    tuple(self.robot.profile.groups.get('waist', ())) + tuple(self.robot.profile.groups.get('head', ())))
        namespace = '/robot' if runtime_mode == 'real' else '/dexbot2_sim'
        self.command_topic = namespace + '/joint_position_command'
        self.status_topic = namespace + '/shm_status'

        if runtime_mode != 'real':
            self.create_subscription(String, self.status_topic, self._observe_status, 1)
        if 'teleop' in self.local_sources:
            if not self.robot.single_arm_configs:
                raise ValueError('DEXBOT2_TELEOP_CONFIG_REQUIRED')
            self.create_subscription(VRInput, 'teleop/vr/input', self._on_frame, 5)
        state_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(String, '~/state', state_qos)
        for mode in (*self.local_sources, 'cancel'):
            self.create_service(Trigger, '~/' + mode, lambda request, reply, m=mode: self._select(m, reply))

        self.command_pub = self.teleop = self.mpc = None
        self.mpc_configuration_errors = {}
        self.requested = None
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
                        buttons=msg.buttons, stick=tuple(msg.stick), mapping=msg.mapping,
                        head_pose=tuple(msg.head_pose), head_stamp=seconds(msg.head_stamp),
                        head_age_s=msg.head_age_s, head_source_id=msg.head_source_id, head_seq=msg.head_seq)
        mark("input", frame.stamp, side=msg.side, seq=msg.seq)
        active = self._event_active()
        if active and getattr(self.teleop, 'events', None) is not None:
            old = self.frames.get(msg.side)
            if frame.stop or (frame.side == 'right' and frame.buttons & 2):
                self.frames[msg.side] = frame
                self._event_tick()
                return
            if old is not None and old.source_id == frame.source_id and frame.seq < old.seq:
                return
        self.frames[msg.side] = frame
        if active:
            other = self.frames.get('right' if msg.side == 'left' else 'left')
            if other is not None and other.seq == frame.seq:
                # Consume a complete pair before another input can overwrite
                # a clutch or button transition. No nested executor spin.
                self._event_tick()

    def _event_tick(self):
        # Only the regular timer sends an unchanged heartbeat.
        self._defer_unchanged = True
        try:
            self._tick()
        finally:
            self._defer_unchanged = False

    def _event_active(self):
        return (self.runtime_mode == 'real' and self.phase == 'active'
                and self.requested == 'teleop' and self.execution.mode == 'teleop'
                and getattr(self.teleop, 'wakeup', None) is not None)

    def _on_plan(self):
        if self._event_active():
            pending = self.teleop.future
            if pending is not None and pending.done():
                self._event_tick()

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
                if self.robot.tool_config is None:
                    from .sources import Dexbot2Teleop
                    self.teleop = Dexbot2Teleop(self.robot.single_arm_configs)
                else:
                    from .teleop import Dexbot2BimanualTeleop
                    self.teleop = Dexbot2BimanualTeleop(self.robot, simulation=self.runtime_mode == 'simulation')
            self.teleop.frames = self.frames
            if self.robot.tool_config is not None:
                return self.teleop.ready(now, feedback)
            return self.teleop.ready(now)
        if self.mpc is None:
            self.mpc = self._make_mpc(feedback)
        return self.mpc.ready()

    def _begin_source(self, positions, now, monotonic_now):
        mode = 'mpc' if self.requested == 'mpc_fixed' else self.requested
        joints = self.mpc.command_joints if mode == 'mpc' else self.execution.arm_names
        if mode == 'teleop' and getattr(self.teleop, 'body', None) is not None:
            joints = self.teleop.guard.names
        self.execution.begin(mode, positions, now, monotonic_now, joints=joints)
        if mode == 'teleop':
            if self.robot.tool_config is None:
                self.teleop.reset()
            else:
                self.teleop.reset(now)
                if getattr(self.teleop, 'events', None) is not None:
                    self.teleop.events.observer = self.observer
        self.phase, self.reason = 'active', ''

    def _advance_source(self, feedback, now, monotonic_now):
        source = self.teleop if self.execution.mode == 'teleop' else self.mpc
        try:
            was_blocked = (source is self.teleop and hasattr(source, 'guard') and
                           source.status.get('geometry_scale') == 0.)
            probing = getattr(source, 'qp_until', None) is not None
            pending = getattr(source, 'resume_sample', None) is not None
            previous_pause = getattr(source, 'input_pause', None)
            source.tick(self.execution, feedback, now, monotonic_now)
            pause = getattr(source, 'input_pause', None)
            waiting = getattr(source, 'resume_sample', None) is not None
            testing = getattr(source, 'qp_until', None) is not None
            if pause and pause.startswith('DEXBOT2_HOME_BLOCKED') and not previous_pause:
                self.get_logger().warn('【暂停】' + operator_reason(pause) + '。松开握把，摇杆回中。')
            elif pause and not waiting and (pending or pause != previous_pause):
                self.get_logger().warn('【暂停】' + operator_reason(pause) + '。松开握把和扳机，摇杆回中。')
            elif testing and not probing:
                self.get_logger().warn('【暂停】' + operator_reason(pause) + '。正在重新求解。')
            elif probing and not testing and not pause and source.session.active_mask:
                self.get_logger().info('【恢复】求解正常，已重新对齐手柄。')
            elif waiting and not pending and not testing:
                self.get_logger().info('【暂停】' + operator_reason(pause) + '。等待有效输入。')
            elif previous_pause and not pause and not testing:
                # Dispatch the first recovered sample on this tick even
                # while the arm worker is recapturing its reference.
                self._defer_unchanged = False
                self.get_logger().info('【恢复】已恢复跟随。' if source.session.active_mask else '【恢复】可以重新握持，继续控制。')
            if source is self.teleop and hasattr(source, 'guard'):
                pairs = {pair for _, pair in (source.guard.live_pairs or ())}
                if pairs != getattr(self, '_reported_contacts', set()) and not pause:
                    self._reported_contacts = pairs
                    if pairs:
                        labels = {'left_hand':'左手','right_hand':'右手','xiaotui_Link':'小腿'}
                        detail = '、'.join('/'.join(labels.get(n,n) for n in pair) for pair in sorted(pairs))
                        self.get_logger().warn('模型重叠，限制相关运动方向。' + detail)
                    else:
                        self.get_logger().info('模型重叠已解除。')
                blocked = source.guard.live_pairs is None and source.status.get('geometry_scale') == 0. and source.status.get('reason')
                if blocked and not was_blocked:
                    self.get_logger().warn('预测路径受阻，请沿表面移动或远离接触面。' + str(blocked))
        except (ValueError, TimeoutError) as exc:
            if self.execution.mode != 'teleop' or not hasattr(source, 'guard'):
                raise
            from .teleop import CollisionCheckTimeout, SelfCollision, TeleopPathBlocked
            if not isinstance(exc, (CollisionCheckTimeout, SelfCollision, TeleopPathBlocked)):
                raise
            source.collision_latched |= isinstance(exc, SelfCollision)
            source.status = dict(reason=str(exc), motion_limited=True)
            self._teleop_stop(str(exc), now)
            return
        if self.execution.last_progress != monotonic_now and self.execution.expired(monotonic_now):
            raise ValueError('DEXBOT2_SOURCE_INTERRUPTED')

    def _publish_target(self, reference):
        self._publish(self.device.encode(reference))

    def _teleop_stop(self, reason, now):
        self._abort(reason)

    def _publish(self, positions, *, arm_mode=0, kp=None, hand_action=(0, 0), valid_until=None):
        if self.command_pub.get_subscription_count() == 0:
            raise RuntimeError('DEXBOT2_COMMAND_GRAPH_CHANGED')
        now_ns = self.get_clock().now().nanoseconds
        if now_ns <= self.last_stamp_ns:
            raise RuntimeError('DEXBOT2_COMMAND_CLOCK')
        msg = self.command_type()
        if valid_until is not None:
            msg.valid_until_ns = math.floor(valid_until * 1e9)
            if now_ns >= msg.valid_until_ns:
                raise RuntimeError('DEXBOT2_COMMAND_EXPIRED')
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
            pub, self.command_pub = self.command_pub, None
            self.destroy_publisher(pub)
        self.device.invalidate()

    def _clear_mpc(self):
        if self.mpc is not None:
            self.mpc.close()
            self.mpc = None

    def _abort(self, reason):
        self.get_logger().warn(operator_reason(reason))
        self.execution.end()
        self.requested = None
        self._drop_publisher()
        self._clear_mpc()
        self.phase, self.reason = 'idle', reason

    def _snapshot(self, now, monotonic_now):
        return self.device.snapshot(now)

    def _tick(self):
        status = None
        try:
            now = self._now()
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
        if getattr(self.teleop, 'guard', None) is not None:
            report.update(teleop=self.teleop.status, collision_latched=self.teleop.collision_latched)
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
    def __init__(self, compliance_factory=None, *, tracer_factory=None):
        super().__init__('real', limit_mpc_position=self._limit_mpc_position, submit_motion=self._submit_motion)
        self.command_claim = None
        self.pending_base = self.pending_joint_receipt = self.last_receipt_motion = None
        self.teleop_recovery = None
        self.release_after_stop = False
        self.base_ack_stamp_ns = 0
        readonly = ParameterDescriptor(read_only=True)
        self.ready_timeout = self.declare_parameter('source_ready_timeout_s', 10., descriptor=readonly).value
        self.rt_ack_timeout = self.declare_parameter('rt_ack_timeout_s', .1, descriptor=readonly).value
        if not (0. < self.ready_timeout <= 60. and 0. < self.rt_ack_timeout <= .2):
            raise ValueError('DEXBOT2_INVALID_CONTROL_TIMEOUT')
        self.ready_deadline = 0.
        self.enabled = self.declare_parameter('command_enabled', False, descriptor=readonly).value
        if self.enabled and 'valid_until_ns' not in self.command_type.get_fields_and_field_types():
            raise ValueError('DEXBOT2_REQUIRES_PAIRED_COMMAND_DEADLINE_MESSAGE')
        gains = self.declare_parameter('arm_kp_raw', [0], descriptor=readonly).value
        if self.enabled and (len(gains) != 14 or any(not 1 <= gain <= 300 for gain in gains)):
            raise ValueError('DEXBOT2_REAL_CONFIGURE_14_DRIVE_CSP_GAINS')
        self.gains = [float(gain) for gain in gains]
        mobile = self.declare_parameter('tracer_enabled', False, descriptor=readonly).value
        self.nominal_base = False
        self.waist_enabled = self.declare_parameter('tracer_waist_enabled', False, descriptor=readonly).value
        if self.waist_enabled and not mobile:
            raise ValueError('DEXBOT2_WAIST_MPC_REQUIRES_TRACER')
        self.reference_topic = ''
        self.mpc_model = None
        self.mpc_reference = None
        self.reference_after = self.mpc_selected_at = self.hand_request_after = 0.
        mpc_enabled = 'mpc' in self.local_sources
        from soem_shm_control.msg import RobotFeedback

        self.observer = Dexbot2RtObserver(
            self.device, clock_budget=self.robot.profile.control_period if self.local_sources == ('teleop',) else 0.)
        self.feedback_topic = '/robot/feedback'
        feedback_type = RobotFeedback
        if self.enabled and self.local_sources == ('teleop',):
            from soem_shm_control.msg import ControlFeedback
            self.feedback_topic += '/confirmed'
            feedback_type = ControlFeedback
        self.create_subscription(feedback_type, self.feedback_topic, self._observe_feedback,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        hand_release = self.declare_parameter('right_hand_release_rad', [], descriptor=ParameterDescriptor(
            read_only=True, dynamic_typing=True)).value
        self.real_session = Dexbot2RealSession(
            self.robot.profile, self.device, self.gains, self._send, self._drop_publisher,
            right_hand_release=hand_release)
        if compliance_factory is not None and not mpc_enabled:
            raise ValueError('DEXBOT2_COMPLIANCE_REQUIRES_MPC')
        if mpc_enabled:
            self._configure_mpc(mobile, compliance_factory is not None or mobile, readonly)
        self.base = None
        if mobile:
            provider = self.declare_parameter('tracer_provider', 'dexbot2_hardware.tracer:Dexbot2Tracer',
                                              descriptor=readonly).value
            self.base = tracer_factory(self) if tracer_factory else load_provider(provider, self)
        self.compliance = compliance_factory(self) if compliance_factory is not None else None
        if getattr(self.compliance, 'motion_reference', None) is not None and not (
                self.nominal_base and self.waist_enabled):
            raise ValueError('DEXBOT2_MPC_GATED_MOTION_REQUIRES_NOMINAL_BASE_AND_WAIST')
        self.base_observation = None
        self.last_feedback = Feedback(0., {}, 0., 0., (0., 0.), simulated=False)
        self.group_feedback, self.stop_failures = True, ()
        profile = self.robot.profile
        if mobile and self.enabled:
            profile = replace(profile, capabilities=(*profile.capabilities, 'base_velocity'),
                              base_limits={'linear_velocity': self.base.wheel_cap,
                                           'angular_velocity': 2 * self.base.wheel_cap / self.base.track})
        self.engine = self.execution.engine = Dexbot2Executor(profile, self, runtime_mode='real')
        self.instance_id = uuid.uuid4().hex
        self.run_id = self.declare_parameter('run_id', 'manual', descriptor=readonly).value
        self.last_event = None
        self.execution_state_pub = self.create_publisher(ExecutionState, 'execution/state', 10)
        self.event_pub = self.create_publisher(RuntimeEvent, 'events', EVENT_QOS)
        self.create_service(ControlExecution, 'execution/control', self._control)
        self.create_service(Lease, 'execution/lease', self._lease)
        self.create_service(SubmitMotion, 'execution/submit', self._submit_service)
        self.create_subscription(MotionCommand, 'execution/targets', self._stream, 8)
        self.accepted_pub = self.create_publisher(MotionCommand, 'execution/accepted', EVENT_QOS)
        self.create_service(Trigger, '~/prepare', self._prepare)
        self.create_service(Trigger, '~/release', lambda request, reply: self._select('release', reply))
        if 'teleop' in self.local_sources and self.robot.tool_config is not None:
            self.create_service(Trigger, '~/recover_teleop', self._recover_teleop)
        if hand_release:
            self.create_service(GripperControl, '~/open_right_hand', self._open_right_hand)

        # Build collision geometry before spinning or serving prepare. A cold
        # construction during CSP holding can starve the feedback callback.
        if self.enabled and 'teleop' in self.local_sources and self.robot.tool_config is not None:
            from .teleop import Dexbot2BimanualTeleop
            self.teleop = Dexbot2BimanualTeleop(self.robot)
            if self.teleop.body is not None:
                self._plan_guard = self.create_guard_condition(self._on_plan)
                self.teleop.wakeup = self._plan_guard.trigger
        self.teleop_base = None
        self.control_epoch = None
        self.last_receipt_state = None
        self.last_control_exit = None
        self._last_exit_key = None
        if self.enabled and self.local_sources == ('teleop',) and self.teleop and self.teleop.events:
            if mobile or hand_release:
                raise ValueError('V18_TELEOP_OWNER_CONFLICT')
            from .grippers import Grippers, right_poses, mode_from_file
            from .whole_body import BasePort
            try:
                right = right_poses(os.getenv('V18_RIGHT_HAND'))
            except (ValueError, AttributeError, TypeError, KeyError, OSError) as exc:
                self.get_logger().error('右手标定不可用 '+str(exc))
                right = None
            if right is None:
                self.get_logger().warning("右手未载入已确认标定，仅左扳机可用")
            mode=mode_from_file(os.getenv('V18_HAND_MODE_FILE'))
            self.real_session.grippers = Grippers(self.device.mapping.channels, profile.max_tick_gap, right, mode)
            self.get_logger().info(f"V18 请求手部控制模式 0x{mode:02X}，等待 S600 确认")
            # ABI5 RobotFeedback only has the right-hand receipt. The existing
            # bridge status is the paired receipt for finite hand actions.
            self.create_subscription(String, '/robot/shm_status', self._hand_status, 1)
            try:
                if os.getenv('V18_OPERATOR'):
                    self.teleop_base = BasePort(self)
                else:
                    self.get_logger().warning('未从 V18 整机入口启动，底盘保持禁用')
            except Exception as exc:
                self.get_logger().error('底盘不可用 '+str(exc))
        self.preflight_enabled = self.enabled and self.local_sources == ('teleop',) and self.teleop is not None
        self.preflight_status = 'waiting for feedback'

    def _hand_status(self, msg):
        hands = self.real_session.grippers
        if hands is None:
            return
        if "hand_hold=1" not in msg.data.split() or "hand_stream=5" not in msg.data.split():
            self.get_logger().warning("未检测到配套手部驱动及标定，扳机输出已禁用",throttle_duration_sec=10.)
        elif not any(f"hand_modes={v}" in msg.data.split() for v in range(1,8) if v & hands.mode_bit):
            self.get_logger().warning(f"S600 未提供模式 0x{hands.mode:02X} 的标定，扳机禁用", throttle_duration_sec=10.)
        was=tuple(hands.confirmed)
        previous_valid=tuple(hands.side_valid)
        previous = tuple(hands.outcome)
        hands.status(msg.data, time.monotonic())
        for i,ok in enumerate(hands.confirmed):
            if hands.outcome[i]=='interrupted' and previous[i]!='interrupted':
                self.get_logger().warning(f'【手部】{"左右"[i]}手输出已停，等待该侧恢复待机。')
            elif (previous_valid[i] and hands.ready and not hands.side_valid[i]
                    and hands.poses[i] and hands.busy[i]):
                self.get_logger().warning(f'【手部】{"左右"[i]}手回执异常，暂停该侧更新。',throttle_duration_sec=2.)
            if ok and not was[i]:
                self.get_logger().info(f"{'左右'[i]}手五指反馈确认模式 0x{hands.mode:02X}")
        for i,state in enumerate(hands.outcome):
            if state!=previous[i] and state in ('reached','stopped_short','timeout'):
                if state=='reached':
                    if hands.mode!=0x33 or hands.issued[i]!=0:
                        self.get_logger().info(('左' if i==0 else '右')+'夹爪 '+state)
                elif state=='timeout' and hands.issued[i]==0:
                    sample=self.observer.sample
                    detail=hands.opening_error(i,sample.measured if sample else None)
                    self.get_logger().warning(f'【手部】{"左右"[i]}手张开未在时限内到位{detail}。请检查手指。')
                else:
                    self.get_logger().warning(f'【手部】{"左右"[i]}手动作中断，请检查手指。')

    def _control_record(self, reason, now_ns):
        sample = self.observer.sample
        events = self.teleop.events
        mono = time.monotonic()
        record = dict(reason=reason, epoch=self.control_epoch, wall_at_ns=now_ns,
                      identity=sample.identity if sample else None,
                      rt_ns=sample.rt_ns if sample else None,
                      accepted=sample.status.accepted if sample else None,
                      upstream=sample.status.upstream_sample if sample else None,
                      accepted_ns=sample.accepted_stamp_ns if sample else None,
                      ack_age_ms=(now_ns-sample.accepted_stamp_ns)/1e6 if sample and sample.accepted_stamp_ns else None,
                      feedback_age_ms=(now_ns-sample.source_stamp_ns)/1e6 if sample else None,
                      input_left_ms=round((events.input_until-mono)*1000, 2) if math.isfinite(events.input_until) else None,
                      feedback_left_ms=round((events.feedback_until-mono)*1000, 2) if math.isfinite(events.feedback_until) else None,
                      last_guard_ms=getattr(self.teleop, 'last_guard_ms', None),
                      base_phase=self.teleop_base.state.get('phase') if self.teleop_base else None)
        mark('control_transition', **record)
        return record

    def _end_controls(self, reason='session_end'):
        if self.control_epoch is not None:
            sample = self.observer.sample
            key = self.control_epoch, sample.identity if sample else None, reason
            if key != getattr(self, '_last_exit_key', None):
                self.last_control_exit = self._control_record(reason, self.get_clock().now().nanoseconds)
                self._last_exit_key = key
            self.last_receipt_state = None
        if self.real_session.grippers:
            self.real_session.grippers.cancel()
        if self.teleop_base:
            self.teleop_base.stop()
        self.control_epoch = None

    def _commit_controls(self, mono):
        hands = self.real_session.grippers
        base = self.teleop_base
        if hands is None and base is None:
            return
        if not (self._event_active() and self.engine.lease_id and not self.engine.stopping
                and not self.release_after_stop):
            self._end_controls()
            return
        if self.control_epoch != self.engine.epoch:
            self._end_controls('epoch_changed')
            self.control_epoch = self.engine.epoch
        state, cmd = self.teleop.take_controls()
        events = self.teleop.events
        until = min(events.input_until, events.feedback_until)
        if state=='stop' or mono>=until:
            self._end_controls('operator_stop' if state=='stop' else
                               'input_expired' if mono>=events.input_until else 'feedback_expired')
            return
        now_ns = self.get_clock().now().nanoseconds
        sample = self.observer.latest(mono)
        receipt = receipt_state(sample, self.real_session.identity, now_ns, self.rt_ack_timeout)
        # Only age loss in an otherwise active, healthy stream is recoverable.
        # Session faults and source/feedback expiry still end this authority.
        if (receipt == 'expired' and state in ('active','arm_pause') and base
                and sample.positions is not None and sample.status.arm_mode == self.real_session.CSP
                and sample.csp_mask == self.real_session.ALL_CSP
                and sample.drive_csp_kp == self.real_session.drive_gains):
            if self.last_receipt_state != receipt:
                self.last_control_exit = self._control_record('ack_expired', now_ns)
                self.last_receipt_state = receipt
                base.receipt_timeout(sample, self.control_epoch)
                if hands:
                    hands.cancel()
            base.check_recovery(self.control_epoch, sample, False, False, None)
            return
        if receipt not in ('ok','late'):
            self._end_controls('ack_' + receipt)
            return
        if receipt != self.last_receipt_state:
            self._control_record('ack_' + receipt, now_ns)
            self.last_receipt_state = receipt
            self._last_exit_key = None
        accepted = receipt == 'ok'
        if base and base.recovery is not None:
            neutral = bool(cmd and cmd[1] is not None and not any(cmd[1])
                           and state == 'active' and all(not f.buttons and self.teleop.body.centered(f)
                                                        for f in events.pair))
            base.check_recovery(self.control_epoch, sample, accepted and state == 'active',
                                neutral, cmd[0] if cmd else None)
        # An accepted arm hold or slide is still an active operator session.
        if state=='park':
            if hands is not None:
                hands.cancel()
            if base:
                # A late RT acknowledgement can brake but cannot renew even
                # a zero-speed wait. A valid RT-only update carries no cmd.
                parked, bound = (cmd, until) if accepted else (None, 0.)
                base.park(parked, bound)
            return
        # Only the shared stop, input loss and ownership checks above end
        # the session. A local arm solve can pause while the stick stays live.
        if base:
            if state not in ('active','arm_pause') or (not accepted and base.owner != self.control_epoch):
                base.pause_input()
            elif cmd is None:
                if events.pair:
                    base.watch_input(until)
            else:
                stamp, velocity, _ = cmd
                right = events.pair[1]
                if right.buttons:
                    base.park(cmd, until)
                else:
                    body_only = velocity is not None and not any(velocity) and not self.teleop.body.centered(right)
                    base.submit(stamp, velocity, self.control_epoch, until, body_only=body_only)
        if hands is None:
            return
        defer = getattr(self, '_defer_unchanged', False)
        if not accepted or state not in ('active','arm_pause'):
            if state == 'regrip':
                hands.pause()
            else:
                hands.skip_sample()
            defer = False
        if cmd is None:
            return
        _, _, hand_cmd = cmd
        left, right = events.pair
        # Keep the existing right-stick/body selector semantics. Driving with
        # the left stick never suppresses a new grasp or a release.
        freeze = not accepted
        if (hand_cmd is None and any(hands.issued)
                and all(type(f.trigger) in (float,int) and 0 <= f.trigger <= 1 for f in (left,right))):
            if not right.buttons and len(right.stick)==2 and all(abs(x)<=1 for x in right.stick):
                hand_cmd = (left.trigger, right.trigger)
                freeze = True
        sample = self.observer.sample
        if sample is not None and sample.measured is not None:
            hands.observe(hand_cmd, mono, until, sample.measured, freeze)
            # No input means no extra dispatch. Ordinary samples continue
            # to share the next plan/timer tick, as before.
            self._defer_unchanged = defer
        else:
            hands.pause()

    def _configure_mpc(self, mobile, needs_reference, readonly):
        from trajectory_msgs.msg import MultiDOFJointTrajectory
        self.displacement = self.declare_parameter(
            'right_wrist_displacement_m', [0., 0., 0.], descriptor=readonly).value
        if len(self.displacement) != 3 or not all(map(math.isfinite, self.displacement)):
            raise ValueError('DEXBOT2_MPC_WRIST_DISPLACEMENT')
        self.ocs2_bridge = self.declare_parameter('ocs2_bridge', '', descriptor=readonly).value
        self.nominal_base = self.declare_parameter('mpc_nominal_base', False, descriptor=readonly).value
        if self.nominal_base and not mobile:
            raise ValueError('DEXBOT2_NOMINAL_BASE_REQUIRES_TRACER')
        task_file = 'mpc_tracer_waist.info' if self.waist_enabled else (
            'mpc_tracer.info' if mobile else 'mpc_fixed_base_sim.info')
        task = str(self.robot.path.parent / task_file)
        self.mpc_tasks = {'mpc': self.declare_parameter('mpc_task', task, descriptor=readonly).value}
        self.reference_topic = self.declare_parameter('mpc_reference_topic', '', descriptor=readonly).value
        if self.enabled and needs_reference and not self.reference_topic:
            raise ValueError('DEXBOT2_REQUIRES_ONLINE_MPC_REFERENCE')
        if self.reference_topic:
            self.create_subscription(MultiDOFJointTrajectory, self.reference_topic,
                                     lambda msg: self._on_mpc_reference(msg, 'mpc'), 1)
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
        if set(self.mpc_tasks) - self.mpc_configuration_errors.keys():
            from .sources import Dexbot2Mpc
            self.mpc_model = Dexbot2Mpc.warm_model(self.robot.urdf)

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
            from .sources import Dexbot2MpcReference
            self.mpc_reference = Dexbot2MpcReference.from_trajectory(stamp, msg, frame, planar_frame=planar)
        except ValueError as exc:
            self.mpc_reference = None
            if self.phase == 'active':
                self._abort(str(exc))
            else:
                self.reason = str(exc)

    def _observe_feedback(self, msg):
        exact = getattr(msg, 'accepted_stamp_ns', None)
        arm_profile = None
        if exact is not None:
            arm_profile = (msg.arm_speed_rad_s, msg.arm_accel_rad_s2)
            msg = msg.feedback
        try:
            timing = (self.get_clock().now().nanoseconds, time.monotonic())
            received = (self.observer.observe(msg, *timing) if exact is None else
                        self.observer.observe(msg, *timing, accepted_ns=exact, arm_profile=arm_profile))
            if received is False:
                return
        except (KeyError, ValueError) as exc:
            self.observer.sample = None
            if self.command_pub is not None:
                self._abort(str(exc))
            elif str(exc) == 'DEXBOT2_RT_PROFILE_INVALID':
                self.get_logger().error('未获得双臂速度和加速度，请核对 S600 RT 与桥的版本',
                                        throttle_duration_sec=10.)
            return
        sample = self.observer.sample
        if self.real_session.phase in ('holding', 'active', 'stopping') and (
                sample is None or not sample.status.write_enable or sample.identity != self.real_session.identity
                or sample.status.state != self.real_session.ACTIVE or sample.positions is None):
            if msg.error:
                reason = f'DEXBOT2_RT_REPORTED:{msg.error}'
            elif sample is None:
                reason = 'DEXBOT2_RT_OBSERVATION_LOST'
            elif sample.identity != self.real_session.identity:
                reason = 'DEXBOT2_RT_SESSION_CHANGED'
            elif not sample.status.write_enable:
                reason = 'DEXBOT2_BRIDGE_WRITE_DISABLED'
            else:
                reason = 'DEXBOT2_RT_CSP_LOST'
            self._abort(reason)
            return
        joint = self.pending_joint_receipt
        if joint is not None and sample is not None and sample.acknowledges(joint[0]):
            self.pending_joint_receipt = None
            motion = joint[1]
            now = self._now()
            if (motion is self.engine.active and self.engine.lease_id == motion.lease_id
                    and now < min(self.engine.expires, motion.stamp + motion.valid_for)):
                self._rt_receipt(motion, now)
        # A new operator pair may have arrived before the next RT sample.
        # Wake only that deferred request, not every feedback heartbeat.
        if sample is not None and self._event_active() and self.teleop.future is None:
            progress = getattr(self.teleop, 'events', None)
            if (progress is not None and progress.planned_rt != sample.rt_ns
                    and self.teleop.session.stamp > self.execution.last_observed
                    and self.pending_base is None):
                self._event_tick()
                return
        pending = self.pending_base
        if pending is not None and pending[1] is not self.engine.active:
            self.pending_base = None
            return
        if pending is None or sample is None or not sample.acknowledges(pending[0]):
            return

        # Consume the acknowledgement on arrival. The next control tick can
        # fall after the source deadline even when RT accepted this frame in time.
        mark, motion, deadline = pending
        try:
            self.real_session._check_csp(sample)
            if self.base.latest(self._now()) is None:
                raise ValueError('DEXBOT2_TRACER_FEEDBACK_LOST')
            command = self.base.command(motion.base_velocity)
            now = self._now()
            if now >= deadline:
                raise ValueError('DEXBOT2_RT_ACCEPTANCE_TIMEOUT')
            self._require_rt_ack(sample, now)
            self.engine.check_lease(motion.lease_id, motion.epoch, now)
            self.base.pub.publish(command)
        except (KeyError, OSError, RuntimeError, ValueError) as exc:
            self._abort(str(exc))
            return
        self.base_ack_stamp_ns = mark
        self.pending_base = None
        self.engine.applied = motion
        self._rt_receipt(motion, now)

    def _rt_receipt(self, motion, now):
        mark("rt_ack", motion.stamp)
        self.last_receipt_motion = motion
        self._event(now, 'TARGET_APPLIED', 'S600_RT_STREAM_ACK', motion)
        if self.mpc is not None and self.mpc.submitted_reference is not None:
            submitted, reference_stamp = self.mpc.submitted_reference
            if submitted is motion:
                self.mpc.mark_applied_reference(reference_stamp, now)
                self.mpc.submitted_reference = None

    def _event(self, now, state, code, source):
        self.event_pub.publish(RuntimeEvent(stamp=stamp(now), run_id=self.run_id, task_id=source.task_id,
            command_id=source.command_id, observation_id=source.observation_id, component=self.get_name(),
            state=state, code=code, simulated=False, runtime_mode=self.runtime_mode))

    def _snapshot(self, now, monotonic_now):
        sample = self.observer.latest(monotonic_now)
        return (sample.status if sample else None), sample

    def _preflight(self, now, feedback):
        if feedback is None or feedback.positions is None:
            return 'waiting for qualified ABI 5 feedback'
        age = now - feedback.stamp
        if not 0 <= age <= self.teleop.config['feedback_max_age']:
            return 'feedback timestamp ahead' if age < 0 else 'feedback stale'
        if feedback.arm_profile is None:
            return 'waiting for RT arm speed and acceleration'
        body = getattr(self.teleop, 'body', None)
        required = self.device.arm_names | self.device.waist_names if body else self.device.arm_names
        for name in sorted(required):
            if not math.isfinite(feedback.velocities.get(name, math.nan)):
                return 'missing RT velocity for ' + name
        for side in ('left', 'right'):
            frame = self.frames.get(side)
            if body and frame is not None and frame.stop:
                return 'VR stop latched'
            if frame is None or (body.input_error(frame) if body else not frame.valid):
                return 'waiting for valid ' + side + ' controller'
            if not 0 <= now - frame.stamp <= self.teleop.config['input_max_age']:
                return side + ' controller timestamp out of range'
        if body and self.real_session.release_confirmed:
            # Re-entry requires both controllers at rest. A held trigger or
            # displaced stick must not carry motion into a new session.
            for side in ('left','right'):
                f=self.frames[side]
                if (f.buttons or not 0<=f.grip<.3 or not 0<=f.trigger<=.02
                        or not body.centered(f)):
                    return 'release controls'
        return 'ready' if self.teleop._warm_ready(feedback) else 'warming IK worker'

    def _prepare(self, request, reply):
        if self.preflight_enabled and self.preflight_status != 'ready':
            reply.success, reply.message = False, self.preflight_status
            return reply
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
            if self.count_publishers(self.feedback_topic) != 1:
                raise ValueError('DEXBOT2_EXPECTED_S600_FEEDBACK_PUBLISHER')
            self._claim_command()
            try:
                self.real_session.prepare(sample, mono)
                self._open_publisher()
            except Exception:
                self.real_session.phase = 'idle'
                self._drop_publisher()
                raise
            self.reason = 'WAITING_FOR_S600_LOCAL_ARM'
        except (OSError, RuntimeError, ValueError) as exc:
            reply.success, reply.message = False, str(exc)
            return reply
        reply.success, reply.message = True, self.reason
        return reply

    def _claim_command(self):
        claim = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        try:
            claim.bind(f'\0bindu.dexbot2.command.{self.context.get_domain_id()}')
        except OSError as exc:
            claim.close()
            if exc.errno == errno.EADDRINUSE:
                raise ValueError('DEXBOT2_EXISTING_COMMAND_PUBLISHER') from exc
            raise
        self.command_claim = claim

    def _open_right_hand(self, request, reply):
        now, stamp = self._now(), seconds(request.stamp)
        try:
            self.engine.check_lease(request.lease_id, request.epoch, now)
        except Rejected as exc:
            reply.code = str(exc)
            return reply
        if ((request.operation, request.side) != ('open', 'right') or
                not 0. < request.valid_for <= .4 or not self.hand_request_after < stamp <= now or
                now >= stamp + request.valid_for):
            reply.code = 'DEXBOT2_RIGHT_HAND_STALE_REQUEST'
            return reply
        base = self.base
        try:
            if self.requested != 'right_hand' or (base is not None and (
                    base.phase not in ('idle', 'stopped') or not base.still(base.latest(now)))):
                raise ValueError('DEXBOT2_RIGHT_HAND_REQUIRES_IDLE_CSP_HOLD')
            self.real_session.open_right_hand(self.observer.latest(time.monotonic()),
                                              valid_until=min(stamp + request.valid_for, self.engine.expires))
        except ValueError as exc:
            reply.code = str(exc)
        except (OSError, RuntimeError) as exc:
            self._abort(str(exc))
            reply.code = str(exc)
        else:
            self.hand_request_after = stamp
            reply.accepted, reply.code = True, 'DEXBOT2_RIGHT_HAND_SENT'
        return reply

    def _acquire(self, owner, resources, now, *, mode='external'):
        if getattr(getattr(self, 'teleop', None), 'collision_latched', False) and mode != 'teleop_recovery':
            raise Rejected('DEXBOT2_TELEOP_COLLISION_LATCHED')
        if self.engine.lease_id or self.engine.stopping:
            raise Rejected('BUSY')
        if self.real_session.phase != 'holding' or self.real_session.hand_pending:
            raise Rejected('DEXBOT2_SOURCE_REQUIRES_CSP_HOLD')
        arms = ('left_arm', 'right_arm')
        groups = arms + (('waist',) if self.waist_enabled else ()) + (('base',) if self.base else ())
        if mode == 'right_hand' and not self.real_session.right_hand_release:
            raise Rejected('UNSUPPORTED_RESOURCE')
        if mode in self.mpc_configuration_errors:
            raise Rejected(self.mpc_configuration_errors[mode])
        if mode == 'mpc_fixed' and self.base is None:
            raise Rejected('UNSUPPORTED_RESOURCE')
        expected = groups if mode == 'mpc' else arms
        if mode == 'teleop' and getattr(self.teleop, 'body', None) is not None:
            if self.base is not None or self.observer.sample is None or not self.device.waist_names <= self.observer.sample.reference.keys():
                raise Rejected('BODY_REQUIRES_FIXED_BASE_AND_FOUR_REFERENCES')
            expected = arms + ('waist', 'head')
        if mode == 'teleop_recovery' and getattr(self.teleop, 'body', None) is not None:
            raise Rejected('BODY_RECOVERY_REQUIRES_OPERATOR')
        resources = tuple(resources) if resources else expected
        if ((mode != 'external' and resources != expected) or
                (mode == 'external' and (not set(arms) <= set(resources) <= set(groups) or
                 ('waist' in resources and not self.device.waist_names <= self.observer.sample.reference.keys())))):
            raise Rejected('UNSUPPORTED_RESOURCE')
        if self.base is not None and (self.base.phase not in ('idle', 'stopped') or
                ('base' in resources and not self.base.still(self.base.latest(now)))):
            raise Rejected('DEXBOT2_TRACER_STOP_UNCONFIRMED')
        if mode == 'teleop':
            # read_feedback can otherwise fall back to a cached last_feedback.
            latest = self.observer.latest(time.monotonic())
            if latest is None or not latest.positions:
                raise Rejected('FEEDBACK_STALE')
            if latest.stamp > now:
                raise Rejected('FEEDBACK_CLOCK_AHEAD')
        self.engine.acquire(owner, resources, 2., now)
        self.requested = mode
        self.real_session.last_body_error = None
        self.real_session.reset_tracking()
        self.real_session.teleop_drive_tracking = mode == 'teleop'
        self.reference_after = self.mpc_selected_at = self.hand_request_after = now
        self.ready_deadline = time.monotonic() + self.ready_timeout

    def _lease(self, request, reply):
        now = self._now()
        try:
            if request.operation == 'acquire':
                # Older hand clients claim a stationary hold with an empty resource list.
                hand_hold = not request.resources and request.owner == 'right_hand'
                self._acquire(request.owner, request.resources, now, mode='right_hand' if hand_hold else 'external')
            elif request.operation == 'acquire_right_hand':
                self._acquire(request.owner, request.resources, now, mode='right_hand')
            elif request.operation == 'renew':
                self.engine.renew(request.lease_id, request.epoch, now)
            elif request.operation == 'release':
                self.engine.check_lease(request.lease_id, request.epoch, now)
                self.engine.halt(now)
            else:
                raise Rejected('INVALID_OPERATION')
            reply.ok, reply.code = True, 'OK'
        except (ValueError, RuntimeError) as exc:
            reply.ok, reply.code = False, str(exc)
        if not reply.ok and (reply.code == 'BUSY' or self.engine.lease_id):
            reply.lease_id, reply.epoch = '', 0
            if reply.code == 'BUSY':
                self.get_logger().info(f'Lease busy, owner={self.engine.owner or "stopping"}')
        else:
            reply.lease_id, reply.epoch = self.engine.lease_id, self.engine.epoch
        reply.profile_hash = self.engine.profile.digest
        return reply

    def _accept(self, msg):
        return self._submit_motion(decode_motion(msg), self._now(), msg)

    def _check_external_ready(self, motion, now):
        if self.requested != 'external' or self.phase != 'active':
            raise Rejected('SOURCE_NOT_READY')
        if motion.resource_groups != self.engine.stream_state.groups:
            raise Rejected('RESOURCE_NOT_OWNED')
        sample = self.observer.latest(time.monotonic())
        try:
            self.real_session._check_csp(self.real_session._bound_sample(sample))
            if motion.base_velocity is not None:
                self._require_rt_ack(sample, now)
        except ValueError as exc:
            self.engine.halt(now, str(exc))
            raise Rejected(str(exc)) from exc

    def _submit_motion(self, motion, now, msg=None):
        previous_revision = self.engine.revision
        check_ready = self._check_external_ready if msg is not None else None
        mark("engine_submit", motion.stamp)
        receipt = self.engine.submit(motion, now, check_ready=check_ready)
        if receipt[0] > previous_revision:
            mark("reference_publish", motion.stamp)
            self.accepted_pub.publish(encode_motion(motion) if msg is None else msg)
        return receipt

    def _control(self, request, reply):
        try:
            reply.ok, reply.code = self.engine.control(request.operation, request.lease_id, request.epoch, self._now())
        except Rejected as exc:
            reply.ok, reply.code = False, str(exc)
        return reply

    def _submit_service(self, request, reply):
        try:
            reply.revision, switched = self._accept(request.command)
            reply.switch_stamp = stamp(switched)
            reply.accepted, reply.code = True, 'OK'
        except (ValueError, RuntimeError) as exc:
            reply.accepted, reply.code, reply.revision = False, str(exc), self.engine.revision
            self._event(self._now(), 'REJECTED', reply.code, request.command)
        return reply

    def _stream(self, msg):
        try:
            if msg.mode not in ('joint_target', 'whole_body_target'):
                raise Rejected('STREAM_REQUIRES_JOINT_TARGET')
            self._accept(msg)
        except (ValueError, RuntimeError) as exc:
            self._event(self._now(), 'REJECTED', str(exc), msg)

    def _request_source(self, mode):
        now = self._now()
        if mode not in ('cancel', 'release'):
            self._acquire(mode, (), now, mode=mode)
        elif mode == 'release':
            if self.engine.lease_id or self.engine.stopping:
                self.release_after_stop = True
                if not self.engine.stopping:
                    self.engine.halt(now)
            else:
                mono = time.monotonic()
                self.real_session.request_stop(self.observer.latest(mono), mono, release=True)
        elif self.real_session.hand_pending:
            self.real_session.requested_release = True
            if self.engine.stopping:
                return
            self.engine.halt(now)
        elif self.engine.lease_id:
            self.engine.halt(now)

    def stop(self):
        self._end_controls()
        now, mono = self._now(), time.monotonic()
        self.pending_base = self.pending_joint_receipt = self.last_receipt_motion = None
        self.base_ack_stamp_ns = 0
        self.requested = self.mpc_reference = None
        self.teleop_recovery = None
        self.hand_request_after = now
        self.execution.end()
        self._stop_base(now, mono)
        try:
            self.real_session.request_stop(self.observer.latest(mono), mono,
                                           release=self.real_session.requested_release or self.real_session.hand_pending)
        except (OSError, ValueError, RuntimeError):
            self.real_session._release(self.observer.latest(mono), mono)
        self._clear_mpc()
        self.phase = self.real_session.phase

    def _stop_base(self, now, mono):
        if self.base is not None:
            try:
                self.base.stop(now, mono)
            except Exception as exc:
                if self.base.phase != 'stopping':
                    self.base.phase = 'unconfirmed'
                self.get_logger().error(f'DEXBOT2_TRACER_STOP_FAILED: {exc}')

    def stop_status(self):
        arm = {'holding': 'confirmed', 'idle': 'unconfirmed', 'fault': 'unconfirmed'}.get(
            self.real_session.phase, 'stopping')
        states = {'joints': arm}
        if self.base is not None and self.base.phase != 'idle':
            if self.base.phase == 'stopped':
                states['base'] = 'confirmed' if self.base.confirmed_rest(self._now()) else 'unknown'
            else:
                states['base'] = 'unconfirmed' if self.base.phase == 'unconfirmed' else 'stopping'
        port = getattr(self, 'teleop_base', None)
        if port and port.stop_state:
            states['base'] = port.stop_state
        return states

    def read_feedback(self, now, dt):
        sample = self.observer.latest(time.monotonic())
        state = self.engine.stream_state
        if sample is None or not sample.positions:
            if state.active is not None:
                raise ValueError('DEXBOT2_RT_OBSERVATION_LOST')
            return self.last_feedback
        mobile = 'base' in state.groups
        base = self.base.latest(now) if self.base and mobile else None
        if state.active is not None and mobile and base is None:
            raise ValueError('DEXBOT2_TRACER_FEEDBACK_LOST')
        self.last_feedback = self._feedback(sample, base)
        return self.last_feedback

    @staticmethod
    def _feedback(sample, base):
        positions = sample.observed_positions if sample is not None else None
        x, y, yaw = base.pose if base else (0., 0., 0.)
        stamp = min(base.stamp, base.can_stamp) if base else 0.
        return Feedback(sample.measured_at if positions else stamp, positions or {}, x, yaw,
                        base.velocity if base else (0., 0.), simulated=False, base_y=y,
                        joint_velocities=sample.velocities if positions else {})

    def check_target(self, target, velocity):
        try:
            self.real_session.check_target(target, self.observer.sample)
            if velocity is not None:
                self.base.check_velocity(velocity)
        except ValueError as exc:
            raise Rejected('ACTUATION_LIMIT') from exc

    def write_joints(self, target):
        if self.pending_base is not None:
            return False
        self.real_session.check_target(target, self.observer.sample)
        mark = self._publish_target(target)
        motion = self.engine.active
        if motion is not None and self.requested == 'teleop' and getattr(self.teleop, 'release_brakes', None):
            self.teleop.release_wire(motion.stamp, mark)
        if (motion is not None and motion is not self.last_receipt_motion and
                (self.pending_joint_receipt is None or self.pending_joint_receipt[1] is not motion)):
            self.pending_joint_receipt = mark, motion

    def write_combined(self, target, velocity):
        if velocity == (0., 0.):
            self.base.pub.publish(self.base.command(velocity))
            self.pending_base = None
            self.base_ack_stamp_ns = 0
            return self.write_joints(target)
        if self.pending_base is not None:
            return False
        now = self._now()
        motion = self.engine.stream_state.active
        expires = motion.stamp + motion.valid_for
        if expires - now < min(self.robot.profile.control_period, self.rt_ack_timeout):
            self.reason = 'DEXBOT2_RT_ACCEPTANCE_BUDGET'
            self.engine.halt(now, self.reason)
            return False
        self.base.check_velocity(velocity)
        self.real_session.check_target(target, self.observer.sample)
        deadline = min(expires, now + self.rt_ack_timeout)
        self.pending_base = self._publish_target(target), motion, deadline
        return False  # The combined write completes in the matching RT callback.

    def _require_rt_ack(self, sample, now):
        if receipt_state(sample, self.real_session.identity, round(now * 1e9), self.rt_ack_timeout) != 'ok':
            raise ValueError('DEXBOT2_RT_ACCEPTANCE_LOST')
        return True

    def _watch_base_ack(self, sample, now):
        if self.pending_base is None and not self.base_ack_stamp_ns:
            return
        self._require_rt_ack(sample, now)
        if self.pending_base is not None and now >= self.pending_base[2]:
            raise ValueError('DEXBOT2_RT_ACCEPTANCE_TIMEOUT')

    def _send(self, positions, arm_mode, hand_action, *, valid_until=None):
        return super()._publish(positions, arm_mode=arm_mode,
                                kp=self.gains if arm_mode == Dexbot2RealSession.CSP else None,
                                hand_action=hand_action, valid_until=valid_until)

    def _drop_publisher(self):
        try:
            super()._drop_publisher()
        finally:
            if self.command_claim is not None:
                self.command_claim.close()
                self.command_claim = None
            self.real_session.interrupt_hand()

    def _publish_target(self, reference):
        motion = self.engine.stream_state.active
        deadline = min(motion.stamp + motion.valid_for, self.engine.stream_state.expires) if motion is not None else None
        stamp = motion.stamp if motion is not None else 0.
        mark("wire_begin", stamp)
        wire = self.real_session.publish_target(reference, valid_until=deadline)
        if timing_trace._enabled:
            mark("wire_sent", stamp, wire_ns=wire, rt_ns=self.observer.sample.rt_ns, target_rad=dict(reference))
        return wire

    def _limit_mpc_position(self, name, position):
        return self.real_session.limit_mpc_position(name, position, self.observer.sample)

    def _abort(self, reason):
        self._end_controls(reason)
        now, mono = self._now(), time.monotonic()
        self.release_after_stop = False
        if reason == 'DEXBOT2_TRACER_FEEDBACK_LOST' and self.engine.lease_id:
            self.engine.halt(now, reason)
            self.reason = reason
            return
        if self.real_session.phase == 'releasing':
            self.real_session.phase = self.phase = 'fault'
            self.reason = reason
            return
        self.pending_base = self.pending_joint_receipt = self.last_receipt_motion = None
        self.base_ack_stamp_ns = 0
        if self.engine.lease_id:
            self.engine.halt(now, reason)
        else:
            self._stop_base(now, mono)
        self.real_session._release(self.observer.latest(mono), mono)
        self.requested = self.mpc_reference = None
        self.teleop_recovery = None
        self.execution.end()
        self._clear_mpc()
        self.phase, self.reason = 'releasing', reason
        if reason=='DEXBOT2_SOURCE_INTERRUPTED':
            cause = getattr(self.teleop, 'input_pause', None)
            detail = (operator_reason(cause)+'，输入超时' if cause else '输入或控制任务超时')+' [DEXBOT2_SOURCE_INTERRUPTED]'
            self.get_logger().warn('【中断】' + detail + '。正在释放，请保留窗口。')
        else:
            self.get_logger().warn('【中断】' + operator_reason(reason))

    def _teleop_stop(self, reason, now):
        self._end_controls(reason)
        self.engine.halt(now, reason)
        self.reason = reason
        self.get_logger().warn(operator_reason(reason))

    def _recover_teleop(self, request, reply):
        now, mono = self._now(), time.monotonic()
        teleop = self.teleop
        acquired = False
        try:
            if not getattr(teleop, 'collision_latched', False):
                raise Rejected('DEXBOT2_RECOVERY_NO_COLLISION')
            sample = self.real_session._bound_sample(self.observer.latest(mono))
            self.real_session._check_csp(sample)
            geometry = teleop.guard.geometry
            if (self.real_session.phase == 'holding' and not self.engine.lease_id and not self.engine.stopping
                    and not geometry.contacts(geometry.vector(sample.positions), depths=False)):
                teleop.collision_latched = False
                teleop.status = dict(reason='DEXBOT2_RECOVERY_CLEAR')
                reply.success, reply.message = True, 'DEXBOT2_RECOVERY_CLEAR'
                return reply
            self._acquire('teleop_recovery', (), now, mode='teleop_recovery')
            acquired = True
            reference = self._anchor(sample)
            preview = self.execution.preview_teleop(now, recovery=True)
            target, contacts = teleop.guard.recover(sample.positions, reference, preview,
                                                     mono + self.robot.profile.max_tick_gap)
            segment, _ = preview(target)
            expires = self.engine.stream_state.expires
            submitted = self._now()
            if segment.end >= expires or submitted - now >= self.robot.profile.max_tick_gap:
                raise Rejected('DEXBOT2_RECOVERY_EXPIRES')
            # Preserve the checked spline start and configuration at admission.
            self.execution.begin('teleop', reference, sample.measured_at, mono)
            if not self.execution.submit_teleop(self.execution.active_epoch, target, now, expires, now, mono):
                raise Rejected('DEXBOT2_RECOVERY_NOT_SUBMITTED')
            self.teleop_recovery = (target, segment.end, contacts)
            self.real_session.phase = self.phase = 'active'
            reply.success, reply.message = True, 'DEXBOT2_RECOVERY_SUBMITTED'
        except (KeyError, OSError, ValueError, RuntimeError) as exc:
            if acquired:
                self._teleop_stop(str(exc), self._now())
            reply.success, reply.message = False, str(exc)
        return reply

    def _advance_teleop_recovery(self, feedback, now):
        target, end, previous = self.teleop_recovery
        geometry = self.teleop.guard.geometry
        contacts = geometry.contacts(geometry.vector(feedback.positions))
        if (not contacts.keys() <= previous.keys() or
                any(depth > previous[pair] + 1e-9 for pair, depth in contacts.items())):
            self._teleop_stop('DEXBOT2_RECOVERY_COLLISION_WORSENED', now)
            return
        self.teleop_recovery = (target, end, contacts)
        if now >= end and max(abs(feedback.positions[n] - q) for n, q in target.items()) <= .001:
            if contacts:
                self._teleop_stop('DEXBOT2_RECOVERY_EXIT_NOT_CLEAR', now)
            else:
                self.teleop.collision_latched = False
                self._teleop_stop('DEXBOT2_RECOVERY_CLEAR', now)

    def _ready(self, now, feedback):
        if self.preflight_enabled and self.requested == 'teleop':
            self.preflight_status = self._preflight(now, feedback)
            return self.preflight_status == 'ready'
        mobile = 'base' in self.engine.stream_state.groups
        if self.requested == 'external':
            if not mobile:
                return True
            base = self.base.latest(now)
            if self.base.pub is None and self.base.still(base):
                self.base.open(base)
            return self.base.ready()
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
        from .sources import Dexbot2Mpc
        return Dexbot2Mpc.from_measured(
            self.ocs2_bridge, self.mpc_tasks[self.requested], self.robot, feedback.positions, self.displacement,
            reference=reference, compliance=self.compliance if self.requested == 'mpc' else None,
            tracer=tracer, base=base,
            waist=self.waist_enabled and tracer is not None, nominal_base=self.nominal_base and tracer is not None,
            anchor_positions=self._anchor(feedback), model_cache=self.mpc_model)

    def _anchor(self, feedback):
        q = {**feedback.positions, **self.device.context, **self.real_session.hold}
        if self.requested == 'teleop' and getattr(self.teleop, 'body', None) is not None:
            q.update({n: feedback.reference[n] for n in self.device.waist_names})
        return self.device._with_passive_joints(q)

    def _advance(self, feedback, now, monotonic_now):
        if self.nominal_base:
            self.base_observation = self.base.latest(now)
        if self.base is not None:
            self.base.step_stop(now, monotonic_now)
        if getattr(self, 'preflight_enabled', False) and self.real_session.phase == 'idle':
            self.teleop.frames = self.frames
            self.preflight_status = self._preflight(now, feedback)
        previous = self.real_session.phase
        self.real_session.step(feedback, monotonic_now)
        self.phase = self.real_session.phase
        if previous != self.phase:
            if self.phase == 'holding':
                self.hand_request_after = now
                if previous == 'enabling_csp':
                    self.engine.reset_device()
                    self.stop_failures = ()
            self.reason = {'idle': 'RT_RELEASE_CONFIRMED', 'fault': 'RT_RELEASE_ENDED_IN_FAULT',
                           'holding': 'RT_CSP_HOLD_OBSERVED'}.get(self.phase, self.reason)
        if (self.engine.lease_id and self.requested in ('mpc', 'mpc_fixed', 'teleop')
                and now < self.engine.stream_state.expires):
            if self.phase == 'holding' and monotonic_now >= self.ready_deadline:
                self.real_session.requested_release = True
                self.engine.halt(now, 'DEXBOT2_SOURCE_READY_TIMEOUT')
                self.reason = 'DEXBOT2_SOURCE_READY_TIMEOUT'
                return
            self.engine.renew(self.engine.lease_id, self.engine.epoch, now)
        if (self.phase == 'holding' and self.requested not in (None, 'right_hand')
                and self.engine.lease_id and self._ready(now, feedback)):
            if self.requested == 'external':
                self.phase = 'active'
            else:
                self._begin_source(self._anchor(feedback), now, monotonic_now)
            self.real_session.phase = self.phase
        if self.phase == 'active' and self.requested not in (None, 'external'):
            if self.requested == 'mpc_fixed':
                base = self.base.latest(now)
                if base is None:
                    raise ValueError('DEXBOT2_FIXED_BASE_FEEDBACK_LOST')
                if not self.base.still(base):
                    raise ValueError('DEXBOT2_FIXED_BASE_MOVED')
            if self.requested == 'teleop_recovery':
                self._advance_teleop_recovery(feedback, now)
            else:
                before = self.engine.active
                self._advance_source(feedback, now, monotonic_now)
                self._commit_controls(time.monotonic())
                if (getattr(self, '_defer_unchanged', False) and self._event_active()
                        and before is self.engine.active and not self.engine.stopping
                        and not self.release_after_stop):
                    return
        if self.control_epoch is not None and not self._event_active():
            self._end_controls()
        mark("executor_tick", now)
        self.engine.tick(now)
        if self.release_after_stop and not self.engine.stopping:
            self.release_after_stop = False
            self.real_session.request_stop(feedback, monotonic_now, release=True)
            self.phase = self.real_session.phase
        if self.control_epoch is not None and (self.engine.stopping or not self.engine.lease_id or self.release_after_stop):
            self._end_controls()
        self._watch_base_ack(feedback, now)

    def _device_report(self):
        now = self._now()
        while self.engine.events:
            event = self.last_event = self.engine.events.popleft()
            self._event(event.stamp, event.state, event.code, event)
        sample = self.observer.latest(time.monotonic())
        try:
            base = self.base.latest(now) if self.base else None
        except (OSError, RuntimeError, ValueError) as exc:
            self.get_logger().warning(f'Tracer observation unavailable: {exc}', throttle_duration_sec=1.)
            base = None
        fb = self._feedback(sample, base)
        stamps = {group: fb.stamp for group, names in self.engine.profile.groups.items()
                  if all(n in fb.positions for n in names)}
        if base is not None:
            stamps['base'] = min(base.stamp, base.can_stamp)
        reference = self.engine.reference
        positions = dict(zip(self.engine.reference_names, reference.q)) if reference is not None else {}
        state = execution_state(self.engine, now, self.instance_id, 'dexbot2', self.last_event,
                                source_stamps=stamps, reference=positions, feedback=fb, include_joints=False)
        self.execution_state_pub.publish(state)
        report = {'base_phase': self.base.phase} if self.base is not None else {}
        if self.real_session.grippers:
            c = self.real_session.grippers
            report['gripper'] = dict(action=list(c.ids), outcome=list(c.outcome), trigger=list(c.issued),
                                     busy=c.busy, blocked=c.blocked, ready=c.ready and time.monotonic()-c.status_at<c.timeout,
                                     right_enabled=bool(c.poses[1]))
            report['control_epoch'] = self.control_epoch
            report['last_control_exit'] = self.last_control_exit
            report['receipt_state'] = self.last_receipt_state
            if self.teleop_base:
                report['chassis'] = self.teleop_base.state
            report['tracer_link'] = bool(self.teleop_base and self.teleop_base.linked)
        if self.preflight_enabled:
            report['teleop_preflight'] = self.preflight_status
        stop = self.stop_status()
        if self.base is not None:
            stop.setdefault('base', 'unknown')  # This outlet has never commanded the idle base.
        report.update(lease_active=bool(self.engine.lease_id), revision=self.engine.revision, stop=stop,
                      rt_release_confirmed=self.real_session.release_confirmed)
        report['rt_accepted_stamp_ns'] = sample.accepted_stamp_ns if sample is not None else 0
        if self.real_session.last_body_error:
            report['last_body_error'] = self.real_session.last_body_error
        report['base_rt_accepted_stamp_ns'] = self.base_ack_stamp_ns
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
        try:
            self._end_controls()
            self.engine.halt(self._now())
        except Exception as exc:
            self.get_logger().error(f'DEXBOT2_LEASE_CLOSE_FAILED: {exc}')
        try:
            self._drop_publisher()
        except Exception as exc:
            self.get_logger().error(f'DEXBOT2_S600_CLOSE_FAILED: {exc}')
        try:
            if self.teleop_base is not None:
                self.teleop_base.close()
            if self.base is not None:
                self.base.close()
        except Exception as exc:
            self.get_logger().error(f'DEXBOT2_TRACER_CLOSE_FAILED: {exc}')
        return super().destroy_node()


def main(factory=Dexbot2Real):
    previous = signal.signal(signal.SIGINT, signal.default_int_handler)
    try:
        spin(factory, threaded=False, signal_handler_options=SignalHandlerOptions.NO, graceful_signals=True)
    except Exception:
        # Only after spin unwinds. Never delay the motion loop or swallow the fault.
        import traceback
        try:
            flags = os.O_WRONLY | os.O_CREAT | os.O_APPEND | os.O_NOFOLLOW
            with os.fdopen(os.open(os.path.expanduser('~/.v18-orin-fault.log'), flags, 0o600), 'a') as f:
                print(time.strftime('%F %T'), os.getpid(), __file__, file=f)
                traceback.print_exc(file=f)
        except OSError:
            pass
        raise
    finally:
        signal.signal(signal.SIGINT, previous)


if __name__ == '__main__':
    main()

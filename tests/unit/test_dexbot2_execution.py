"""Dexbot-2 mode transitions against the production wire mapping."""
from pathlib import Path
import math
import os
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
import xml.etree.ElementTree as ET

from bindu_execution.executor import StreamingExecutor
from bindu_runtime.robot_setup import RobotSetup

from dexbot2_hardware.device import Dexbot2Device, Dexbot2RealSession, Dexbot2RtObserver, Dexbot2Status
from dexbot2_hardware.outlet import Dexbot2Execution, Dexbot2Node, Dexbot2Real
from dexbot2_hardware.sources import Dexbot2Mpc, Dexbot2MpcReference, Dexbot2Teleop
from dexbot2_hardware.tracer import Dexbot2Tracer

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / 'config/robot_wheel_gen2.json'
PACKAGES = {'dexbot2_hardware': ROOT}
STATUS = ('alive=1 ready=1 error=0 hand_held_mask=0 hand_reset=1 sim_restart=1 '
          'state=3 accepted=2 upstream_sample=2 arm_mode=0 write_enable=1')


class PublicExecutionTests(unittest.TestCase):
    def test_readonly_feedback_is_independent_of_lease_and_hand_reset(self):
        import rclpy
        from bindu_runtime.common import seconds
        from dexbot2_hardware.tracer import TracerOdometry

        rclpy.init(args=['--ros-args', '-p', 'tracer_enabled:=true'])
        self.addCleanup(rclpy.shutdown)
        can = Mock()
        with patch.dict(os.environ, BINDU_EXECUTION_ONLY='1'):
            host = Dexbot2Real(tracer_factory=lambda node: Dexbot2Tracer(node, can_feedback_factory=lambda _: can))
        self.addCleanup(host.destroy_node)
        start_ns = host.get_clock().now().nanoseconds - 20_000_000
        base = TracerOdometry(start_ns * 1e-9, (1., 2., .1), (.25, -.1), start_ns * 1e-9 - .01)
        host.base.odometry.append(base)
        can.latest.return_value = base.can_stamp, base.velocity
        status = STATUS.replace('hand_reset=1', 'hand_reset=0').replace('state=3', 'state=1').replace(
            'write_enable=1', 'write_enable=0')

        with patch.object(host, 'execution_state_pub') as publisher:
            def read_state():
                host._device_report()
                return publisher.publish.call_args.args[0]

            state = read_state()
            report = host._device_report()
            self.assertEqual(report['stop']['base'], 'unknown')
            self.assertFalse(report['rt_release_confirmed'])
            self.assertEqual(list(state.feedback_sources), ['base'])
            self.assertAlmostEqual(seconds(state.source_stamps[0]), base.can_stamp, places=5)
            self.assertEqual((state.base_x, state.base_y, state.base_velocity.linear.x), (1., 2., .25))
            self.assertIn('left_arm', state.missing_feedback_groups)
            self.assertFalse(state.joints.position)

            for i, angle in enumerate((.1, .12)):
                ns = start_ns + i * 20_000_000
                q48 = ','.join([str(angle)] + ['0'] * 47)
                host.observer.observe(f'{status} arm_observation=1 rt_session=1 writer=2 rt_ns={ns} '
                                      f'bridge_ns={ns} rt_age_ns=0 upstream_stamp_ns=0 hand_pose=1 q48={q48}',
                                      ns, time.monotonic())
                state = read_state()
                self.assertAlmostEqual(state.joints.position[state.joints.name.index('left_joint1')], angle)
                self.assertIn('base', state.feedback_sources)
                self.assertAlmostEqual(seconds(state.feedback_stamp), ns * 1e-9, places=5)
                if i == 0:
                    self.assertFalse(state.joints.velocity)
            self.assertAlmostEqual(state.joints.velocity[state.joints.name.index('left_joint1')], 1.)
            self.assertFalse(state.lease_active)
            self.assertIsNone(host.command_pub)
            with self.assertRaisesRegex(ValueError, 'PREPARE_REQUIRES_CLEAN_DISARMED'):
                host.real_session.prepare(host.observer.sample, time.monotonic())
            can.latest.return_value = None
            state = read_state()
            self.assertIn('left_arm', state.feedback_sources)
            self.assertNotIn('base', state.feedback_sources)

        writable = rclpy.create_node('writable_tracer_configuration')
        self.addCleanup(writable.destroy_node)
        writable.enabled = True
        with self.assertRaisesRegex(ValueError, 'REQUIRES_MEASURED_TRACK_AND_WHEEL_CAP'):
            Dexbot2Tracer(writable, can_feedback_factory=lambda _: can)

    def test_timed_trajectory_round_trips_with_derivatives_and_revision(self):
        from bindu_contracts.contracts import Motion
        from bindu_runtime.execution_protocol import decode_motion, encode_motion
        motion = Motion('chunk', 'lease', 4, 'profile', 'task', 'obs', 'joint_reference_segment',
                        '', 10.25, .75, ('j', 'k'), offsets=(.125, .5), points=((.1, .1), (.2, .2)),
                        velocities=((.01, .01), (0., 0.)), accelerations=((.02, .02), (0., 0.)), schema_version=2,
                        resource_groups=('a', 'b'), expected_revision=12, runtime_mode='real')
        self.assertEqual(decode_motion(encode_motion(motion)), motion)

    def attach_memory_rt(self, host):
        """Supply stationary S600 samples and consume every write in memory."""
        from std_msgs.msg import String
        host.real_session.send = lambda *args, **kwargs: host.get_clock().now().nanoseconds
        q48 = ','.join(['0'] * 14 + ['-0.2'] + ['0'] * 33)
        arm = ','.join(['0'] * 14)
        gains = ','.join(['300'] * 14)

        def observe():
            ns = host.get_clock().now().nanoseconds
            fields = STATUS.replace('arm_mode=0', 'arm_mode=2')
            host._observe_status(String(data=f'{fields} arm_observation=1 rt_session=1 writer=2 rt_ns={ns} '
                f'bridge_ns={ns} rt_age_ns=0 upstream_stamp_ns={ns} arm_csp_mask=16383 hand_pose=1 '
                f'q48={q48} csp_reference={arm} drive_csp_kp={gains}'))

        observe()
        sample = host.observer.sample
        host.device.capture(sample.measured)
        host.real_session.identity = sample.identity
        host.real_session.hold = host.real_session.last_target = dict(sample.reference)
        host.real_session.phase = 'holding'
        host.create_timer(.005, observe)
        self.assertFalse(host.enabled)
        self.assertIsNone(host.command_pub)
        self.assertEqual(host.local_sources, ())

    def test_same_ros_client_on_bindu_and_dexbot2(self):
        from dataclasses import replace
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from bindu_contracts.contracts import Motion
        from bindu_interfaces.msg import MotionCommand, RuntimeEvent
        from bindu_interfaces.srv import ControlExecution, Lease, SubmitMotion
        from bindu_runtime.execution_client import ExecutionClient
        from bindu_runtime.execution_node import ExecutionNode
        from bindu_runtime.execution_protocol import encode_motion

        robot = RobotSetup.load(CONFIG, PACKAGES, load_teleop=False)
        groups = ('left_arm', 'right_arm')
        names = tuple(j for g in groups for j in robot.profile.groups[g])
        for host_type, mode in ((ExecutionNode, 'simulation'), (Dexbot2Real, 'real')):
            with self.subTest(mode=mode), patch.dict(os.environ, BINDU_EXECUTION_ONLY='1'):
                rclpy.init(args=['--ros-args', '-p', 'profile:=' + str(robot.profile_path),
                    '-p', 'arm_kp_raw:=[' + ','.join(['300'] * 14) + ']'])
                executor = SingleThreadedExecutor()
                host = host_type()
                source = Node('independent_source')
                try:
                    if mode == 'real':
                        self.attach_memory_rt(host)
                    client = ExecutionClient(source, profile=robot.profile, runtime_mode=mode)
                    accepted, events = [], []
                    source.create_subscription(MotionCommand, 'execution/accepted', accepted.append, 10)
                    source.create_subscription(RuntimeEvent, 'events', events.append, 10)
                    executor.add_node(host)
                    executor.add_node(source)

                    def until(predicate):
                        deadline = time.monotonic() + 4.
                        while not predicate() and time.monotonic() < deadline:
                            executor.spin_once(timeout_sec=.025)
                        self.assertTrue(predicate(), str(client.state))

                    def call(service, request):
                        future = service.call_async(request)
                        until(future.done)
                        return future.result()

                    until(lambda: client.state and client.state.joints.velocity and client.leases.service_is_ready())
                    grant = call(client.leases, Lease.Request(operation='acquire', owner='mpc', resources=list(groups)))
                    self.assertTrue(grant.ok, grant.code)
                    until(lambda: client.state.lease_active)
                    q = dict(zip(client.state.joints.name, client.state.joints.position))
                    motion = Motion('probe-1', grant.lease_id, grant.epoch, grant.profile_hash, 'task', 'obs',
                        'joint_target', '', source.get_clock().now().nanoseconds / 1e9, 1., names,
                        tuple(q[n] for n in names), schema_version=2, resource_groups=groups, runtime_mode=mode)
                    request = SubmitMotion.Request(command=encode_motion(motion))
                    first = call(client.submit, request)
                    self.assertTrue(first.accepted, first.code)
                    self.assertEqual(call(client.submit, request), first)
                    until(lambda: accepted and client.state.command_id == motion.command_id)
                    self.assertEqual(accepted, [request.command])
                    self.assertEqual(client.state.state, 'RUNNING')
                    self.assertEqual(client.state.lease_epoch, grant.epoch)
                    self.assertEqual(client.state.revision, first.revision)
                    if mode == 'real':
                        until(lambda: any(e.code == 'S600_RT_STREAM_ACK' and e.command_id == motion.command_id
                                          and e.observation_id == 'obs' for e in events))
                    foreign = replace(motion, command_id='foreign', lease_id='other')
                    rejected = call(client.submit, SubmitMotion.Request(command=encode_motion(foreign)))
                    self.assertEqual((rejected.accepted, rejected.code), (False, 'INVALID_LEASE'))
                    self.assertEqual(host.engine.lease_id, grant.lease_id)
                    stop = ControlExecution.Request(operation='stop', lease_id=grant.lease_id, epoch=grant.epoch)
                    result = call(client.control, stop)
                    self.assertEqual((result.ok, result.code), (True, 'STOP_REQUESTED'))
                    until(lambda: client.state.state == 'CANCELED' and client.state.command_id == motion.command_id)
                    if client.state.lease_active:
                        self.assertTrue(call(client.leases, Lease.Request(operation='release',
                            lease_id=grant.lease_id, epoch=grant.epoch)).ok)
                    self.assertEqual(call(client.submit, request), first)
                    self.assertFalse(call(client.control, stop).ok)
                    self.assertEqual(accepted, [request.command])
                finally:
                    executor.shutdown()
                    source.destroy_node()
                    host.destroy_node()
                    rclpy.shutdown()


class Dexbot2ExecutionTests(unittest.TestCase):
    def setUp(self):
        self.robot = RobotSetup.load(CONFIG, PACKAGES)
        self.device = Dexbot2Device(self.robot.position_mapping,
                                    self.robot.active_joints)
        self.sent = []
        self.execution = Dexbot2Execution(
            self.robot.profile, lambda reference: self.sent.append(self.device.encode(reference)))

    def capture(self, at, angle, body=-.2):
        channels = self.device.mapping.channels
        positions = dict.fromkeys(channels, 0.)
        positions.update(arm_l_joint_1=angle, tihu_t1=body, left_thumb_tip=.1)
        self.device.gate.observe_status(STATUS, at)
        self.device.gate.observe_joint_state(channels, [positions[n] for n in channels], at, at)
        self.device.capture()
        return self.device.snapshot(at)[1]

    def test_installed_robot_profile(self):
        self.assertEqual((len(self.robot.active_joints), len(self.robot.context_joints)), (14, 5))
        self.assertEqual(self.robot.active_joints[:7], tuple(f'left_joint{i}' for i in range(1, 8)))
        self.assertEqual(self.robot.base_frame, 'dipan_link')
        timing = self.robot.profile.stream_timing
        self.assertEqual((timing.frame_period, timing.input_timeout, timing.lease_ttl), (.02, .25, 2.))
        self.assertEqual((timing.solve_budget, timing.result_window, timing.command_ttl), (.03, .06, .08))
        for config in self.robot.single_arm_configs.values():
            self.assertEqual(config['kinematics']['solve_timeout'], .03)
            self.assertEqual(config['kinematics']['worker_timeout'], .35)

    def test_teleop_pairs_only_results_still_fresh_at_submission(self):
        execution = self.execution
        positions = dict.fromkeys(self.robot.profile.limits, 0.)
        execution.begin('teleop', positions, 1., 10.)
        source = Dexbot2Teleop.__new__(Dexbot2Teleop)
        source.workers = {side: Mock(busy=False) for side in ('left', 'right')}
        source.sessions = {side: Mock(mode='follow', generation=1, cfg={'input_max_age': .25})
                           for side in source.workers}
        source.frames = {side: SimpleNamespace(stamp=1.05) for side in source.sessions}
        source.hold, source.pending = {}, {}
        measured = SimpleNamespace(positions=positions, measured_at=1.01, stamp=1.05)
        for side, worker in source.workers.items():
            worker.poll.return_value = source.sessions[side].request.return_value = None
        source.tick(execution, measured, 1.05, 10.05)
        for session in source.sessions.values():
            session.request.assert_called_once_with(positions, 1.01, 1.05)
        measured.measured_at = .99
        source.tick(execution, measured, 1.05, 10.05)
        for session in source.sessions.values():
            self.assertEqual(session.request.call_count, 1)
        measured.measured_at = 1.01

        for side, origin in [('left', 1.01), ('right', 1.05)]:
            request = SimpleNamespace(generation=1, stamp=1.05, result_valid_until=origin + .06,
                                      expires=origin + .08)
            joint = self.robot.profile.groups[side + '_arm'][0]
            source.pending[side] = ({joint: 0.}, request)
        now = source.pending['left'][1].result_valid_until
        execution.clock = lambda: now
        source.tick(execution, measured, now - .001, 10.069)
        self.assertEqual(self.sent, [])
        source.tick(execution, measured, now, 10.07)
        self.assertNotIn('left', source.pending)
        self.assertEqual(self.sent, [])

    def test_handoff_uses_measurement_and_revokes_old_source_in_both_directions(self):
        feedback = self.capture(1., .1)
        self.assertAlmostEqual(feedback.positions['xiaotui_joint'], .1)
        self.assertEqual(feedback.status.accepted, 2)
        teleop = self.execution.begin('teleop', feedback.positions, 1., 10.)
        self.assertTrue(self.execution.submit_teleop(
            teleop, {'left_joint1': .12}, 1.01, 1.1, 1.02, 10.02))
        self.assertEqual(len(self.sent[-1]), 48)
        self.assertEqual(self.sent[-1][0], .12)
        self.assertEqual(self.sent[-1][14], -.2)
        self.assertEqual(self.sent[-1][18], .1)

        self.execution.end()
        self.assertFalse(self.execution.submit_teleop(
            teleop, {'left_joint1': .2}, 1.03, 1.1, 1.04, 10.04))
        mpc = self.execution.begin('mpc', self.capture(2., .13, body=-.3).positions, 2., 20.)
        self.assertFalse(self.execution.submit_teleop(
            teleop, {'left_joint1': .3}, 2.01, 2.1, 2.02, 20.02))
        speeds = dict.fromkeys(self.execution.arm_names, 0.)
        speeds['left_joint1'] = .1
        self.assertTrue(self.execution.submit_mpc(mpc, speeds, 2.02, 2.1, 2.03, 20.03))
        self.assertAlmostEqual(self.sent[-1][0], .132)
        self.assertEqual(self.sent[-1][14], -.3)

        self.execution.end()
        new_teleop = self.execution.begin('teleop', self.capture(3., .15).positions, 3., 30.)
        self.assertFalse(self.execution.submit_mpc(mpc, speeds, 3.02, 3.1, 3.03, 30.03))
        self.assertFalse(self.execution.submit_teleop(
            teleop, {'left_joint1': .25}, 3.02, 3.1, 3.03, 30.03))
        self.assertTrue(self.execution.submit_teleop(
            new_teleop, {'right_joint1': -.1}, 3.02, 3.1, 3.03, 30.03))
        self.assertEqual((self.sent[-1][0], self.sent[-1][7]), (.15, -.1))
        self.assertEqual(len(self.sent), 3)

    def test_rt_fault_is_reported_even_when_feedback_is_invalidated(self):
        self.capture(1., .1)
        fault = STATUS.replace('error=0', 'error=2').replace('state=3', 'state=4')
        self.device.gate.observe_status(fault, 1.01)
        status, feedback = self.device.snapshot(1.02)
        self.assertEqual((status.state, status.error), (4, 2))
        self.assertIsNone(feedback)

    def test_mpc_uses_the_limited_reference_as_its_next_integration_seed(self):
        feedback = self.capture(1., .1)
        device = Dexbot2RealSession(self.robot.profile, self.device, [300.] * 14, None, None)
        rt = SimpleNamespace(reference=dict(feedback.positions), positions=dict(feedback.positions))
        self.execution.limit_mpc_position = lambda name, position: device.limit_mpc_position(name, position, rt)
        mpc = self.execution.begin('mpc', rt.reference, 1., 10.)
        joint = 'left_joint1'
        speeds = dict.fromkeys(self.execution.arm_names, 0.)
        speeds[joint] = .2
        for i in range(1, 26):
            stamp = 1. + i * .02
            self.assertTrue(self.execution.submit_mpc(mpc, speeds, stamp, stamp + .1, stamp, stamp + 9.))
        held = .1 + math.radians(2.)
        self.assertAlmostEqual(self.execution.reference[joint], held)
        self.assertAlmostEqual(self.sent[-1][0], held)

        # Integration is bounded around the observed RT reference, while the
        # existing guard still rejects excessive physical following error.
        rt.positions[joint] = .08
        with self.assertRaisesRegex(ValueError, 'DEXBOT2_RT_TARGET_LEAD'):
            device.check_target(self.execution.reference, rt)

        speeds[joint] = -.2
        self.assertTrue(self.execution.submit_mpc(mpc, speeds, 1.52, 1.62, 1.52, 10.52))
        self.assertAlmostEqual(self.sent[-1][0], held - .004)

    def test_mpc_target_respects_both_rt_and_measured_position_bounds(self):
        feedback = self.capture(1., .1)
        sent = []
        device = Dexbot2RealSession(self.robot.profile, self.device, [300.] * 14,
                                    lambda positions, *_: sent.append(positions), None)
        rt = SimpleNamespace(reference=dict(feedback.positions), positions=dict(feedback.positions))
        joint = 'right_joint2'
        current = rt.reference[joint]
        arm = {name: rt.reference[name] for name in device.names}
        for direction in (-1., 1.):
            with self.subTest(direction=direction):
                rt.positions[joint] = current - direction * math.radians(1.004)
                target = device.limit_mpc_position(joint, current + direction * math.radians(2.), rt)
                self.assertAlmostEqual(math.degrees(target - current), direction * 1.996)
                device.check_target({**arm, joint: target}, rt)
                device.publish_target({**arm, joint: target})

        rt.positions[joint] = current - math.radians(6.)
        target = device.limit_mpc_position(joint, current, rt)
        with self.assertRaisesRegex(ValueError, 'DEXBOT2_RT_TARGET_LEAD'):
            device.check_target({**arm, joint: target}, rt)
        self.assertEqual(len(sent), 2)

    def test_mpc_reports_the_reference_it_solved(self):
        feedback = self.capture(1., .1)
        device = Dexbot2RealSession(self.robot.profile, self.device, [300.] * 14, None, None)
        rt = SimpleNamespace(reference=feedback.positions, positions=feedback.positions)
        self.execution.limit_mpc_position = lambda name, position: device.limit_mpc_position(name, position, rt)
        self.execution.begin('mpc', rt.reference, 1., 10.)

        zero = (0., 0., 0., 1.)
        end = (0., 0., math.sqrt(.5), math.sqrt(.5))
        parked = (0.,) * 5
        hold = Dexbot2MpcReference(1.01, ((.1, 0., 0., 0., *end), (.3, 0., 0., 0., *end)),
                                   (parked, parked))
        travelling = Dexbot2MpcReference(1.075, hold.points,
                                         ((0., 0., 0., .05, 0.),) * 2)

        source = Dexbot2Mpc.__new__(Dexbot2Mpc)
        source.anchor = (0., 0., 0., *zero, *parked)
        source.tracer = SimpleNamespace(latest=lambda now: SimpleNamespace(
            pose=(0., 0., 0.), stamp=now, can_stamp=now))
        source.names = source.command_joints = self.execution.arm_names
        source.solve_joints = set(source.names)
        source.compliance = source.gated_motion = source.pending = source.first_reference = None
        source.applied_reference = None
        source.context, source.last_requested, source.unsent = {}, 0., b''
        source._write_request = lambda now: setattr(source, 'unsent', b'')
        def read_reply():
            source.reply_received = source.pending.solve_until_mono
            return ['input', *(['0'] * 11), '1', *(['0'] * (len(source.names) - 1))]
        source._read = read_reply
        source.reference = lambda: hold
        sample = SimpleNamespace(positions=feedback.positions, stamp=1.06, measured_at=.99)
        source.tick(self.execution, sample, 1.07, 10.07)
        self.assertIsNone(source.pending)  # captured before this source owned the arms
        sample.measured_at = 1.05
        source.tick(self.execution, sample, 1.07, 10.07)
        self.assertEqual(source.pending.observed, 1.05)
        self.assertEqual(source.pending.result_until, 1.05 + .06)
        self.assertEqual(source.pending.command_until, 1.05 + .08)
        source.reference = lambda: travelling
        source.tick(self.execution, sample, 1.08, 10.08)
        self.assertEqual(source.applied_reference, (1.01, 1.08))

        sample.stamp = sample.measured_at = 1.12
        source.tick(self.execution, sample, 1.13, 10.13)
        source.reference = lambda: hold
        source.tick(self.execution, sample, 1.14, 10.14)
        self.assertEqual(source.applied_reference, (1.075, 1.14))
        self.assertEqual(len(self.sent), 2)

        sample.stamp = sample.measured_at = 1.16
        source.tick(self.execution, sample, 1.17, 10.17)
        self.execution.end()
        self.execution.begin('mpc', rt.reference, 1.17, 10.17)
        source.tick(self.execution, sample, 1.18, 10.18)
        self.assertEqual(len(self.sent), 2)

        sample.measured_at, sample.stamp = 1.171, 1.281
        source.tick(self.execution, sample, 1.282, 10.282)
        self.assertIsNone(source.pending)
        self.assertEqual(len(self.sent), 2)

    def test_mpc_solve_arrival_and_control_poll_have_distinct_deadlines(self):
        source = Dexbot2Mpc.__new__(Dexbot2Mpc)
        source.reference = source.tracer = source.compliance = source.pending = None
        source.names = source.command_joints = self.execution.arm_names
        source.solve_joints = set(source.names)
        source.context, source.unsent = {}, b''
        source._write_request = lambda now: setattr(source, 'unsent', b'')
        source._read = lambda: ['input', *(['0'] * (9 + len(source.names)))]
        positions = self.capture(1., .1).positions
        sample = SimpleNamespace(measured_at=1.01, positions=positions)
        for offset, poll_age, accepted in ((.03, .05, True), (.030001, .05, False), (.02, .06, False)):
            with self.subTest(reply=offset, poll=poll_age):
                self.execution.end()
                self.execution.begin('mpc', positions, 1., 10.)
                source.last_requested = 0.
                self.sent.clear()
                with patch('dexbot2_hardware.sources.time.monotonic', return_value=10.01):
                    source.tick(self.execution, sample, 1.01, 10.01)
                source.reply_received = 10.01 + offset
                source.tick(self.execution, sample, sample.measured_at + poll_age, 10.01 + poll_age)
                self.assertEqual(len(self.sent), int(accepted))

    def test_mpc_pipe_captures_arrival_before_control_poll(self):
        source = Dexbot2Mpc(['cat'], ('joint',), ('joint',))
        self.addCleanup(source.close)
        os.write(source.process.stdin.fileno(), b'ready joint\n')
        source.next_reply.result(timeout=2.)
        self.assertTrue(source.ready())
        os.write(source.process.stdin.fileno(), b'input 0\n')
        received, _ = source.next_reply.result(timeout=2.)
        self.assertEqual(source._read(), ['input', '0'])
        self.assertEqual(source.reply_received, received)

    def test_rt_acknowledges_previous_write_with_newer_sample_pending(self):
        observer = Dexbot2RtObserver(self.device)
        q = ','.join(['0'] * 48)
        arm = ','.join(['0'] * 14)

        def report(accepted, upstream, stamp, *, writer=1, enabled=1):
            wall_ns = 1_000_000_000 + stamp
            message = STATUS.replace('accepted=2 upstream_sample=2',
                                     f'accepted={accepted} upstream_sample={upstream}')
            message = message.replace('write_enable=1', f'write_enable={enabled}')
            observer.observe(f'{message} arm_observation=1 rt_session=1 writer={writer} '
                             f'rt_ns={stamp} bridge_ns={wall_ns} rt_age_ns=1000 '
                             f'upstream_stamp_ns={stamp} arm_csp_mask=16383 hand_pose=1 '
                             f'q48={q} csp_reference={arm}', wall_ns, wall_ns * 1e-9)
            return observer.sample

        self.assertFalse(report(4, 5, 500).acknowledges(500))
        pending = report(5, 6, 600)
        self.assertTrue(pending.acknowledges(500))
        self.assertFalse(pending.acknowledges(600))
        skipped = report(7, 8, 800)
        self.assertTrue(skipped.acknowledges(600))
        self.assertFalse(skipped.acknowledges(800))
        caught_up = report(9, 9, 900)
        self.assertTrue(caught_up.acknowledges(900))
        self.assertFalse(report(9, 10, 1000, writer=2).acknowledges(900))
        self.assertTrue(report(10, 11, 1100, writer=2).acknowledges(1000))
        self.assertFalse(report(0, 11, 1200, writer=2, enabled=0).acknowledges(1000))

    def base_ack_outlet(self, now):
        mark = 1_000_000_000
        motion = SimpleNamespace(lease_id='active', epoch=5, base_velocity=(.02, 0.))
        sample = SimpleNamespace(
            accepted_stamp_ns=mark, identity=(1, 2), positions={'j': 0.},
            status=SimpleNamespace(state=3, write_enable=True))
        sample.acknowledges = lambda stamp: sample.accepted_stamp_ns >= stamp
        engine = SimpleNamespace(lease_id=motion.lease_id, epoch=motion.epoch, expires=2., active=motion,
                                 applied=None)
        engine.stream_state = engine
        engine.check_lease = lambda *args: StreamingExecutor.check_lease(engine, *args)
        outlet = SimpleNamespace(
            observer=SimpleNamespace(observe=Mock(), sample=sample),
            get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=round(now * 1e9))),
            _now=lambda: now, _abort=Mock(), rt_ack_timeout=.1,
            real_session=SimpleNamespace(phase='active', ACTIVE=3, identity=(1, 2), _check_csp=Mock()),
            engine=engine, base=SimpleNamespace(latest=Mock(return_value=True), command=Mock(), pub=Mock()),
            pending_base=(mark, motion, 1.02824), base_ack_stamp_ns=0, pending_joint_receipt=None,
            _rt_receipt=Mock())
        outlet._require_rt_ack = lambda *args: Dexbot2Real._require_rt_ack(outlet, *args)
        return outlet, mark

    def test_rt_ack_is_consumed_between_control_ticks(self):
        outlet, mark = self.base_ack_outlet(1.02171)
        status = SimpleNamespace(data='matched RT report')
        Dexbot2Real._observe_status(outlet, status)
        Dexbot2Real._observe_status(outlet, status)
        Dexbot2Real._watch_base_ack(outlet, outlet.observer.sample, 1.03816)
        outlet.base.command.assert_called_once_with((.02, 0.))
        outlet.base.pub.publish.assert_called_once_with(outlet.base.command.return_value)
        self.assertEqual(outlet.base_ack_stamp_ns, mark)
        self.assertIs(outlet.engine.applied, outlet.engine.active)
        outlet._rt_receipt.assert_called_once_with(outlet.engine.active, 1.02171)
        self.assertIsNone(outlet.pending_base)
        outlet._abort.assert_not_called()

    def test_superseded_motion_cannot_publish_base_in_the_same_lease(self):
        outlet, _ = self.base_ack_outlet(1.02171)
        original = outlet.engine.active
        outlet.engine.active = SimpleNamespace(lease_id=original.lease_id, epoch=original.epoch,
                                               base_velocity=(0., 0.))
        Dexbot2Real._observe_status(outlet, SimpleNamespace(data='late receipt of original frame'))
        outlet.base.pub.publish.assert_not_called()
        outlet._rt_receipt.assert_not_called()
        self.assertIsNone(outlet.engine.applied)
        self.assertIsNone(outlet.pending_base)
        outlet._abort.assert_not_called()

    def test_base_deadline_is_checked_after_preparing_the_device_command(self):
        outlet, _ = self.base_ack_outlet(1.02171)
        outlet._now = Mock(side_effect=(1.02171, 1.02824))
        Dexbot2Real._observe_status(outlet, SimpleNamespace(data='matched RT report'))
        outlet.base.command.assert_called_once()
        outlet.base.pub.publish.assert_not_called()
        outlet._abort.assert_called_once_with('DEXBOT2_RT_ACCEPTANCE_TIMEOUT')

    def test_local_source_publishes_the_same_accepted_motion_as_the_engine(self):
        from bindu_runtime.execution_protocol import decode_motion
        groups = ('left_arm', 'right_arm')
        engine = SimpleNamespace(lease_id='lease', epoch=2, owner='teleop', profile=self.robot.profile,
                                 revision=2, stream_state=SimpleNamespace(groups=groups),
                                 submit=Mock(return_value=(3, 1.0625)))
        outlet = SimpleNamespace(engine=engine, accepted_pub=Mock())
        self.execution.engine = engine
        self.execution.submit_motion = lambda m, now: Dexbot2Real._submit_motion(outlet, m, now)
        positions = dict.fromkeys(self.execution.arm_names, .1)
        session = self.execution.begin('teleop', positions, 1., 10.)
        self.assertTrue(self.execution.submit_teleop(session, positions, 1.0625, 1.125, 1.0625, 10.0625))
        motion, _ = engine.submit.call_args.args
        self.assertEqual(decode_motion(outlet.accepted_pub.publish.call_args.args[0]), motion)

    def test_expired_or_unauthorized_rt_ack_cannot_send_base(self):
        for failure in ('DEXBOT2_RT_ACCEPTANCE_TIMEOUT', 'INVALID_LEASE',
                        'DEXBOT2_TRACER_FEEDBACK_LOST', 'DEXBOT2_RT_CSP_LOST'):
            with self.subTest(failure=failure):
                outlet, _ = self.base_ack_outlet(1.02171)
                if failure == 'DEXBOT2_RT_ACCEPTANCE_TIMEOUT':
                    outlet._now = lambda: 1.02824
                elif failure == 'INVALID_LEASE':
                    outlet.engine.epoch += 1
                elif failure == 'DEXBOT2_TRACER_FEEDBACK_LOST':
                    outlet.base.latest.return_value = None
                else:
                    outlet.real_session._check_csp.side_effect = ValueError(failure)
                Dexbot2Real._observe_status(outlet, SimpleNamespace(data='matched RT report'))
                outlet.base.pub.publish.assert_not_called()
                outlet._abort.assert_called_once_with(failure)

    def test_superseded_packet_is_discarded_before_rt_ack(self):
        outlet, _ = self.base_ack_outlet(1.02171)
        outlet.observer.sample.accepted_stamp_ns = 0
        previous = outlet.pending_base[1]
        outlet.engine.stream_state.active = SimpleNamespace(lease_id=previous.lease_id, epoch=previous.epoch,
                                                           base_velocity=(0., 0.))
        Dexbot2Real._observe_status(outlet, SimpleNamespace(data='late acknowledgement for old motion'))
        self.assertIsNone(outlet.pending_base)
        self.assertIsNone(outlet.engine.applied)
        outlet.base.pub.publish.assert_not_called()
        outlet._abort.assert_not_called()

    def test_tracer_needs_a_continuous_can_rest_window(self):
        base = Dexbot2Tracer.__new__(Dexbot2Tracer)
        base.phase, base.timeout, base.stop_timeout, base.pub = 'active', .1, 1., Mock()
        base._zero, base._drop, base.rest_limits = Mock(), Mock(), (.01, .01)
        base.latest = lambda now: SimpleNamespace(can_stamp=now, velocity=(0., 0.))
        base.stop(50., 80.)
        for offset in (.01, .26, .31, .38, .44):
            base.step_stop(50.+offset, 80.+offset)
            self.assertEqual(base.phase, 'stopping')
        base.step_stop(50.47, 80.47)
        self.assertEqual(base.phase, 'stopped')
        rig = SimpleNamespace(real_session=SimpleNamespace(phase='holding'), base=base, _now=lambda:50.48)
        self.assertEqual(Dexbot2Real.stop_status(rig)['base'], 'confirmed')
        base.latest = lambda now: None
        self.assertEqual(Dexbot2Real.stop_status(rig)['base'], 'unknown')
        base.latest = lambda now: SimpleNamespace(can_stamp=now, velocity=(0., 0.))
        self.assertFalse(base.confirmed_rest(51.))
        base._observe_rest(51.075, (.02, 0.))  # A nonzero CAN frame between two control ticks.
        for t in (51.08, 51.16, 51.24):
            self.assertFalse(base.confirmed_rest(t))
        self.assertTrue(base.confirmed_rest(51.29))

    def test_releasing_an_idle_lease_in_confirmed_hold_awaits_only_rt_disarm(self):
        session = Mock(phase='holding', hand_pending=False)
        engine = SimpleNamespace(stopping=None, lease_id='', halt=Mock())
        rig = SimpleNamespace(engine=engine, real_session=session, observer=Mock(), _now=lambda:3.,
                              base=None)
        Dexbot2Real._request_source(rig, 'release')
        engine.halt.assert_not_called()
        session.request_stop.assert_called_once()

        def releasing():
            session = Dexbot2RealSession(self.robot.profile, self.device, [300.] * 14, Mock(), Mock())
            session.identity, session.phase = (1,2), 'holding'
            session.request_stop(SimpleNamespace(rt_ns=10), 3., release=True)
            return session

        session = releasing()
        sample = SimpleNamespace(identity=(1,2), rt_ns=10,
                                 status=SimpleNamespace(state=session.DISARMED, write_enable=False))
        session.step(sample, 3.01)
        self.assertFalse(session.release_confirmed)
        sample.rt_ns, sample.status.write_enable = 11, True
        session.step(sample, 3.02)
        self.assertFalse(session.release_confirmed)
        sample.rt_ns, sample.status.write_enable = 12, False
        session.step(sample, 3.03)
        self.assertEqual((session.phase, session.release_confirmed), ('idle', True))
        session = releasing()
        sample.identity = (1,3)
        session.step(sample, 3.01)
        self.assertEqual((session.phase, session.release_confirmed), ('fault', False))

    def test_release_finishes_owned_stop_before_dropping_rt_authority(self):
        session = Mock(phase='active', right_hand_release=(), release_confirmed=False)
        engine = Mock(lease_id='A', stopping=None, stop_fault='')
        base = Mock(phase='stopping')
        rig = SimpleNamespace(engine=engine, real_session=session, base=base, nominal_base=False,
                              observer=Mock(), _now=lambda:3., requested=None, phase='active',
                              mpc=None, _watch_base_ack=Mock(), release_after_stop=False, reason='')
        Dexbot2Real._request_source(rig, 'release')
        engine.halt.assert_called_once_with(3.)
        self.assertTrue(rig.release_after_stop)
        engine.lease_id, engine.stopping = '', (None, 'CANCELED')
        session.phase = 'holding'
        Dexbot2Real._advance(rig, None, 3.02, 4.02)
        session.request_stop.assert_not_called()
        base.phase, engine.stopping = 'stopped', None
        Dexbot2Real._advance(rig, None, 3.04, 4.04)
        session.request_stop.assert_called_once_with(None, 4.04, release=True)

    def test_idle_tracer_never_signals_physical_rest(self):
        rig = SimpleNamespace(real_session=SimpleNamespace(phase='holding'), base=SimpleNamespace(phase='idle'))
        self.assertEqual(Dexbot2Real.stop_status(rig), {'joints': 'confirmed'})

    def test_motion_deadline_survives_wire_encoding(self):
        from rclpy.serialization import deserialize_message, serialize_message
        from soem_shm_control.msg import RobotCommand

        sender = SimpleNamespace(count_publishers=lambda _:1, command_topic='test',
                                 command_type=RobotCommand, command_pub=Mock(), device=self.device,
                                 last_stamp_ns=0, sent_count=0)
        sender.command_pub.get_subscription_count.return_value = 1
        clock = Mock()
        sender.get_clock = lambda:clock
        clock.now.return_value.nanoseconds = 1_080_000_000
        Dexbot2Node._publish(sender,[0.]*48,valid_until=1.1)
        msg = deserialize_message(serialize_message(sender.command_pub.publish.call_args.args[0]), RobotCommand)
        self.assertEqual(msg.valid_until_ns,1_100_000_000)
        self.assertEqual(msg.header.stamp.nanosec,80_000_000)
        clock.now.return_value.nanoseconds = 1_100_000_000
        with self.assertRaisesRegex(RuntimeError,'COMMAND_EXPIRED'):
            Dexbot2Node._publish(sender,[0.]*48,valid_until=1.1)
        sender.command_pub.publish.assert_called_once()

    def test_missing_rt_ack_still_expires_in_watchdog(self):
        outlet, mark = self.base_ack_outlet(1.02171)
        outlet.observer.sample.accepted_stamp_ns = mark - 1
        Dexbot2Real._observe_status(outlet, SimpleNamespace(data='older RT report'))
        outlet.base.pub.publish.assert_not_called()
        with self.assertRaisesRegex(ValueError, 'DEXBOT2_RT_ACCEPTANCE_TIMEOUT'):
            Dexbot2Real._watch_base_ack(outlet, outlet.observer.sample, 1.02824)

    def test_combined_publish_requires_remaining_ack_budget(self):
        outlet, _ = self.base_ack_outlet(1.02171)
        outlet.pending_base = None
        outlet.robot = self.robot
        outlet.engine.stream_state = SimpleNamespace(active=SimpleNamespace(stamp=.93171, valid_for=.1))
        outlet._publish_target = Mock()
        outlet.engine.halt = Mock()
        self.assertIs(Dexbot2Real.write_combined(outlet, {'j': 0.}, (.02, 0.)), False)
        outlet._publish_target.assert_not_called()
        outlet.base.pub.publish.assert_not_called()
        outlet.engine.halt.assert_called_once_with(1.02171, 'DEXBOT2_RT_ACCEPTANCE_BUDGET')

    def test_mpc_startup_hold_neither_integrates_nor_advances_the_arm_target(self):
        positions = self.capture(1., .1).positions
        session = self.execution.begin('mpc', positions, 1., 10.)
        self.execution.limit_mpc_position = Mock(side_effect=AssertionError('hold is already frozen'))
        with patch.object(self.execution, '_submit', return_value=True) as submit:
            self.assertTrue(self.execution.submit_mpc(session, {}, 1.02, 1.1, 1.075, 10.075,
                                                      base_velocity=(.02, 0.), hold=True))
        submit.assert_called_once_with(self.execution.reference, 1.02, 1.1, 1.075, 10.075, (0., 0.))

    def test_expiry_cannot_create_a_second_packet(self):
        mpc = self.execution.begin('mpc', self.capture(1., .1).positions, 1., 10.)
        speeds = dict.fromkeys(self.execution.arm_names, .1)
        self.assertTrue(self.execution.submit_mpc(mpc, speeds, 1.01, 1.1, 1.02, 10.02))
        self.assertFalse(self.execution.submit_mpc(mpc, speeds, 1.03, 1.04, 1.05, 10.05))
        self.assertTrue(self.execution.expired(10.13))
        self.assertFalse(self.execution.submit_mpc(mpc, speeds, 1.08, 1.2, 1.13, 10.13))
        self.assertEqual(len(self.sent), 1)

    def test_prepare_rejects_any_out_of_range_wire_group(self):
        session = Dexbot2RealSession(self.robot.profile, self.device, [300.] * 14, Mock(), Mock())
        status = Dexbot2Status(1, 0, 0, 0, 0, 0, True, True)
        measured = dict.fromkeys(self.device.mapping.channels, 0.)
        measured['tihu_t1'] = math.radians(-140.)
        measured['tihu_t2'] = math.radians(70.)
        for channel, degrees, code in (
                ('arm_r_joint_7', 125., 'FIRST_FRAME_LIMIT'),
                ('tihu_t1', -140.01, 'FIRST_FRAME_LIMIT'),
                ('tihu_t2', 70.01, 'FIRST_FRAME_LIMIT'),
                ('tihu_t4', 30.01, 'FIRST_FRAME_LIMIT'),
                ('left_thumb_pitch', 81., 'HAND_CAPTURE_LIMIT'),
                ('right_little_yaw', 21., 'HAND_CAPTURE_LIMIT')):
            with self.subTest(channel=channel):
                raw = {**measured, channel: math.radians(degrees)}
                sample = SimpleNamespace(status=status, measured=raw, positions=self.device.model_positions(raw),
                                         hand_pose=True, drive_csp_kp=(0.,) * 14, identity=(1, 1))
                with self.assertRaisesRegex(ValueError, code + ':' + channel):
                    session.prepare(sample, 1.)
                self.assertEqual(session.phase, 'idle')
        sample.measured = measured
        sample.positions = self.device.model_positions(measured)
        session.prepare(sample, 1.)
        self.assertEqual(session.phase, 'waiting_local_arm')

    def test_combined_mpc_rejects_joint_limit_before_submission(self):
        positions = dict(self.capture(1., .1).positions)
        joint = 'left_joint1'
        positions[joint] = self.robot.profile.limits[joint][1] - .001
        mpc = self.execution.begin('mpc', positions, 1., 10.)
        speeds = dict.fromkeys(self.execution.arm_names, 0.)
        speeds[joint] = .2
        with self.assertRaisesRegex(ValueError, 'DEXBOT2_MPC_JOINT_LIMIT:' + joint):
            self.execution.submit_mpc(mpc, speeds, 1.02, 1.1, 1.02, 10.02, base_velocity=(.05, 0.))
        self.assertEqual(self.sent, [])

    def test_rt_age_budget_includes_time_already_spent_in_transit(self):
        observer = Dexbot2RtObserver(self.device)
        q = ','.join(['0'] * 48)
        arm = ','.join(['0'] * 14)
        report = STATUS.replace('state=3', 'state=1').replace('write_enable=1', 'write_enable=0')
        observer.observe(f'{report} arm_observation=1 rt_session=1 writer=1 rt_ns=1000 '
                         f'bridge_ns=1000000000 rt_age_ns=30000000 upstream_stamp_ns=0 '
                         f'arm_csp_mask=16383 hand_pose=1 drive_csp_kp={arm} q48={q} csp_reference={arm}',
                         1_150_000_000, 10.)
        self.assertIsNotNone(observer.latest(10.019))
        expired = observer.latest(10.021)
        self.assertIsNone(expired)
        session = Dexbot2RealSession(self.robot.profile, self.device, [300.] * 14, Mock(), Mock())
        with self.assertRaisesRegex(ValueError, 'DEXBOT2_PREPARE_REQUIRES_CLEAN_DISARMED_RT'):
            session.prepare(expired, 10.021)

    def test_fixed_mpc_folds_frozen_waist_and_warms_model_once(self):
        import numpy as np
        import pinocchio as pin

        measured = dict.fromkeys(self.robot.profile.limits, 0.)
        held = {**measured, 'datui_joint': -.04, 'xiaotui_joint': .02, 'qugan_joint': .025}
        cache = Dexbot2Mpc.warm_model(self.robot.urdf)
        with patch.object(Dexbot2Mpc, '__init__', return_value=None) as start, patch.object(
                Dexbot2Mpc, 'warm_model', side_effect=AssertionError('parsed twice')):
            source = Dexbot2Mpc.from_measured('bridge', 'task', self.robot, measured, (0., 0., 0.),
                                             anchor_positions=held, model_cache=cache)
            try:
                original = cache[0].getroot()
                folded = ET.parse(start.call_args.args[0][2]).getroot()
                for name in ('datui_joint', 'xiaotui_joint', 'qugan_joint'):
                    before = original.find(f"joint[@name='{name}']")
                    after = folded.find(f"joint[@name='{name}']")
                    axis = np.fromstring(before.find('axis').get('xyz'), sep=' ')
                    rpy = lambda joint: np.fromstring(joint.find('origin').get('rpy'), sep=' ')
                    expected = pin.rpy.rpyToMatrix(rpy(before)) @ pin.exp3(axis * held[name] / np.linalg.norm(axis))
                    np.testing.assert_allclose(pin.rpy.rpyToMatrix(rpy(after)), expected, atol=1e-12)
            finally:
                source.workdir.cleanup()

    def test_shutdown_closes_the_upper_publisher_even_when_base_cleanup_fails(self):
        node = object.__new__(Dexbot2Real)
        node._now = lambda: 1.
        node.engine = Mock()
        node.base = Mock()
        node.base.close.side_effect = OSError('Tracer close failed')
        node._drop_publisher = Mock()
        node.get_logger = Mock()
        with patch.object(Dexbot2Node, 'destroy_node', return_value=True):
            self.assertTrue(node.destroy_node())
        node.engine.halt.assert_called_once_with(1.)
        node._drop_publisher.assert_called_once()
        node.base.close.assert_called_once()

    def test_tracer_exit_repeats_zero_after_a_transient_send_error(self):
        tracer = object.__new__(Dexbot2Tracer)
        tracer.node = SimpleNamespace(context=SimpleNamespace(ok=lambda: True),
                                      robot=self.robot, get_logger=Mock())
        tracer.pub = Mock()
        tracer.phase = 'active'
        tracer.feedback = Mock()
        tracer._drop = Mock()
        tracer.pub.publish.side_effect = [OSError('one dropped zero'), None, None, None]
        with patch('dexbot2_hardware.tracer.time.monotonic', side_effect=[0., .05, .1, .15]), patch(
                'dexbot2_hardware.tracer.time.sleep'):
            tracer.close()
        self.assertEqual(tracer.pub.publish.call_count, 3)
        for call in tracer.pub.publish.call_args_list:
            self.assertEqual((call.args[0].linear.x, call.args[0].angular.z), (0., 0.))
        self.assertEqual(tracer.phase, 'unconfirmed')
        tracer._drop.assert_called_once()
        tracer.feedback.close.assert_called_once()

    def test_source_readiness_timeout_revokes_and_requests_rt_release(self):
        session = SimpleNamespace(phase='holding', step=Mock(), requested_release=False)
        engine = SimpleNamespace(lease_id='source', stream_state=SimpleNamespace(expires=12.),
                                 halt=Mock(), renew=Mock())
        rig = SimpleNamespace(nominal_base=False, base=None, real_session=session, engine=engine,
                              phase='holding', reason='', requested='mpc', ready_deadline=100.)
        Dexbot2Real._advance(rig, None, 11., 100.)
        self.assertTrue(session.requested_release)
        engine.halt.assert_called_once_with(11., 'DEXBOT2_SOURCE_READY_TIMEOUT')
        engine.renew.assert_not_called()

    def test_local_source_renews_after_one_tenth_of_lease(self):
        profile = self.robot.profile
        state = SimpleNamespace(expires=12.)
        engine = SimpleNamespace(profile=profile, lease_id='source', epoch=1, stream_state=state,
                                 tick=Mock(), renew=Mock())
        rig = SimpleNamespace(nominal_base=False, base=None, real_session=SimpleNamespace(phase='holding', step=Mock()),
                              phase='holding', engine=engine, requested='mpc', ready_deadline=15.,
                              _ready=Mock(return_value=False), release_after_stop=False, _watch_base_ack=Mock())
        Dexbot2Real._advance(rig, None, 10.18, 10.18)
        engine.renew.assert_not_called()
        Dexbot2Real._advance(rig, None, 10.21, 10.21)
        engine.renew.assert_called_once_with('source', 1, 10.21)

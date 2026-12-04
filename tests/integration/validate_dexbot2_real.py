"""Exercise the Orin real protocol against the vendor's no-hardware CSP fixture."""
import argparse
from copy import deepcopy
import json
import math
import os
from pathlib import Path
import signal
import socket
import struct
import time

import rclpy
from geometry_msgs.msg import Transform, Twist, Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint, MultiDOFJointTrajectory, MultiDOFJointTrajectoryPoint

from bindu_interfaces.msg import MotionCommand, VRInput
from bindu_interfaces.srv import GripperControl, Lease, SubmitMotion
from soem_shm_control.msg import RobotCommand, RobotFeedback


class Probe(Node):
    topic = '/robot/joint_position_command'

    def __init__(self, right_arm_pdo=False, online_reference=False, compliance=False, tracer=False, waist=False,
                 nominal_base=False):
        super().__init__('dexbot2_csp_graph_probe')
        self.state, self.packets, self.positions = {}, [], []
        self.mode_seen = []
        self.reasons = set()
        self.first_csp = None
        self.hand_packets = []
        self.pdo = []
        self.online_reference = online_reference or compliance or tracer
        self.tracer = tracer
        self.waist = waist
        self.nominal_base = nominal_base
        if tracer:
            self.odom_pub = self.create_publisher(Odometry, '/odom', 5)
            self.create_subscription(Twist, '/cmd_vel', self.on_base_command, 5)
            self.socket = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM | socket.SOCK_NONBLOCK)
            self.base_pose = [1., -.3, math.pi - .004 if nominal_base else .35]
            self.base_commands = []
            self.base_tick = time.monotonic()
            self.can_feedback = True
        self.compliance = compliance
        self.offsets = []
        if compliance:
            self.create_subscription(Vector3Stamped, '/dexbot2_real/compliance_offset',
                                     lambda msg: self.offsets.append(msg.vector), qos_profile_sensor_data)
        self.reference = None
        self.fixed_reference = None
        self.next_reference_at = 0.
        self.wrist_model = None
        if self.online_reference:
            self.reference_pub = self.create_publisher(MultiDOFJointTrajectory, 'mpc/reference', 1)
        if right_arm_pdo:
            from soem_shm_control.msg import RightArmPdo

            self.create_subscription(RightArmPdo, '/robot/right_arm_pdo',
                                     self.pdo.append, qos_profile_sensor_data)
        self.feed = True
        self.engage = None
        self.seq = 0
        self.motion_client = None
        self.hand_grant = self.hand_client = None
        self.hand_renew_after = 0.
        self.vr = self.create_publisher(VRInput, 'teleop/vr/input', 5)
        self.create_subscription(String, '/dexbot2_real/state', self.on_state,
                                 QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(RobotFeedback, '/robot/feedback',
                                 lambda msg: self.positions.append(list(msg.joints.position)) if msg.joints.name else None,
                                 qos_profile_sensor_data)
        self.create_subscription(RobotCommand, self.topic, self.on_command, qos_profile_sensor_data)
        self.create_timer(.02, self.emit)

    def on_command(self, msg):
        self.packets.append((msg.arm_mode, list(msg.position)))
        self.hand_packets.append((list(msg.hand_action), list(msg.position[33:])))
        if self.first_csp is None and msg.arm_mode == RobotCommand.DRIVE_CSP:
            self.first_csp = time.monotonic()

    def on_state(self, msg):
        self.state = json.loads(msg.data)
        self.reasons.add(self.state['reason'])
        key = self.state['phase'], self.state['requested'], self.state['epoch']
        if not self.mode_seen or self.mode_seen[-1] != key:
            self.mode_seen.append(key)

    def on_base_command(self, cmd):
        self.base_commands.append((time.monotonic(), cmd.linear.x, cmd.angular.z))

    def emit_base(self, now):
        dt = now - self.base_tick
        self.base_tick = now
        last = self.base_commands[-1] if self.base_commands else (0., 0., 0.)
        v, w = last[1:] if now - last[0] < .5 else (0., 0.)
        x, y, yaw = self.base_pose
        self.base_pose = [x + v*math.cos(yaw)*dt, y + v*math.sin(yaw)*dt, yaw + w*dt]
        msg = Odometry()
        msg.header.frame_id, msg.child_frame_id = 'odom', 'base_link'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = self.base_pose[:2]
        msg.pose.pose.orientation.z = math.sin(self.base_pose[2] / 2)
        msg.pose.pose.orientation.w = math.cos(self.base_pose[2] / 2)
        msg.twist.twist.linear.x, msg.twist.twist.angular.z = v, w
        self.odom_pub.publish(msg)
        if self.can_feedback:
            data = struct.pack('>hh4x', round(v*1000), round(w*1000))
            try:
                self.socket.sendto(struct.pack('=IB3x8s', 0x221, 8, data), os.environ['DEXBOT2_FIXTURE_CAN'])
            except (BlockingIOError, FileNotFoundError):
                pass

    def emit(self):
        now = time.monotonic()
        if self.hand_grant is not None and now >= self.hand_renew_after:
            grant = self.hand_grant
            self.hand_client.call_async(Lease.Request(operation='renew', lease_id=grant.lease_id, epoch=grant.epoch))
            self.hand_renew_after = now + .5
        if self.tracer:
            self.emit_base(now)
        if now >= self.next_reference_at:
            if self.reference is not None:
                self.reference.header.stamp = self.get_clock().now().to_msg()
                if self.compliance:
                    for point in self.reference.points:
                        point.transforms[0].translation.x += .001
                self.reference_pub.publish(self.reference)
            if self.fixed_reference is not None:
                self.fixed_reference.header.stamp = self.get_clock().now().to_msg()
                self.fixed_reference_pub.publish(self.fixed_reference)
            self.next_reference_at = now + .10
        if not self.feed:
            return
        self.seq += 1
        for side in ('left', 'right'):
            grip = side == 'left' and self.engage is not None and now >= self.engage
            x = min(.008, .012 * max(0., now-self.engage-1.05)) if grip else 0.
            pose = [1., 0., 0., x, 0., 1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1.]
            self.vr.publish(VRInput(stamp=self.get_clock().now().to_msg(), source_id='csp-fixture',
                                   seq=self.seq, runtime_mode='real', side=side, pose=pose,
                                   grip=float(grip), valid=True))

    def until(self, predicate, timeout, label):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.018)
            if predicate():
                print(label, self.state, flush=True)
                return
        raise AssertionError((label, self.state, len(self.packets), self.mode_seen))

    def request(self, name, *, success=True):
        client = self.create_client(Trigger, '/dexbot2_real/'+name)
        assert client.wait_for_service(timeout_sec=3.), name
        future = client.call_async(Trigger.Request())
        self.until(future.done, 3., name)
        result = future.result()
        assert result.success == success, (name, result.message)
        self.destroy_client(client)

    def open_right_hand(self, grant=None, *, epoch=None, stamp=None):
        client = self.create_client(GripperControl, '/dexbot2_real/open_right_hand')
        assert client.wait_for_service(timeout_sec=3.)
        request = GripperControl.Request(
            operation='open', side='right', lease_id=grant.lease_id if grant else '',
            epoch=(grant.epoch if grant else self.state['epoch']) if epoch is None else epoch,
            stamp=self.get_clock().now().to_msg() if stamp is None else stamp, valid_for=.4)
        future = client.call_async(request)
        self.until(future.done, 3., 'right hand request')
        self.destroy_client(client)
        return future.result()

    def lease(self, operation, *, owner='', grant=None, resources=()):
        client = self.create_client(Lease, 'execution/lease')
        assert client.wait_for_service(timeout_sec=3.)
        result = client.call_async(Lease.Request(operation=operation, owner=owner, resources=list(resources),
                                                lease_id=grant.lease_id if grant else '', epoch=grant.epoch if grant else 0))
        self.until(result.done, 3., 'lease ' + operation)
        self.destroy_client(client)
        return result.result()

    def stop_source(self):
        self.request('cancel')
        self.until(lambda: self.at('holding') and not self.state['lease_active'] and
                   self.state['stop'].get('base', 'confirmed') == 'confirmed', 6., 'old lease stopped')

    def send_motion(self, grant, name, positions, *, source_stamp=None, velocity=None,
                    mode='joint_target', points=(), revision=0):
        if self.motion_client is None:
            self.motion_client = self.create_client(SubmitMotion, 'execution/submit')
            assert self.motion_client.wait_for_service(timeout_sec=3.)
        motion = MotionCommand(
            schema_version=2, runtime_mode='real', command_id=name, task_id='fixture',
            profile_hash=grant.profile_hash, lease_id=grant.lease_id, epoch=grant.epoch,
            mode=mode, resource_groups=['left_arm', 'right_arm'],
            stamp=source_stamp or self.get_clock().now().to_msg(), valid_for=.8,
            joint_names=[f'{side}_joint{i}' for side in ('left', 'right') for i in range(1, 8)],
            positions=list(positions), points=list(points), expected_revision=revision)
        if velocity is not None:
            motion.mode = 'whole_body_target'
            motion.resource_groups = ['left_arm', 'right_arm', 'base']
            motion.velocity.linear.x, motion.velocity.angular.z = velocity
        future = self.motion_client.call_async(SubmitMotion.Request(command=motion))
        self.until(future.done, 2., name)
        return future.result()

    def run_vla_formats(self, fixture_pid):
        self.prepare_and_arm(fixture_pid)
        grant = self.lease('acquire', owner='fixture-vla', resources=('left_arm', 'right_arm'))
        assert grant.ok, grant
        self.until(lambda: self.at('active', 'external'), 3., 'joint-only VLA lease')
        target = self.positions[-1][:14]
        seed = target[7]
        target[7] += .004
        single = self.send_motion(grant, 'vla-position', target)
        assert single.accepted, single
        self.until(lambda: self.positions[-1][7] > seed + .002, .65, 'position stream follows target')
        point = JointTrajectoryPoint(positions=list(target), velocities=[0.] * 14)
        point.positions[7] += .005
        point.time_from_start.nanosec = 400_000_000
        finite = self.send_motion(grant, 'vla-timed', (), points=(point,), mode='finite_trajectory')
        assert finite.accepted, finite
        self.until(lambda: self.positions[-1][7] > seed + .008, .65, 'timed joint target')
        held_until = time.monotonic() + .25
        self.until(lambda: time.monotonic() >= held_until, .5, 'finite endpoint holds through RT watchdog window')
        assert self.at('active', 'external') and self.state['write_enable'] == 1
        point.positions[7] += .004
        chunk = self.send_motion(grant, 'vla-chunk', (), points=(point,), mode='joint_reference_segment',
                                 revision=self.state['revision'])
        assert chunk.accepted, chunk
        self.until(lambda: self.positions[-1][7] > seed + .011, .65, 'timed joint reference segment')
        self.request('release')
        self.until(lambda: self.at('idle') and not self.count_publishers(self.topic), 6., 'released')
        print('PASS VLA absolute joint target, finite trajectory and timed segment', flush=True)

    def run_lease_handoff(self, fixture_pid):
        self.until(lambda: len(self.positions) >= 20 and self.at('idle'), 5., 'bridge ready')
        self.prepare_and_arm(fixture_pid)
        clients = [self.create_client(Lease, 'execution/lease') for _ in range(2)]
        for client in clients:
            assert client.wait_for_service(timeout_sec=3.)
        futures = [client.call_async(Lease.Request(operation='acquire', owner=f'client_{i}',
                                                   resources=['left_arm', 'right_arm']))
                   for i, client in enumerate(clients)]
        self.until(lambda: all(f.done() for f in futures), 2., 'two lease requests settled')
        accepted, denied = sorted((f.result() for f in futures), key=lambda reply: not reply.ok)
        assert accepted.ok and denied.code == 'BUSY' and (denied.lease_id, denied.epoch) == ('', 0)
        self.until(lambda: self.at('active', 'external', accepted.epoch), 2., 'remote lease active')
        frozen = self.positions[-1][:14]
        assert self.lease('renew', grant=denied).code == 'INVALID_LEASE'
        assert self.send_motion(denied, 'denied grant', frozen).code == 'INVALID_LEASE'
        source_stamp = self.get_clock().now().to_msg()
        receipt = self.send_motion(accepted, 'current lease', frozen, source_stamp=source_stamp)
        assert receipt.accepted

        os.kill(fixture_pid, signal.SIGUSR2)
        self.until(lambda: min(frozen[i] - self.positions[-1][i] for i in (0, 7)) > .017,
                   2., 'two loaded joints have static tracking error')
        self.stop_source()
        self.request('teleop')
        self.until(lambda: self.at('active', 'teleop'), 6., 'hot PICO started')
        old = self.send_motion(accepted, 'old lease in flight', frozen)
        assert not old.accepted and old.code == 'INVALID_LEASE'
        retry = self.send_motion(accepted, 'current lease', frozen, source_stamp=source_stamp)
        assert retry == receipt
        altered = [frozen[0] + .003, *frozen[1:]]
        conflict = self.send_motion(accepted, 'current lease', altered, source_stamp=source_stamp)
        assert not conflict.accepted and conflict.code == 'COMMAND_ID_PAYLOAD_MISMATCH'
        before = len(self.packets)
        self.until(lambda: len(self.packets) >= before + 5, 2., 'hot PICO neutral commands')
        assert all(max(abs(q[i] - frozen[i]) for i in (0, 7)) < 1e-6
                   for _, q in self.packets[before:])
        assert self.state['rt_state'] == 3 and self.state['write_enable'] == 1

        self.stop_source()
        self.request('mpc')
        self.until(lambda: self.at('active', 'mpc'), 15., 'hot OCS2 started')
        before = len(self.packets)
        self.until(lambda: len(self.packets) > before, 2., 'first OCS2 command')
        assert max(abs(self.packets[before][1][i] - frozen[i]) for i in (0, 7)) < .008
        deadline_start = time.monotonic()
        os.kill(fixture_pid, signal.SIGWINCH)
        self.until(lambda: self.at('idle') and self.state['write_enable'] == 0 and not self.state['lease_active']
                   and self.state['rt_state'] == 1, 5., 'RT stream lost and upstream session closed')
        assert time.monotonic() - deadline_start >= .15
        assert self.state['stop']['joints'] == 'unconfirmed'
        self.until(lambda: min(self.positions[-1][i] - frozen[i] for i in (0, 7)) > .02,
                   2., 'floating arms drifted away from the old setpoint')
        self.until(lambda: self.positions[-1][:14] == self.positions[-10][:14], 2., 'floating drift settled')
        fresh = self.positions[-1][:14]
        before = len(self.packets)
        self.prepare_and_arm(fixture_pid)
        first = next(q for mode, q in self.packets[before:] if mode == RobotCommand.ZERO_FORCE)
        assert max(abs(a - b) for a, b in zip(first[:14], fresh)) < 1e-6
        assert self.state['stop']['joints'] == 'confirmed'
        self.request('release')
        self.until(lambda: self.at('idle') and self.state['write_enable'] == 0, 4., 'fixture released')
        print('PASS single Lease, stale command, loaded hot PICO/MPC and cold reconnect after drift', flush=True)

    def run_prepare_race(self, peer):
        peer_state = {}
        self.create_subscription(String, f'/{peer}/state', lambda msg: peer_state.update(json.loads(msg.data)),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.until(lambda: self.state.get('rt_state') == peer_state.get('rt_state') == 1, 5., 'both see disarmed RT')
        clients = [self.create_client(Trigger, f'/{name}/prepare') for name in ('dexbot2_real', peer)]
        for client in clients:
            assert client.wait_for_service(timeout_sec=3.)
        results = [client.call_async(Trigger.Request()) for client in clients]
        self.until(lambda: all(result.done() for result in results), 3., 'concurrent prepare')
        replies = [result.result() for result in results]
        assert sum(reply.success for reply in replies) == 1, replies
        assert any(reply.message == 'DEXBOT2_EXISTING_COMMAND_PUBLISHER' for reply in replies), replies
        self.until(lambda: self.count_publishers(self.topic) == 1, 3., 'one command outlet')
        print('PASS two Orin processes and one command publisher', flush=True)

    def run_whole_body_fault(self, fixture_pid):
        self.until(lambda: len(self.positions) >= 20 and self.at('idle'), 5., 'bridge ready')
        self.prepare_and_arm(fixture_pid)
        for conflict in (True, False):
            grant = self.lease('acquire', owner='external', resources=('left_arm', 'right_arm', 'base'))
            assert grant.ok, grant.code
            self.until(lambda: self.at('active', 'external'), 3., 'whole body lease ready')
            target = self.positions[-1][:14]
            source_stamp = self.get_clock().now().to_msg()
            assert self.send_motion(grant, 'coupled', target, source_stamp=source_stamp, velocity=(.04, 0.)).accepted
            self.until(lambda: self.base_commands and self.base_commands[-1][1] > 0.
                       and self.state.get('base_rt_accepted_stamp_ns'), .5, 'RT ack before Tracer movement')
            before = time.monotonic()
            if conflict:
                reply = self.send_motion(grant, 'coupled', target, source_stamp=source_stamp, velocity=(.05, 0.))
                assert reply.code == 'COMMAND_ID_PAYLOAD_MISMATCH', reply
            else:
                os.kill(fixture_pid, signal.SIGWINCH)
                reply = self.send_motion(grant, 'coupled-next', target, velocity=(.05, 0.))
                assert reply.accepted, reply
            self.until(lambda: self.base_commands[-1][1:] == (0., 0.) and
                       not self.state['lease_active'], .4, 'paired failure zeros base and revokes')
            assert self.base_commands[-1][0] - before < .25
            if conflict:
                self.until(lambda: self.at('holding') and self.state['base_phase'] == 'stopped',
                           3., 'paired stop confirmed')
        print('PASS paired stop on conflicting payload and missing RT ack', flush=True)

    def run_shutdown(self, fixture_pid, outlet_pid, stop_signal):
        self.prepare_and_arm(fixture_pid)
        grant = self.lease('acquire', owner='external', resources=('left_arm', 'right_arm', 'base'))
        assert grant.ok, grant.code
        self.until(lambda: self.at('active', 'external'), 3., 'whole body lease ready')
        assert self.send_motion(grant, 'coupled', self.positions[-1][:14], velocity=(.04, 0.)).accepted
        self.until(lambda: self.base_commands and self.base_commands[-1][1] > 0., .5, 'Tracer moving')
        first = len(self.base_commands)
        self.can_feedback = False
        os.kill(outlet_pid, stop_signal)
        self.until(lambda: len(self.base_commands) >= first + 3 and not self.count_publishers(self.topic)
                   and not self.count_publishers('/cmd_vel'), 3., 'exit sends repeated zeros and drops both outlets')
        assert all(frame[1:] == (0., 0.) for frame in self.base_commands[first:])
        print(f'PASS {stop_signal.name} zero window and both endpoints removed', flush=True)

    def run_right_hand_release(self, fixture_pid):
        self.until(lambda: self.at('idle') and self.state.get('rt_state') == 1, 5., 'bridge ready')
        self.until(lambda: any(n.node_name == 'soem_shm_bridge' for n in
                               self.get_subscriptions_info_by_topic(self.topic)), 3., 'DDS bridge discovered')
        self.prepare_and_arm(fixture_pid)
        source = 'mpc' if self.tracer else 'teleop'
        self.request(source)
        if self.tracer:
            self.reference = self.measured_reference()
        self.until(lambda: self.at('active', source), 10., 'source owns exit')
        assert not self.open_right_hand().accepted
        if self.tracer:
            self.until(lambda: any((v < -.001 and w > .001) if self.nominal_base else
                                   (abs(v) > .001 or abs(w) > .001) for _, v, w in self.base_commands),
                       4., 'Tracer moved before release')
            self.can_feedback = False
        old_stamp = self.get_clock().now().to_msg()
        self.request('cancel')
        self.until(lambda: self.at('holding') and self.state['requested'] is None, 4., 'hold before opening')
        assert self.open_right_hand(epoch=0).code == 'INVALID_LEASE'
        if self.tracer:
            assert self.state['base_phase'] == 'stopping'
            self.can_feedback = True
            self.until(lambda: self.state['base_phase'] == 'stopped', 3., 'Tracer stop confirmed')
        grant = self.lease('acquire', owner='right_hand')
        assert grant.ok, grant.code
        self.hand_client = self.create_client(Lease, 'execution/lease')
        assert self.hand_client.wait_for_service(timeout_sec=3.)
        self.hand_grant = grant
        assert self.open_right_hand(grant, stamp=old_stamp).code == 'DEXBOT2_RIGHT_HAND_STALE_REQUEST'
        assert self.open_right_hand(grant).accepted
        self.request('teleop', success=False)
        self.until(lambda: self.state['right_hand']['rt_ack'] == [1, 3, 1], 5., 'hand stopping, standby pending')
        assert self.state['right_hand']['outcome'] == 'sent'
        self.until(lambda: self.state['right_hand']['outcome'] == 'reached', 2., 'hand reached in standby')
        assert self.state['right_hand']['rt_ack'] == [1, 4, 1]
        assert self.count_publishers(self.topic) == 1
        latched = [q for action, q in self.hand_packets if action == [0, 1]]
        assert latched and all(q == [.1, .13, -.02] * 5 for q in latched)

        self.hand_grant = None
        assert self.lease('release', grant=grant).ok
        self.until(lambda: self.at('holding') and not self.state['lease_active'], 3., 'hand lease released')
        self.request('teleop')
        self.until(lambda: self.at('active', 'teleop'), 5., 'source resumes after standby')
        assert self.hand_packets[-1] == ([0, 1], [.1, .13, -.02] * 5)
        self.request('cancel')
        self.until(lambda: self.at('holding') and self.state['requested'] is None, 4., 'hold before next action')
        self.hand_grant = self.lease('acquire', owner='right_hand')
        assert self.open_right_hand(self.hand_grant).accepted
        self.until(lambda: self.state['right_hand']['rt_ack'] == [2, 2, 0], 3., 'second action in flight')
        self.request('cancel')
        self.hand_grant = None
        self.until(lambda: self.at('idle') and self.state['reason'] == 'RT_RELEASE_CONFIRMED' and
                   not self.count_publishers(self.topic), 4., 'cancel released RT stream')
        assert self.state['right_hand']['outcome'] == 'interrupted'
        before = len(self.hand_packets)
        self.prepare_and_arm(fixture_pid)
        assert len(self.hand_packets) > before
        assert all(action == [0, 0] for action, _ in self.hand_packets[before:])
        assert self.state['right_hand']['outcome'] is None
        self.request('release')
        self.until(lambda: self.at('idle') and not self.count_publishers(self.topic), 4., 'new stream released')
        print('PASS right hand: terminal standby, cancellation, and no replay across RT sessions', flush=True)

    def run_fixed_mpc(self, fixture_pid):
        self.until(lambda: self.at('idle') and self.state.get('rt_state') == 1, 5., 'bridge ready')
        self.until(lambda: any(node.node_name == 'soem_shm_bridge' for node in
                               self.get_subscriptions_info_by_topic(self.topic)), 3., 'DDS bridge discovered')
        self.prepare_and_arm(fixture_pid)
        self.request('mpc')
        self.reference = self.measured_reference()
        self.until(lambda: self.at('active', 'mpc'), 10., 'mobile MPC running')
        self.fixed_reference_pub = self.create_publisher(MultiDOFJointTrajectory, 'mpc/fixed_reference', 1)
        self.stop_source()
        self.request('mpc_fixed')
        self.until(lambda: self.at('holding', 'mpc_fixed'), 4., 'fixed source awaiting its own reference')
        before = len(self.positions)
        self.until(lambda: len(self.positions) > before + 25, 3., 'old mobile stream cannot start fixed MPC')
        assert self.at('holding', 'mpc_fixed') and not self.count_publishers('/cmd_vel')
        _, pose = self.measured_wrist()
        start = pose.translation.copy()
        body = self.positions[-1][14:18]
        base = tuple(self.base_pose)
        self.fixed_reference = self.measured_reference(fixed=True)
        self.until(lambda: self.at('active', 'mpc_fixed') and self.state.get('mpc_applied_reference'),
                   10., 'fixed MPC applied a fresh wrist reference')
        def wrist_displacement():
            return float(self.measured_wrist()[1].translation[1] - start[1])

        self.until(lambda: wrist_displacement() > .001, 4., 'measured wrist followed fixed reference')
        assert self.positions[-1][14:18] == body and tuple(self.base_pose) == base
        assert not self.count_publishers('/cmd_vel') and self.count_publishers(self.topic) == 1
        self.can_feedback = False
        self.until(lambda: self.at('idle') and 'DEXBOT2_FIXED_BASE_FEEDBACK_LOST' in self.reasons and
                   not self.count_publishers(self.topic) and self.state['rt_state'] == 1,
                   5., 'loss of Tracer observation stops fixed MPC and releases RT')
        print('PASS fixed-base MPC and feedback loss', flush=True)

    def at(self, phase, name=None, epoch=None):
        return (self.state.get('phase') == phase and
                (name is None or self.state.get('requested') == name) and
                (epoch is None or self.state.get('epoch') == epoch))

    def prepare_and_arm(self, fixture_pid):
        self.until(lambda: self.at('idle') and self.state.get('rt_state') == 1, 5., 'disarmed RT observed')
        self.request('prepare')
        self.until(lambda: self.at('waiting_local_arm') and self.count_publishers(self.topic) == 1,
                   3., 'waiting for local arm')
        before = len(self.packets)
        before_positions = len(self.positions)
        self.until(lambda: len(self.positions) >= before_positions + 5, 2., 'feedback before arm')
        assert len(self.packets) == before, 'command was sent before local authorization'
        assert self.state.get('write_enable') == 0, 'previous publisher packet was re-enabled'
        self.first_csp = None
        os.kill(fixture_pid, signal.SIGUSR1)
        self.until(lambda: self.at('holding') and self.state.get('reason') == 'RT_CSP_HOLD_OBSERVED',
                   5., 'CSP hold observed')
        assert self.first_csp is not None and time.monotonic() - self.first_csp >= .55, (
            'Orin entered holding before RT reported applied drive Kp', self.state)
        modes = [mode for mode, _ in self.packets[before:]]
        assert modes and modes[0] == RobotCommand.ZERO_FORCE and RobotCommand.DRIVE_CSP in modes, modes

    def measured_wrist(self):
        import numpy as np
        import pinocchio as pin
        from bindu_contracts.resources import package_share
        from dexbot2_hardware.device import Dexbot2Device
        from bindu_runtime.robot_setup import RobotSetup

        if self.wrist_model is None:
            robot = RobotSetup.load(package_share('dexbot2_hardware') / 'config/robot_wheel_gen2.json')
            device = Dexbot2Device(robot.position_mapping, robot.active_joints)
            self.wrist_model = robot, device, pin.buildModelFromUrdf(str(robot.urdf))
        robot, device, model = self.wrist_model
        q = device.model_positions(dict(zip(device.mapping.channels, self.positions[-1])))
        angles = np.zeros(model.nq)
        for name, angle in q.items():
            angles[model.joints[model.getJointId(name)].idx_q] = angle
        data = model.createData()
        pin.framesForwardKinematics(model, data, angles)
        return robot, data.oMf[model.getFrameId('right_hand')].copy()

    def measured_reference(self, *, fixed=False):
        import numpy as np
        import pinocchio as pin

        robot, pose = self.measured_wrist()
        if self.tracer and not fixed:
            x, y, yaw = self.base_pose
            mount = pin.rpy.rpyToMatrix(np.array([0., 0., yaw + np.pi/2]))
            pose = pin.SE3(mount, np.array([x, y, 0.])) * pose
            xyz = pose.translation if self.nominal_base else pose.translation + [.015, .009, -.004]
        else:
            xyz = pose.translation + [0., .002, -.0035]
        rot = pin.Quaternion(pose.rotation).coeffs()
        target = Transform()
        target.translation.x, target.translation.y, target.translation.z = map(float, xyz)
        target.rotation.x, target.rotation.y, target.rotation.z, target.rotation.w = map(float, rot)
        msg = MultiDOFJointTrajectory()
        msg.header.frame_id = "odom" if self.tracer and not fixed else robot.base_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.joint_names = ['right_hand']
        include_base = self.nominal_base and self.tracer and not fixed
        if include_base:
            msg.joint_names.append('base_link')
        for offset in (0, 250_000_000, 500_000_000):
            point = MultiDOFJointTrajectoryPoint(transforms=[deepcopy(target)])
            if include_base:
                v, w = -.048, .045
                heading = math.remainder(yaw + w * offset*1e-9, math.tau)
                drive = Transform()
                drive.translation.x = x + v/w * (math.sin(heading) - math.sin(yaw))
                drive.translation.y = y - v/w * (math.cos(heading) - math.cos(yaw))
                drive.rotation.z, drive.rotation.w = math.sin(heading/2), math.cos(heading/2)
                speed = Twist()
                speed.linear.x, speed.angular.z = v, w
                point.transforms.append(drive)
                point.velocities = [Twist(), speed]
            point.time_from_start.nanosec = offset
            msg.points.append(point)
        return msg

    def check_right_arm_pdo(self, fixture_pid):
        assert self.pdo, 'no right-arm samples at the Orin DDS subscriber'
        assert any(msg.valid_mask == 0x7e for msg in self.pdo)
        assert any(msg.valid_mask == 0x7f for msg in self.pdo)
        assert list(self.pdo[0].body_position_rad) == [-.2, 0., 0., 0.]
        assert list(self.pdo[0].left_arm_position_rad) == [0.] * 7
        assert list(self.pdo[0].right_hand_position_rad) == [0.] * 15
        os.kill(fixture_pid, signal.SIGUSR2)
        self.until(lambda: all(math.isnan(v) for v in self.pdo[-1].right_hand_position_rad[:3]) and
                   all(v == 0. for v in self.pdo[-1].right_hand_position_rad[3:]), 2., 'held hand stays unavailable')
        assert len({msg.session for msg in self.pdo}) == 1 and self.pdo[0].session
        for a, b in zip(self.pdo, self.pdo[1:]):
            assert a.rt_timestamp_ns < b.rt_timestamp_ns and a.cycle < b.cycle
        for msg in self.pdo:
            assert msg.wkc == msg.expected_wkc == 60 and msg.rt_age_ns < 200_000_000
            for i, (velocity, count) in enumerate(zip(msg.velocity_rad_s, msg.torque_raw)):
                assert abs(velocity - .01 * (i + 1)) < 1e-12
                assert count == -700 + 100 * i + msg.cycle % 20
        assert any(max(map(abs, msg.position_rad)) > .0001 for msg in self.pdo)
        print('PASS right-arm PDO', len(self.pdo), 'samples', flush=True)

    def run(self, fixture_pid):
        self.until(lambda: self.at('idle') and self.state.get('rt_state') == 1, 5., 'ready to prepare')
        self.request('teleop', success=False)
        self.until(lambda: len(self.positions) >= 100, 3., 'DDS feedback established')
        self.prepare_and_arm(fixture_pid)
        self.request('teleop')
        self.until(lambda: self.at('active', 'teleop'), 8., 'teleop owns exit')
        self.engage = time.monotonic() + .25
        self.until(lambda: any(max(map(abs, q[:7])) > 1e-5 for mode, q in self.packets if mode == 2),
                   6., 'teleop changes arm targets')
        self.engage = None

        # A packet captured before selection must have no effect in the new session.
        if self.online_reference:
            stale = self.measured_reference()
            stale.header.frame_id = 'wrong_frame'
        self.stop_source()
        self.request('mpc')
        if self.online_reference:
            self.until(lambda: self.at('holding', 'mpc'), 6., 'holding before online reference')
            self.reference_pub.publish(stale)
            before = len(self.positions)
            self.until(lambda: len(self.positions) > before+15, 2., 'old online reference ignored')
            assert self.at('holding', 'mpc') and self.state['reason'] == 'RT_CSP_HOLD_OBSERVED'
            self.reference = self.measured_reference()
        waist_before = self.positions[-1][14:16]
        self.until(lambda: self.at('active', 'mpc'), 35., 'MPC owns exit')
        assert any(phase == 'stopping' and mode is None for phase, mode, _ in self.mode_seen)
        previous = self.positions[-1][7:14]
        self.until(lambda: max(abs(a-b) for a,b in zip(previous, self.positions[-1][7:14])) > .0001,
                   5., 'MPC changes measured right arm')
        if self.waist:
            self.until(lambda: min(abs(a-b) for a, b in zip(self.positions[-1][14:16], waist_before)) > .00005,
                       3., 'both waist joints move from measured configuration')
        else:
            assert abs(self.positions[-1][14] + .2) < 1e-10
        assert self.count_publishers(self.topic) == 1
        if self.tracer:
            self.until(lambda: any(abs(v) > .001 or abs(w) > .001 for _, v, w in self.base_commands),
                       3., 'MPC sends Tracer velocity')
            assert all(abs(v)+.26*abs(w) <= .1+1e-8 for _, v, w in self.base_commands)
        if self.compliance:
            self.until(lambda: any(offset.y > .0001 for offset in self.offsets), 5., 'bounded load correction')
            assert max(math.hypot(v.x, v.y, v.z) for v in self.offsets) <= .002000001

        self.stop_source()
        self.request('teleop')
        self.until(lambda: self.at('active', 'teleop'), 8., 'teleop regained exit')
        self.reference = None
        if self.waist:
            hold = self.positions[-1][14:16]
            before = len(self.positions)
            self.until(lambda: len(self.positions) >= before+20, 2., 'waist held through teleop handoff')
            assert max(abs(a-b) for a, b in zip(self.positions[-1][14:16], hold)) < .00002
            assert min(abs(a-b) for a, b in zip(self.positions[-1][14:16], waist_before)) > .00005
        if self.tracer:
            assert self.state['base_phase'] == 'stopped'
            assert self.base_commands[-1][1:] == (0., 0.)
            assert not self.count_publishers('/cmd_vel')
        self.request('cancel')
        self.until(lambda: self.at('holding') and self.state.get('requested') is None, 6., 'cancel holds CSP')
        assert self.state.get('rt_state') == 3 and self.count_publishers(self.topic) == 1

        self.request('release')
        self.until(lambda: self.at('idle') and self.state.get('reason') == 'RT_RELEASE_CONFIRMED'
                   and not self.count_publishers(self.topic), 6., 'release acknowledged')
        self.prepare_and_arm(fixture_pid)
        if self.online_reference:
            self.request('mpc')
            self.reference = self.measured_reference()
            self.offsets.clear()
            self.until(lambda: self.at('active', 'mpc'), 35., 'next local RT session with online reference')
            self.active_mobile_sent = self.state['sent']
            if self.compliance:
                self.until(lambda: bool(self.offsets), 2., 'new compliance session')
                assert (self.offsets[0].x, self.offsets[0].y, self.offsets[0].z) == (0., 0., 0.)
                self.until(lambda: any(offset.y > .0001 for offset in self.offsets), 5., 'reacquired load')
                os.kill(fixture_pid, signal.SIGUSR2)
            elif self.tracer:
                self.until(lambda: self.state.get('sent', 0) >= self.active_mobile_sent+3, 2.,
                           'next combined output established')
                self.can_feedback = False
            else:
                self.reference = None
        else:
            self.request('teleop')
            self.until(lambda: self.at('active', 'teleop'), 8., 'next local RT session')
            self.feed = False
        if self.tracer:
            self.until(lambda: self.at('holding') and not self.state['lease_active'] and
                       self.state['stop']['joints'] == 'confirmed', 3.,
                       'CAN loss revokes the lease and confirms held upper body')
            self.until(lambda: self.state['stop']['base'] == 'unconfirmed' and not self.count_publishers('/cmd_vel'),
                       6., 'ROS odometry alone cannot confirm Tracer stop')
            assert self.base_commands[-1][1:] == (0., 0.)
            assert self.state['stop']['joints'] == 'confirmed'
            self.socket.close()
        else:
            self.until(lambda: self.at('idle') and not self.count_publishers(self.topic)
                       and self.state.get('rt_state') == 1, 5., 'source loss stops wire output')
            if self.online_reference:
                reason = ('DEXBOT2_COMPLIANCE_FEEDBACK_LOST' if self.compliance else
                          'DEXBOT2_MPC_REFERENCE_EXPIRED')
                assert reason in self.reasons, self.state
        assert not self.state['lease_active']
        assert all(len(q) == 48 and math.isfinite(q[14]) for _, q in self.packets)
        print('PASS', dict(command_packets=len(self.packets), feedback_samples=len(self.positions),
                           source_epochs=self.state['epoch']), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--fixture-pid', required=True, type=int)
    parser.add_argument('--right-arm-pdo', action='store_true')
    scenario = parser.add_mutually_exclusive_group()
    scenario.add_argument('--right-hand-release', action='store_true')
    scenario.add_argument('--fixed-mpc', action='store_true')
    scenario.add_argument('--lease-handoff', action='store_true')
    scenario.add_argument('--prepare-peer')
    scenario.add_argument('--whole-body-fault', action='store_true')
    scenario.add_argument('--vla-formats', action='store_true')
    scenario.add_argument('--shutdown-outlet', type=int)
    parser.add_argument('--shutdown-signal', choices=('SIGTERM', 'SIGINT'), default='SIGTERM')
    parser.add_argument('--online-reference', action='store_true')
    parser.add_argument('--compliance', action='store_true')
    parser.add_argument('--tracer', action='store_true')
    parser.add_argument('--waist', action='store_true')
    parser.add_argument('--nominal-base', action='store_true')
    args = parser.parse_args()
    name = Path(os.readlink(f'/proc/{args.fixture_pid}/exe')).name
    expected = 'csp_handoff_fixture' if (
        args.lease_handoff or args.prepare_peer or args.whole_body_fault or args.shutdown_outlet or args.vla_formats
    ) else 'dexbot2_csp_fixture'
    if (name != expected or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST' or
            os.environ.get('ROS_DOMAIN_ID', '0') == '0'):
        raise SystemExit('Only run this test with the no-hardware CSP fixture in an isolated ROS domain')
    if args.shutdown_outlet:
        argv = Path(f'/proc/{args.shutdown_outlet}/cmdline').read_bytes().split(b'\0')
        if not any(arg.endswith(b'/tracer_fixture_entry.py') for arg in argv):
            raise SystemExit('Shutdown requires the no-hardware Tracer outlet process')
    rclpy.init()
    probe = Probe(right_arm_pdo=args.right_arm_pdo, online_reference=args.online_reference,
                  compliance=args.compliance, tracer=bool(args.tracer or args.waist or args.fixed_mpc
                                                         or args.whole_body_fault or args.shutdown_outlet),
                  waist=args.waist, nominal_base=args.nominal_base)
    try:
        if args.lease_handoff:
            probe.run_lease_handoff(args.fixture_pid)
        elif args.prepare_peer:
            probe.run_prepare_race(args.prepare_peer)
        elif args.whole_body_fault:
            probe.run_whole_body_fault(args.fixture_pid)
        elif args.vla_formats:
            probe.run_vla_formats(args.fixture_pid)
        elif args.shutdown_outlet:
            probe.run_shutdown(args.fixture_pid, args.shutdown_outlet, getattr(signal, args.shutdown_signal))
        elif args.right_hand_release:
            probe.run_right_hand_release(args.fixture_pid)
        elif args.fixed_mpc:
            probe.run_fixed_mpc(args.fixture_pid)
        else:
            probe.run(args.fixture_pid)
        if args.right_arm_pdo:
            probe.check_right_arm_pdo(args.fixture_pid)
    finally:
        probe.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

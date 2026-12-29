"""Run from V18 with PYTHONPATH=Orin:Orin/entry:Orin/bindu:Orin/input."""
import json
import math
import sys
import unittest
from contextlib import nullcontext
from pathlib import Path
from unittest.mock import Mock, patch
from types import SimpleNamespace as NS

from bindu_teleoperation.independent_session import IndependentArmsSession
from dexbot2_hardware.device import Dexbot2RealSession, Dexbot2RtObserver, receipt_state
from dexbot2_hardware.teleop import Dexbot2BimanualTeleop, StreamProgress, TeleopPathBlocked
from dexbot2_hardware.whole_body import BasePort
from dexbot2_hardware.body_controls import BodyControls
from dexbot2_hardware.position_loop import close_position_loop
from dexbot2_hardware import timing_trace
from base_io import Drive, V18Driver, CAN_MODE
from v18_tracer import TracerConfig

ORIN = Path(__file__).resolve().parents[1] / 'Orin'

# Import production control methods without a ROS node or the native planner.
with patch.dict(sys.modules, {**{n: Mock() for n in (
        'rcl_interfaces.msg', 'rclpy.qos', 'rclpy.signals', 'std_msgs.msg', 'std_srvs.srv',
        'bindu_interfaces.msg', 'bindu_interfaces.srv', 'bindu_runtime.common',
        'bindu_runtime.execution_protocol', 'bindu_runtime.plugins', 'bindu_runtime.robot_setup',
        'bindu_execution.interpolation')},
        'rclpy.node': NS(Node=object), 'bindu_execution.executor': NS(StreamingExecutor=object, Rejected=ValueError)}):
    from dexbot2_hardware.outlet import Dexbot2Real


class TeleopInput(unittest.TestCase):
    def test_pair_skew_and_earlier_deadline(self):
        cfg = json.loads((ORIN/'config/teleop_dexbot2_bimanual.json').read_text())
        session = IndependentArmsSession(cfg, 0, 0.)
        events = StreamProgress(cfg)
        origin = 1798534769.
        def frame(side, seq, offset):
            return NS(stamp=origin+offset, source_id='vr', side=side, seq=seq,
                      valid=True, pose=(1.,0.,0.,0., 0.,1.,0.,0., 0.,0.,1.,0., 0.,0.,0.,1.),
                      grip=0., trigger=0., clutch_seq=0, init=False, stop=False)
        # These exact 50 ms endpoints round apart at field epoch magnitude.
        left, right = frame('left',1,.001), frame('right',1,.051)
        self.assertGreater(right.stamp-left.stamp, .05)
        self.assertTrue(events._observe_pair(left, right, origin+.051, 1., session.ingest))
        self.assertAlmostEqual(events.input_until, 1.45, places=6)
        until = events.input_until
        with self.assertRaisesRegex(ValueError, 'VR_PAIR_SKEW'):
            events._observe_pair(frame('left',2,.1), frame('right',2,.150001),
                                 origin+.150001, 1.1, session.ingest)
        self.assertEqual((events.input_until, session.seq), (until, 1))

    def test_planner_hold_needs_checked_path_and_live_feedback(self):
        source = Dexbot2BimanualTeleop.__new__(Dexbot2BimanualTeleop)
        source.config = dict(input_max_age=.5, feedback_max_age=.2)
        source.events = StreamProgress(source.config)
        source.simulation, source.future = False, None
        source.hold_limits = {'a':(-1.,1.)}
        source.body, source.session = Mock(), NS(stamp=10.)
        source.guard = Mock(names=('a',))
        fb = NS(positions={'a':.09}, reference={'a':.1})
        execution = Mock(reference={'a':.3}, active_epoch=7)
        execution.checked_frame.side_effect = lambda *a, **kw: nullcontext(None)
        args = (execution, fb, 10.1, 1., NS(stamp=10.), NS(stamp=10.05))
        source.guard.admit.return_value = (None, 0., 'blocked')
        with self.assertRaises(TeleopPathBlocked):
            source._checked_rest(*args)
        source.guard.admit.return_value = (fb.reference, 1., '')
        source.events.feedback_until = 0.
        with self.assertRaisesRegex(ValueError, 'OBSERVATION_LOST'):
            source._checked_rest(*args)
        execution.submit_teleop.assert_not_called()
        source.events.feedback_until = math.inf
        source._checked_rest(*args)
        self.assertEqual(execution.submit_teleop.call_args.args[:4], (7, fb.reference, 10.05, 10.5))
        self.assertTrue(source.retry_motion)

    def test_missed_solve_cannot_replay_command_or_hide_bad_data(self):
        source = Dexbot2BimanualTeleop.__new__(Dexbot2BimanualTeleop)
        source.config = dict(input_max_age=.5, feedback_max_age=.2)
        source.events = StreamProgress(source.config)
        source.session = NS(identity=1, grasp_generation=2, stamp=10.)
        left = NS(stamp=10.)
        source.request = (1, 2, 7, {}, 10., (left,left), {})
        execution = Mock(active_epoch=7)
        source.future = Mock()
        source.future.result.side_effect = ValueError('DEXBOT2_TELEOP_QP_NONFINITE')
        self.assertTrue(source._consume(execution, None, 10.1, 1., left))
        self.assertTrue(source.status['motion_limited'])
        source.future = Mock()
        source.future.result.side_effect = ValueError('DEXBOT2_CONTACT_DATA_INVALID')
        with self.assertRaisesRegex(ValueError, 'CONTACT_DATA_INVALID'):
            source._consume(execution, None, 10.1, 1., left)
        execution.submit_teleop.assert_not_called()


class Receipts(unittest.TestCase):
    origin = 1798528429000000000

    def setUp(self):
        self.observer = Dexbot2RtObserver(NS(gate=NS(max_age=.2), mapping=NS(channels=[], transforms={})))

    def receive(self, offset, accepted, upstream, sent, proof):
        ns = self.origin + offset
        stamp = NS(sec=ns//10**9, nanosec=ns%10**9)
        msg = NS(session=1, writer=2, rt_ns=offset, ready=True, alive=True, write_enable=True,
                 arm_mode=2, arm_csp_mask=16383, error=0, hand_reset=True, hand_held_mask=0,
                 state=3, right_hand=(), hand_pose=True, joints=NS(name=[], header=NS(stamp=stamp)),
                 accepted=accepted, upstream_sample=upstream, upstream_stamp_ns=self.origin+sent)
        self.observer.observe(msg, ns, offset/1e9, accepted_ns=proof)
        return self.observer.sample

    def test_recorded_gap(self):
        self.receive(74030000, 593, 596, 73941479, self.origin+38100000)
        with patch.object(timing_trace, 'mark') as mark:
            sample = self.receive(193030000, 605, 606, 192744072, self.origin+181150511)
        self.assertEqual(mark.call_args.args[0], 'rt_receipt_gap')
        self.assertEqual(mark.call_args.kwargs['accepted_ns'], self.origin+181150511)
        now = self.origin+278582300
        self.assertEqual(now-sample.accepted_stamp_ns, 97431789)
        self.assertEqual(receipt_state(sample, (1,2), now, .1), 'ok')
        self.assertEqual(receipt_state(sample, (2,2), now, .1), 'invalid')
        self.assertIs(self.receive(193030000, 605, 606, 192744072, self.origin+190000000), sample)
        self.assertEqual(self.receive(200000000, 605, 607, 199000000, self.origin+190000000).accepted_stamp_ns, 0)

    def test_missing_and_legacy(self):
        self.receive(74030000, 593, 596, 73941479, None)
        late = self.receive(193030000, 605, 606, 192744072, None)
        self.assertEqual(receipt_state(late, (1,2), self.origin+278582300, .1), 'expired')
        unknown = self.receive(200000000, 606, 606, 192744072, 0)
        self.assertEqual(receipt_state(unknown, (1,2), self.origin+200000000, .1), 'unconfirmed')

    def test_deadlines(self):
        s = self.receive(9000000, 1, 1, 0, self.origin)
        for ns, state in ((-1001,'future'), (-1000,'ok'), (100000000,'ok'), (100000001,'late'),
                          (199999999,'late'), (200000000,'expired'), (213000000,'expired')):
            self.assertEqual(receipt_state(s, (1,2), self.origin+ns, .1), state)


class Tracking(unittest.TestCase):
    def setUp(self):
        profile = NS(control_period=.02, groups={'left_arm':['a'], 'right_arm':[]}, feedback_tolerances={})
        device = NS(arm_names={'a'}, waist_names={'b'})
        self.session = Dexbot2RealSession(profile, device, (), None, None)
        self.session.teleop_drive_tracking = True

    @staticmethod
    def frame(ms, arm=0., body=0.):
        return NS(rt_ns=ms*1_000_000, measured_at=ms/1000, positions={'a':0.,'b':0.},
                  reference={'a':math.radians(arm), 'b':math.radians(body)})

    def test_share_only_observation_and_log_once(self):
        s = self.session
        f = self.frame(1, 3., 5.)
        with patch.object(timing_trace,'_enabled',True), patch.object(timing_trace,'mark') as mark:
            for i in range(10):
                s.check_target({'a':i*.001}, f)
            self.assertEqual(mark.call_count,1)
            with self.assertRaises(ValueError):
                s.check_target({'a':math.nan}, f)
            s.check_target({'a':0.,'b':0.}, f)
            self.assertEqual(mark.call_count,2)
            s.reset_tracking()
            s.check_target({'a':0.}, f)
            self.assertEqual(mark.call_count,3)
        s.teleop_drive_tracking = False
        with self.assertRaisesRegex(ValueError, 'TARGET_LEAD'):
            s.check_target({'a':1.}, f)

    def test_finite_lag_only_in_teleop_and_invalid_feedback_still_fails(self):
        s = self.session
        for ms, a, b in [(1,3.01,5.),(20,3.1,5.1),(40,3.2,5.2),(200,4.,6.)]:
            f = self.frame(ms,a,b)
            s.check_target(f.reference, f)
        with self.assertRaisesRegex(ValueError, 'INVALID_DRIVE_FEEDBACK:a'):
            s.check_target({'a':0.}, self.frame(210,math.nan))
        f = self.frame(220)
        f.positions['b'] = math.inf
        with self.assertRaisesRegex(ValueError, 'INVALID_BODY_FEEDBACK:b'):
            s.check_target({'b':0.}, f)


class Velocity(unittest.TestCase):
    def test_no_rest_from_missing_or_nonfinite_feedback(self):
        profile = NS(control_period=.02, groups={'left_arm':['a'], 'right_arm':[]},
                     feedback_tolerances={'joint_velocity':.02,'joint_position':.01})
        session = Dexbot2RealSession(profile, NS(), (), None, None)
        sample = NS(rt_ns=0, positions={'a':0.}, reference={'a':0.}, velocities={})
        for velocity in ({}, {'a':math.nan}, {'a':math.radians(33.11)}):
            sample.velocities = velocity
            self.assertFalse(session._rest(sample))
        sample.velocities = {'a':0.}
        sample.reference['a'] = math.nan
        self.assertFalse(session._rest(sample, {'a':0.}))
        sample.reference['a'] = 0.
        for i in range(3):
            sample.rt_ns += 100_000_000
            self.assertEqual(session._rest(sample, {'a':0.}), i == 2)

    def test_capture_allows_wrist_ripple_but_stop_requires_speed_and_no_drift(self):
        profile = NS(groups={'left_arm':['a'], 'right_arm':[]},
                     feedback_tolerances={'joint_velocity':.005, 'joint_position':.01})
        for target, positions, speed, expected in (
                (None, (0., .0008, 0.), .05, True),
                (None, (0., .002, 0.), 0., False),
                ({'a':0.}, (0., .0008, 0.), .05, False),
                ({'a':0.}, (0., .0005, .00108), 0., False)):
            s = Dexbot2RealSession(profile, NS(), (), None, None)
            for i, pos in enumerate(positions):
                f = NS(rt_ns=i*100_000_000, positions={'a':pos}, reference={'a':0.}, velocities={'a':speed})
                self.assertEqual(s._rest(f, target), i == 2 and expected)
                self.assertFalse(s._rest(f, target))

    def test_csp_ack_once_and_release_from_hold_waits_for_rest(self):
        profile = NS(groups={'left_arm':['a'], 'right_arm':[]}, stop_timeout=5.,
                     feedback_tolerances={'joint_velocity':.005, 'joint_position':.01})
        s = Dexbot2RealSession(profile, NS(arm_names={'a'}, waist_names=set(), context={}), (300,), None, Mock())
        s.hold = s.last_target = {'a':0.}
        s._write = Mock(return_value=2)
        s._enter('enabling_csp', 0., mark=1)
        f = NS(rt_ns=1, identity=s.identity, positions=s.hold, reference=s.hold, velocities={'a':.05},
               status=NS(state=s.ACTIVE, arm_mode=s.CSP, write_enable=True), csp_mask=s.ALL_CSP,
               drive_csp_kp=(300,), acknowledges=lambda stamp: f.accepted >= stamp, accepted=0)
        s.step(f, .01)
        self.assertEqual(s.phase, 'enabling_csp')
        f.accepted = 1
        s.step(f, .02)
        self.assertEqual(s.phase, 'holding')
        s.request_stop(f, .03, release=True)
        f.accepted = 2
        s.step(f, .04)
        s.drop.assert_not_called()
        f.velocities['a'] = 0.
        for i in range(3):
            f.rt_ns += 100_000_000
            s.step(f, .1*(i+1))
            self.assertEqual(s.phase, 'releasing' if i == 2 else 'stopping')
        s.drop.assert_called_once()
        self.assertFalse(s.release_confirmed)

    def test_preflight_requires_velocity_only_for_controlled_groups(self):
        node = NS(teleop=NS(config={'feedback_max_age':.2}, body=True), frames={},
                  device=NS(arm_names={'arm'}, waist_names={'body'}))
        fb = NS(stamp=1., positions={}, arm_profile=None, velocities={'arm':0.})
        self.assertIn('acceleration', Dexbot2Real._preflight(node, 1., fb))
        fb.arm_profile = (.1,.2)
        self.assertIn('velocity for body', Dexbot2Real._preflight(node, 1., fb))
        node.teleop.body = None
        self.assertIn('controller', Dexbot2Real._preflight(node, 1., fb))


class PositionBudget(unittest.TestCase):
    def step(self, last, goal, rt, real, speed=2., accel=4.):
        def arm(x):
            return {'j':math.radians(x)}
        result = close_position_loop([['j']], {'j':(-2.,2.)}, arm(30), arm(last), arm(goal),
                                     arm(rt), arm(real), .02, math.radians(3),
                                     arm_profile=(math.radians(speed), math.radians(accel)))
        return math.degrees(result['j'])

    def test_queue_and_reverse(self):
        q = 0.
        for i in range(200):
            rt = i*.02
            q = self.step(q, q+.6, rt, rt)
            self.assertLessEqual(q-rt,1.+1e-9)
        self.assertLess(self.step(q,q-.6,rt,rt),q)
        self.assertAlmostEqual(self.step(q,q+.6,rt,rt,0,0),rt)
        self.assertAlmostEqual(self.step(0,1,0,0,30,300),.6)

    def test_field_cases(self):
        for goal, rt, actual, v, a, bound in [(23.33,76.20,76.27,2,4,1),
                                             (-36.508,-5.31,-5.188,2,4,1),
                                             (-48.952,-55.205,-56.867,30,300,3)]:
            q = self.step(goal,goal,rt,actual,v,a)
            self.assertLessEqual(abs(q-rt),bound+1e-9)
            self.assertTrue(min(goal,rt) <= q <= max(goal,rt))

    def test_invalid_profile(self):
        with self.assertRaises(ValueError):
            self.step(0,1,0,0,1,0)


class ManualControls(unittest.TestCase):
    def setUp(self):
        self.now = 100.
        clock = patch('time.monotonic', lambda: self.now)
        clock.start()
        self.addCleanup(clock.stop)
        self.out = o = Dexbot2Real.__new__(Dexbot2Real)
        self.port = p = BasePort.__new__(BasePort)
        self.ops = []
        p.link = NS(send=lambda msg:self.ops.append(json.loads(msg)), recv=Mock(side_effect=BlockingIOError))
        p.cli = NS(recv=Mock(side_effect=BlockingIOError))
        p.node, p.owner, p.joined_epoch, p.paused = o, 7, 7, False
        p.stop_state = p.rejoin_after = None
        p.closing, p.request_at = False, 99.
        p.state = dict(phase='armed', at=self.now)
        o.teleop_base, o.control_epoch, o.last_receipt_state = p, 7, 'ok'
        o.get_clock = lambda:NS(now=lambda:NS(nanoseconds=round(self.now*1e9)))
        o.get_logger, o._event_active = Mock(), lambda:True
        o.rt_ack_timeout, o.release_after_stop = .1, False
        o.real_session = NS(identity=(1,2), grippers=None)
        o.engine = NS(lease_id=1, epoch=7, stopping=False)
        self.s = s = NS(identity=(1,2), rt_ns=10, source_stamp_ns=99990000000, measured={},
                        accepted_stamp_ns=99787000000, positions={'x':0},
                        status=NS(state=3, error=0, accepted=605, upstream_sample=606, write_enable=True))
        o.observer = NS(sample=s, latest=lambda mono:s)
        f = NS(stick=(0.,0.), buttons=0)
        o.teleop = NS(body=BodyControls, events=NS(input_until=100.5, feedback_until=100.19, pair=(f,f)))

    def command(self, x=0., stamp=None):
        cmd = (self.now if stamp is None else stamp, (x,0.), (.3,.4))
        self.out.teleop.take_controls = lambda: ('active',cmd)
        self.out._commit_controls(self.now)

    def test_ack_lag_does_not_stop_drive_or_freeze_hand(self):
        hands = self.out.real_session.grippers = Mock()
        for age in (99,100,101,199,200,213):
            self.s.accepted_stamp_ns = round(self.now*1e9)-age*1000000
            self.command(.5)
        self.assertEqual([x[0] for x in self.ops], ['frame']*6)
        self.assertEqual(self.out.last_receipt_state,'expired')
        hands.cancel.assert_not_called()
        self.assertEqual(hands.observe.call_count,6)
        self.assertTrue(all(call.args[-1] is False for call in hands.observe.call_args_list))
        with self.assertRaisesRegex(ValueError,'RT_ACCEPTANCE_LOST'):
            self.out._require_rt_ack(self.s, self.now)

    def test_fresh_feedback_deadline_still_ends_control(self):
        self.command(.5)
        self.now = self.out.teleop.events.feedback_until
        self.command(.5)
        self.assertEqual([x[0] for x in self.ops], ['frame','stop'])
        self.assertEqual(self.out.last_control_exit['reason'],'feedback_expired')

    def test_first_fault_record_survives_repeated_calls(self):
        self.s.status.error=7
        self.out.teleop.last_guard_ms = 24.
        self.command()
        first = self.out.last_control_exit
        self.assertEqual(first['reason'], 'rt_session_invalid')
        self.assertEqual(first['last_guard_ms'], 24.)
        self.now += .01
        self.command()
        self.assertIs(self.out.last_control_exit, first)
        self.assertEqual([x[0] for x in self.ops], ['stop'])

    def test_write_disabled_or_wrong_session(self):
        self.s.status.write_enable = False
        self.command()
        self.s.status.write_enable = True
        self.s.identity = (1,3)
        self.command()
        self.assertIsNone(self.out.control_epoch)
        self.assertEqual([x[0] for x in self.ops], ['stop'])

    def test_rejoin_requires_confirmed_stop_and_new_neutral(self):
        p = self.port
        p.owner, p.stop_state = None, 'stopping'
        self.command()
        state = dict(phase='ready', at=self.now, still=True, ack=p.request_at, rejoin_epoch=7)
        p.link.recv.side_effect = [json.dumps(state).encode(), BlockingIOError()]
        with patch('time.time', return_value=self.now):
            p.poll()
        self.command()  # neutral queued before the confirmation
        self.now += .01
        self.command(.5)
        self.assertFalse(self.ops)
        self.command()
        self.assertEqual([x[0] for x in self.ops], ['arm','frame'])
        self.assertTrue(all(x[3:5]==[0.,0.] for x in self.ops))

    def test_worker_report_gap_stops_then_rejoins_on_new_neutral(self):
        p = self.port
        self.out.teleop.events.feedback_until = self.now + .5
        self.now += .213
        self.command(.6)  # Input arrived before the next poll.
        p.poll()
        self.assertEqual([msg[0] for msg in self.ops], ['stop'])
        self.assertEqual(self.ops[0][1:], [7, 0., 0., 0., self.now, 100.5])
        self.assertEqual((p.owner, p.stop_state, p.closing), (None, 'stopping', False))
        self.now += .02
        def report(ack, still):
            state = dict(phase='ready', at=self.now, ack=ack, still=still, rejoin_epoch=7)
            p.link.recv.side_effect = [json.dumps(state).encode(), BlockingIOError()]
            with patch('time.time', return_value=self.now):
                p.poll()
            self.command()
        report(99., True)
        report(p.request_at, False)
        self.assertEqual(p.stop_state, 'stopping')
        report(p.request_at, True)
        self.assertEqual(p.stop_state, 'confirmed')
        self.now += .01
        self.command(.6)
        self.assertEqual(len(self.ops), 1)
        self.command()
        self.assertEqual([msg[0] for msg in self.ops], ['stop', 'arm', 'frame'])
        self.assertTrue(all(msg[3:5] == [0., 0.] for msg in self.ops))

    def test_worker_link_expiry(self):
        self.now += .201
        self.port.link.close = Mock()
        self.port.poll()
        self.assertEqual(self.port.stop_state, 'stopping')
        self.now = 100.5
        self.port.poll()
        self.assertIsNone(self.port.link)
        self.assertEqual(self.port.stop_state, 'unconfirmed')


class Chassis(unittest.TestCase):
    def setUp(self):
        self.now = 100.
        path = ORIN/'entry/base18/tracer_v102.json'
        cfg = TracerConfig.load(path)
        profile = cfg.load_profile(path)
        # The CAN worker's separate Bindu exposes this property. The archived
        # arm package computes the same predicate only inside Profile.load().
        base_only = not profile.groups and set(profile.capabilities) == {'base_velocity'}
        with patch.object(type(profile), 'base_only', base_only, create=True):
            self.driver = d = V18Driver(cfg, profile, Mock(), lambda:self.now, steady=lambda:self.now)
        d.armed, d.request_stop = True, Mock()
        d.motion = self.now, self.now, (0.,0.)
        d.system = self.now, self.now, (0,CAN_MODE,24.,0)
        self.drive = port = Drive(d, clock=lambda:self.now)
        port.phase, port.epoch = 'armed', 7
        port.last = port.received = self.now
        port.idle_until = self.now+.5

    def test_can_feedback_deadlines_are_independent(self):
        d = self.driver
        d.motion = 99.959,99.959,(0.,0.)
        d.system = 99.799,99.799,(0,CAN_MODE,24.,0)
        self.assertTrue(d.check_can(self.now,self.now))
        self.assertFalse(d.check_can(100.06,100.06))
        with self.assertRaisesRegex(RuntimeError, 'SYSTEM_UNAVAILABLE_OR_STALE'):
            d.check_can(100.25,100.25)

    def test_gap_requires_fresh_neutral_before_direction(self):
        p = self.drive
        self.now += .31
        self.driver.motion = self.now, self.now, (0.,0.)
        p.packet('frame',7,self.now,.6,0.,idle_until=100.49)
        self.assertTrue(p.need_center)
        self.assertEqual(p.target, (0.,0.))
        self.now += .01
        p.packet('frame',7,self.now,0.,0.,idle_until=100.49)
        self.assertFalse(p.need_center)
        self.assertEqual(p.phase, 'armed')
        self.now += .01
        p.packet('frame',7,self.now,.6,0.,idle_until=100.49)
        self.assertGreater(p.target[0],0.)

    def test_velocity_gap_brakes_until_new_stationary_sample(self):
        p, d = self.drive, self.driver
        d._poll, d.transmit = Mock(), Mock()
        p.drive_input = True
        p.target = p.speed = (.1,0.)
        self.now += .11
        p.tick()
        self.assertEqual((p.phase,p.speed,p.need_center), ('drive_wait',(0.,0.),True))
        self.assertIsNotNone(p.rest_after)
        d.request_stop.assert_called_once()
        self.now += .02
        d.motion = self.now, self.now, (0.,0.)
        p.tick()
        self.assertIsNone(p.rest_after)
        self.assertEqual(p.brake_record['confirmed_ms'], 20.)
        self.assertEqual(p.phase, 'drive_wait')

    def test_shorter_shared_deadline_while_paused(self):
        p = self.drive
        p.phase, p.idle_until = 'input_wait', 100.25
        self.now += .258
        self.assertFalse(p.check_input(self.now, self.now))
        self.assertEqual((p.phase,p.rejoin_epoch), ('stopping',7))
        self.assertIn('较早期限',p.reason)
        self.assertIn('258 ms',p.reason)
        # The port can detect the missing report just after the worker
        # has already stopped for the shared deadline.
        p.packet('stop', 7, 0., 0., 0., self.now, 100.5)
        self.assertEqual((p.phase, p.rejoin_epoch, p.ack), ('stopping', 7, self.now))
        self.driver.request_stop.assert_called_once()

    def test_hard_gap_does_not_grant_same_session_rejoin(self):
        p = self.drive
        self.now += .5
        self.assertFalse(p.check_input(self.now, self.now))
        self.assertEqual((p.phase,p.rejoin_epoch), ('stopping',None))
        self.assertIn('达到上限',p.reason)

    def test_report_gap_stop_requires_standstill_and_standby(self):
        p, d = self.drive, self.driver
        d._poll, d._send, d.transmit = Mock(), Mock(), Mock()
        p.target = p.speed = (.1, 0.)
        self.now += .213
        p.packet('stop', 7, 0., 0., 0., self.now, 100.5)
        self.assertEqual((p.phase, p.target, p.speed), ('stopping', (0.,0.), (0.,0.)))
        d.request_stop.assert_called_once()
        self.assertIsNone(p.report()['rejoin_epoch'])
        self.now += .02
        d.motion = self.now, self.now, (0.,0.)
        p.tick()
        self.assertEqual(p.phase, 'standby')
        self.assertIsNone(p.report()['rejoin_epoch'])
        self.now += .02
        d.motion = self.now, self.now, (0.,0.)
        d.system = self.now, self.now, (0,0,24.,0)
        with patch('builtins.print'):
            p.tick()
        self.assertEqual((p.phase, p.report()['rejoin_epoch']), ('ready', 7))

    def test_report_gap_cannot_rejoin_wrong_epoch_or_expired_stop(self):
        for epoch, until in ((8,100.5), (7,100.), (7,0.)):
            p = self.drive
            p.epoch = 7
            p.packet('stop', epoch, 0., 0., 0., self.now, until)
            self.assertIsNone(p.rejoin_epoch)

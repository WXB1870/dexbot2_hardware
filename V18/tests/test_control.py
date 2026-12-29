"""Run from V18 with PYTHONPATH=Orin:Orin/entry:Orin/bindu:Orin/input."""
import json
import math
import sys
import unittest
from unittest.mock import Mock, patch
from types import SimpleNamespace as NS

from dexbot2_hardware.device import Dexbot2RealSession, Dexbot2RtObserver, receipt_state
from dexbot2_hardware.whole_body import BasePort
from dexbot2_hardware.body_controls import BodyControls
from dexbot2_hardware.position_loop import close_position_loop
from dexbot2_hardware import timing_trace
from base_io import Drive

# Import production control methods without a ROS node or the native planner.
with patch.dict(sys.modules, {**{n: Mock() for n in (
        'rcl_interfaces.msg', 'rclpy.qos', 'rclpy.signals', 'std_msgs.msg', 'std_srvs.srv',
        'bindu_interfaces.msg', 'bindu_interfaces.srv', 'bindu_runtime.common',
        'bindu_runtime.execution_protocol', 'bindu_runtime.plugins', 'bindu_runtime.robot_setup',
        'bindu_execution.interpolation')},
        'rclpy.node': NS(Node=object), 'bindu_execution.executor': NS(StreamingExecutor=object, Rejected=ValueError)}):
    from dexbot2_hardware.outlet import Dexbot2Real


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
        with patch.object(s,'_tracking_trip',wraps=s._tracking_trip) as vote, \
                patch.object(timing_trace,'_enabled',True), patch.object(timing_trace,'mark') as mark:
            for i in range(10):
                s.check_target({'a':i*.001}, f)
            self.assertEqual((vote.call_count, mark.call_count), (1,1))
            with self.assertRaises(ValueError):
                s.check_target({'a':math.nan}, f)
            s.check_target({'a':0.,'b':0.}, f)
            self.assertEqual((vote.call_count,mark.call_count), (2,2))
            self.assertEqual(set(s._tracking_runs), {'b'})
            s.reset_tracking()
            s.check_target({'a':0.}, f)
            self.assertEqual(vote.call_count,3)
        s.teleop_drive_tracking = False
        with self.assertRaisesRegex(ValueError, 'TARGET_LEAD'):
            s.check_target({'a':1.}, f)

    def test_tracking_window_reset_and_rises(self):
        s = self.session
        for ms, a in [(1,4.),(30,4.),(40,3.),(50,4.),(60,4.1)]:
            s.check_target({'a':0.}, self.frame(ms,a))
        f = self.frame(70,4.2)
        for _ in range(2):
            with self.assertRaisesRegex(ValueError, 'DRIVE_TRACKING_ERROR:a'):
                s.check_target({'a':0.}, f)
        for ms in (80,119):
            s.check_target({'b':0.}, self.frame(ms,body=5.))
        with self.assertRaisesRegex(ValueError, 'BODY_RT_TO_MEASURED:b'):
            s.check_target({'b':0.}, self.frame(120,body=5.))


class Velocity(unittest.TestCase):
    def test_no_rest_from_missing_or_nonfinite_feedback(self):
        profile = NS(control_period=.02, groups={'left_arm':['a'], 'right_arm':[]},
                     feedback_tolerances={'joint_velocity':.02,'joint_position':.01})
        session = Dexbot2RealSession(profile, NS(), (), None, None)
        sample = NS(rt_ns=0, reference={'a':0.}, velocities={})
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


class BaseRecovery(unittest.TestCase):
    def setUp(self):
        self.now = 100.
        clock = patch('time.monotonic', lambda: self.now)
        clock.start()
        self.addCleanup(clock.stop)
        self.out = o = Dexbot2Real.__new__(Dexbot2Real)
        self.port = p = BasePort.__new__(BasePort)
        self.drive = d = Drive.__new__(Drive)
        self.ops = []
        self.ctl, self.reply = [], []
        def receive(q):
            if not q:
                raise BlockingIOError()
            return q.pop(0)
        def send(payload):
            args = json.loads(payload)
            self.ops.append(args)
            if args[0].endswith('stop'):
                d.packet(*args)
        d.d = NS(rest_state=None, armed=True, fault=None, request_stop=Mock(), now=lambda:self.now,
                 profile=NS(stop_timeout=3.))
        d.phase, d.epoch, d.closing, d.reason = 'armed', 7, False, ''
        d.clock, d.idle_until = lambda:self.now, 100.15
        p.link = NS(send=send, recv=lambda _:receive(self.reply))
        p.cli = NS(recv=lambda _:receive(self.ctl))
        p.node, p.owner, p.joined_epoch, p.paused = o, 7, 7, False
        p.stop_state = p.recovery = None
        p.closing, p.request_at = False, 99.
        p.state = dict(phase='armed', at=self.now)
        o.teleop_base, o.control_epoch, o.last_receipt_state = p, 7, 'ok'
        o.get_clock = lambda:NS(now=lambda:NS(nanoseconds=round(self.now*1e9)))
        o.get_logger, o._now, o._event_active = Mock(), lambda:self.now, lambda:True
        o.rt_ack_timeout, o.release_after_stop = .1, False
        o.real_session = NS(identity=(1,2), grippers=None, drive_gains=(300,)*14, ALL_CSP=16383, CSP=2)
        o.engine = NS(lease_id=1, epoch=7, stopping=False)
        self.s = s = NS(identity=(1,2), rt_ns=10, source_stamp_ns=99990000000, csp_mask=16383,
                        accepted_stamp_ns=99787000000, positions={'x':0}, drive_csp_kp=(300,)*14,
                        status=NS(state=3, arm_mode=2, error=0, accepted=605, upstream_sample=606, write_enable=True))
        o.observer = NS(sample=s, latest=lambda mono:s)
        f = NS(stick=(0.,0.), buttons=0)
        o.teleop = NS(body=BodyControls, events=NS(input_until=102., feedback_until=102., pair=(f,f)))
        self.command()

    def command(self, x=0., stamp=None):
        self.out.teleop.take_controls = lambda: ('active',(self.now if stamp is None else stamp,(x,0.),None))
        self.out._commit_controls(self.now)

    def ready(self, mismatched=False):
        self.now += .05
        self.reply.append(json.dumps(dict(phase='ready', at=self.now, still=True, ack=self.drive.ack,
                                          receipt_stop=0 if mismatched else self.drive.receipt_stop)).encode())
        self.port.poll()

    def fresh(self, x=0.):
        self.now += .01
        self.s.rt_ns += 1
        self.s.status.accepted += 1
        self.s.accepted_stamp_ns = round((self.now-.005)*1e9)
        self.command(x)

    def confirm(self):
        self.now += .01
        self.ctl.append(f'base {round(self.now*1e9)}'.encode())
        self.port.poll()

    def test_one_shot_rejoin(self):
        self.assertEqual(self.drive.phase,'stopping')
        self.assertEqual(self.out.last_control_exit['reason'],'ack_expired')
        self.ready()
        self.fresh()
        for _ in range(5):
            self.command()
        self.assertEqual(self.port.recovery.count,1)
        self.confirm()  # early confirmation cannot arm
        self.fresh()
        self.fresh()
        self.assertEqual(len(self.ops),1)
        self.confirm()
        self.command(stamp=self.now-.01)  # queued neutral
        self.assertEqual(len(self.ops),1)
        self.fresh(.5)  # a deflected stick revokes the confirmation
        self.fresh()
        self.confirm()
        self.fresh()
        self.assertEqual([x[0] for x in self.ops], ['receipt_stop','arm','frame'])
        self.assertTrue(all(x[3:5]==[0.,0.] for x in self.ops))

    def test_fault_during_stop(self):
        self.s.status.error=7
        self.command()
        self.s.status.error=0
        self.ready()
        for _ in range(4): self.fresh()
        self.confirm()
        self.fresh()
        self.assertIsNone(self.port.recovery)
        self.assertEqual(len(self.ops),1)

    def test_first_bad_frame_is_preserved_until_recovery(self):
        self.s.status.error = 7
        self.out.teleop.last_guard_ms = 24.
        self.command()
        first = self.out.last_control_exit
        self.assertEqual(first['reason'], 'ack_invalid')
        self.assertEqual(first['last_guard_ms'], 24.)
        self.now += .01
        self.command()
        self.assertIs(self.out.last_control_exit, first)
        self.s.status.error = 0
        self.fresh()
        self.s.status.error = 7
        self.command()
        self.assertGreater(self.out.last_control_exit['wall_at_ns'], first['wall_at_ns'])

    def test_wrong_token(self):
        self.ready(mismatched=True)
        for _ in range(4): self.fresh()
        self.assertIsNone(self.port.recovery)
        self.assertEqual(len(self.ops),1)

    def test_timeout_cannot_renew(self):
        self.ready()
        self.now=100.61
        self.port.state['at']=self.now
        self.command()
        self.assertIsNone(self.port.recovery)
        self.assertEqual(len(self.ops),1)

    def test_receipts_before_stop_confirmation(self):
        for _ in range(4): self.fresh()
        self.confirm()
        self.ready()
        self.fresh()
        self.assertEqual(len(self.ops),1)
        self.confirm()
        self.fresh()
        self.assertEqual([x[0] for x in self.ops], ['receipt_stop','arm','frame'])

    def test_late_is_not_a_stop_for_current_owner(self):
        self.port.recovery = self.port.stop_state = None
        self.port.owner = self.port.joined_epoch = 7
        self.ops.clear()
        for age in (99,100,101,199):
            self.s.accepted_stamp_ns=round(self.now*1e9)-age*1000000
            self.command(.5)
        self.assertEqual([x[0] for x in self.ops], ['frame']*4)

    def test_shutdown_after_confirmation(self):
        self.ready()
        for _ in range(3): self.fresh()
        self.confirm()
        self.ctl.append(b'shutdown')
        self.port.poll()
        self.fresh()
        self.assertEqual(len(self.ops),1)

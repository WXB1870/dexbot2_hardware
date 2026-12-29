"""Use the V18 URDF and the repository's identical collision meshes."""
import json
from contextlib import nullcontext
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import numpy as np
from bindu_contracts.profile import Profile
from dexbot2_hardware.device import Dexbot2Device
from dexbot2_hardware.teleop import (
    CollisionCheckTimeout, Dexbot2BimanualTeleop, StreamProgress, TeleopCollisionGuard, TeleopSolver)


class GuardTiming(unittest.TestCase):
    def test_timeout_logged_and_propagated(self):
        motion, feedback = Mock(), Mock(rt_ns=234)
        motion.guard.admit.side_effect = CollisionCheckTimeout('timeout')
        with patch('dexbot2_hardware.teleop.timing_trace._enabled', True), \
                patch('dexbot2_hardware.teleop.mark') as mark, \
                patch('time.monotonic_ns', side_effect=(100, 21000100)):
            with self.assertRaises(CollisionCheckTimeout):
                Dexbot2BimanualTeleop._admit(motion, 1., feedback, {}, {}, None, 0.)
        self.assertEqual(motion.last_guard_ms, 21)
        self.assertEqual(mark.call_args.args[0], 'guard_end')
        self.assertEqual(mark.call_args.kwargs['reason'], 'timeout')
        self.assertEqual(mark.call_args.kwargs['rt_ns'], 234)
        self.assertEqual(mark.call_args.kwargs['box_scans'], 0)
        self.assertIsNone(motion.guard.geometry._guard_work)


class Collision(unittest.TestCase):
    # Synthetic CAD contact poses, never motion targets.
    RIGHT = [1.044098806, -.379129413, .331618040, -.378048315, .391199519, .553479371, -1.365889382]
    LEFT = [.625208200, .161814003, .682113057, 2.102430147, .826678722, .361625, .285403596]

    @classmethod
    def setUpClass(cls):
        root = Path(__file__).resolve().parents[1]
        temp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(temp.cleanup)
        model = Path(temp.name)/'dexbot2_hardware/urdf'
        model.mkdir(parents=True)
        for f in (root/'Orin/urdf').glob('*.urdf'):
            (model/f.name).write_bytes(f.read_bytes())
        (model/'collision_meshes').symlink_to(root.parent/'urdf/collision_meshes')
        cls.tool_config = root/'Orin/config/teleop_dexbot2_bimanual.json'
        cls.cfg = json.loads(cls.tool_config.read_text())
        cls.profile = Profile.load(root/'Orin/entry/profile_s600_abi5_arm30.json')
        cls.urdf = model/'dexbot2_kinematic.urdf'
        cls.guard = TeleopCollisionGuard(cls.urdf,cls.cfg,cls.profile)
        cls.g = cls.guard.geometry

    def agree(self, q):
        # Depths use the full detector and independent data instead of
        # candidate pruning or boolean caches.
        self.assertEqual(set(self.g.contacts(q,False)), set(self.g.contacts(q,True)))

    def test_pair_coverage(self):
        g = self.g
        self.assertEqual(len(g.pairs),854)
        self.assertEqual(len(g._group_reach),163)
        self.assertEqual(g._group.size, len(g.pairs))
        self.assertTrue(np.all(g._group_reach[g._group] >= g._relative_reach))
        self.assertEqual(np.count_nonzero(g._relative_reach[:,g.joints['qugan_joint']]),124)
        rng = np.random.default_rng(547)
        limits = np.array([self.profile.limits[n] for n in g.joints])
        for _ in range(120):
            q = rng.uniform(*limits.T)
            q[0] = -.5*q[1]
            self.agree(q)

    def test_incremental_reversal_and_large_branch_change(self):
        g = self.g
        q = np.zeros(19)
        q[12:] = self.RIGHT
        g._window = None
        g._contacts.cache_clear()
        with patch.object(g, '_box_gaps', wraps=g._box_gaps) as boxes:
            for angle in np.r_[np.linspace(0., .1, 61), np.linspace(.105, -.013, 76)]:
                q[5] = angle
                self.agree(q)
                self.assertIn(('xiaotui_Link','right_hand'), g.contacts(q,False))
            self.assertLess(boxes.call_count, 15)
            prior = boxes.call_count
            q[12:] = 0.
            self.agree(q)
            self.assertGreater(boxes.call_count, prior)
            self.assertNotIn(('xiaotui_Link','right_hand'), g.contacts(q,False))

    def test_only_expired_component_is_refreshed(self):
        g = self.g
        q = np.zeros(19)
        g._window = None
        g._candidates(q)
        i = self.guard.contact_indices['left_link3','left_link6'][0]
        self.assertGreater(np.count_nonzero(g._group == g._group[i]), 1)
        g._window[1][i] = 0.
        with patch.object(g.pin, 'computeDistance', wraps=g.pin.computeDistance) as distance:
            g._candidates(q)
            distance.assert_called_once_with(g.outer, g.outer_data, i)

    def test_admission_counts_use_one_end_event(self):
        driver = Mock(guard=self.guard)
        pose = dict.fromkeys(self.g.joints, 0.)
        feedback = Mock(positions=pose, rt_ns=125)
        ref = dict.fromkeys(self.guard.names, 0.)
        self.g._window = None
        self.g._contacts.cache_clear()
        with patch('dexbot2_hardware.teleop.timing_trace._enabled', True), \
                patch('dexbot2_hardware.teleop.mark') as mark:
            Dexbot2BimanualTeleop._admit(driver,1.,feedback,ref,dict(ref,left_joint1=.1),
                                         None,StreamProgress(self.cfg),point_reference=ref)
        self.assertEqual([c.args[0] for c in mark.call_args_list], ['guard_begin','guard_end'])
        stats = mark.call_args.kwargs
        self.assertGreater(stats['uncached_poses'], 1)
        self.assertGreaterEqual(stats['box_scans'], 1)
        self.assertGreater(stats['hull_queries'], 0)
        self.assertIsNone(self.g._guard_work)

    def test_qp_priority_and_unlisted_contact(self):
        solver = TeleopSolver(self.urdf, self.cfg, self.profile)
        cad = solver.cad_clearance
        self.assertEqual(len(cad._cad_exact), 9)
        self.assertEqual({frozenset(cad.pairs[i][2]) for i in cad._cad_exact},
                         {frozenset(pair) for pair in self.cfg['cad_clearance_pairs']})
        q = np.zeros(19)
        q[12:] = self.RIGHT
        cad.place(q)
        calls = []
        distance = cad.pin.computeDistance
        def record(model, data, i):
            if model is cad.geometry:
                calls.append(cad.pairs[i][2])
            return distance(model, data, i)
        with patch.object(cad.pin, 'computeDistance', record):
            rows, gap = cad.clearance_gradients(solver.indices, .05, contact=True)
        self.assertIn(('xiaotui_Link','right_hand'), calls)
        self.assertIn(('qugan_Link','left_link2'), calls)
        self.assertLessEqual(gap, 0.)
        self.assertTrue(any(d == 0 and np.any(row) for d,row in rows))
        self.assertLess(len(calls),len(list(cad._nearby(.05))))

    # 2026-12-29 Orin timing logs, nearest complete sample to the first guard_end.
    # Local time, expected sides, measured radians (L7, R7, body4), CSP overrides.
    TAKEOVERS = (
        ('13:14:55', ('left', 'right'),  # 5741
         (-0.14449300073555715, 0.013959225169759336, -0.057880610499564146, 1.2519104831332446,
          -0.00014700649217237394, 0.04892120396031958, 0.00044101947651712184, 0.19726833142543942,
          0.025078189036949163, -0.00019467707568479232, -1.296558911440641, 0.0000167779148674992,
          -0.032271120825144176, -0.00013901700890213623, -0.0012223909403463703, -0.0007190534943213944,
          0.006183860051163991, -0.007717840839049632),
         dict(left_joint2=0.013958426221432311, left_joint3=-0.05787981155123712,
              left_joint7=0.00037843519090025973, right_joint1=0.19726673352878538,
              right_joint4=-1.2965597103889681, right_joint7=-0.00013981595722916,
              datui_joint=-0.0012463593901570836, toubu_joint=-0.007358314091888935)),
        ('13:21:48', ('left',),  # 8137
         (-0.1446623777808862, 0.013981595722916, -0.057842260979867006, 1.2519088852365905,
          -0.00012942962897785097, 0.04858884145627768, 0.0003547330571985545, 0.21787640457269059,
          -0.03502829150170321, -0.12594754585257237, -1.227317255730799, -0.03609888225991507,
          -0.01247318128149512, -0.04016153450283094, -0.0012223909403463703, 0.00009587379924285257,
          -0.03911651009108385, -0.07415838371434647),
         dict(left_joint3=-0.05784146203153998, left_joint7=0.00035286884443549906,
              right_joint7=-0.04016313239948499)),
        ('13:42:49', (),  # 10123
         (0.046501988426091594, 0.03546691413323926, 0.14586239816807592, 0.9175569998604125,
          0.19834850956357555, 0.32715655674300204, 0.07690037437269205, 0.7156947155545864,
          -0.3398686235742773, -1.0831084142835532, 0.11038270086160426, -1.0411710839658574,
          -1.3228523008829933, 1.41429033901421, -0.3902303313682207, 0.19229887283135155,
          -0.05198756763943681, -0.20958012514487573),
         dict(left_joint3=0.1458615992197489, left_joint6=0.32715735569132903,
              right_joint1=0.7156955145029134, right_joint2=-0.33986942252260427,
              right_joint5=-1.0411718829141845)),
        ('15:13:42', ('right',),  # 12670
         (-0.24486008536959142, 0.16074041391391258, -0.06978174477891025, 1.0918124236742592,
          -0.0001486043888264215, 0.008449677506603408, -0.005790777474268295, 0.32297645909601364,
          0.036410472107454336, 0.004862665834375681, -1.0596675366847847, 0.00022450447989367977,
          -0.014707040803853585, -0.0005704491054949728, 0.0014620754384535018, 0.000503337446024976,
          0.000335558297349984, -0.0013901700890213624),
         dict(left_joint1=-0.24485955273737342, left_joint7=-0.005792375370922343,
              right_joint2=0.036411537371890366)),
        ('16:31:12', (),  # 17108
         (-0.05883775059533863, 0.004664260333164778, 0.3328290898648708, 0.9909595784573945,
          0.23339038318683816, -0.055378304339325696, 0.4341820767344524, 0.6271568598504661,
          -0.005443234952012955, 0.09881259750575501, -0.2034681704431439, -0.2392490712689035,
          0.19598681830889328, -0.13511654316960617, 0.0014620754384535018, -0.00083889574337496,
          0.0003595267471606972, -0.004937500661006907),
         dict(left_joint7=0.43404918499605744, right_joint1=0.6271576587987931,
              right_joint2=-0.005444033900339979, right_joint3=0.09881179855742799,
              right_joint7=-0.1351173421179332, datui_joint=0.0014381069886427887,
              toubu_joint=-0.004697816162899776)),
        ('16:59:29', (),  # 18406
         (-0.0581378718608658, -0.000409061543436171, 0.33773942628275894, 1.1217090700714887,
          0.27276735043253175, -0.07105047472222399, 0.4128725269560744, 0.6265912044349332,
          -0.010390322992944147, 0.108995992882, -0.20388202567654218, -0.21511284230951536,
          0.19599161199885543, -0.1577571408608058, 0.0017496968361820596, -0.0017736652859927727,
          0.2175616189318432, 0.1256186454579476),
         dict(left_joint2=-0.0004101268078722027, left_joint6=-0.07105207261887804,
              right_joint1=0.6265922696993693, right_joint2=-0.010390855625162164,
              datui_joint=0.0017736652859927727)),
    )

    def _takeover(self):
        robot = NS(tool_config=self.tool_config, urdf=self.urdf, profile=self.profile)
        with patch('dexbot2_hardware.teleop.ProcessPoolExecutor'):
            return Dexbot2BimanualTeleop(robot)

    def _frame(self, motion, i, measured, rt, trigger=0.):
        # Neutral IK and pinned RT points. No driver, execution engine or ROS.
        now = 1. + i * .02
        pose = tuple(map(float, np.eye(4).flat))
        motion.frames = {
            side: NS(side=side, source_id='vr', seq=i, stamp=now, valid=True, pose=pose,
                     head_pose=pose, head_source_id='vr', head_stamp=now, head_age_s=0., head_seq=i,
                     mapping='whole_body_v1', grip=0., trigger=trigger, buttons=0, stick=(0., 0.),
                     clutch_seq=0, init=False, stop=False)
            for side in ('left', 'right')}
        fb = NS(positions=Dexbot2Device._with_passive_joints(measured), reference=rt,
                arm_profile=tuple(np.radians([30., 300.])), rt_ns=i*20000000, stamp=now)
        def point(target):
            return None, 0.
        point.pinned = point
        execution = NS(engine=None, active_epoch=1, last_observed=now-.02, reference=rt,
                       checked_frame=Mock(return_value=nullcontext(point)), submit_teleop=Mock(return_value=True))
        values = [rt[n] for n in motion.arm_names]
        motion.worker.submit.return_value.result.return_value = ((values, None, {}, False), 0, 0)
        # Queue the idle solve and consume it against the same fresh sample.
        for _ in range(2):
            motion._advance_motion(execution, fb, now, time.monotonic())
        execution.checked_frame.assert_called_once_with(now, motion.guard.names)
        execution.submit_teleop.assert_called_once()
        return execution.submit_teleop.call_args.args[1]

    def test_takeover_hand_shin_lift(self):
        motion = self._takeover()
        for stamp, sides, angles, csp in self.TAKEOVERS:
            with self.subTest(stamp=stamp):
                motion.reset(1.)
                measured = dict(zip(motion.guard.names, angles, strict=True))
                start = rt = {**measured, **csp}
                active = {('xiaotui_Link', side+'_hand') for side in sides}
                def contacts(q):
                    return set(self.g.contacts(self.g.vector(Dexbot2Device._with_passive_joints(q)), True))
                self.assertEqual(contacts(measured), active)
                self.assertEqual(contacts(rt), active)
                self.assertEqual(self._frame(motion, 1, measured, rt), rt)
                for i in range(2, 130):
                    # Ideal following after the recorded first sample.
                    goal = self._frame(motion, i, rt, rt)
                    if not active:
                        self.assertEqual(goal, rt)
                        break
                    self.assertNotEqual(goal, rt)
                    allowed = {}
                    if ('xiaotui_Link', 'left_hand') in active:
                        allowed['left_joint2'] = 1.
                    if ('xiaotui_Link', 'right_hand') in active:
                        allowed.update(right_joint1=.4, right_joint2=-1.)
                    for n in rt:
                        if n not in allowed:
                            self.assertEqual(goal[n], rt[n], n)
                            continue
                        self.assertGreaterEqual((goal[n]-rt[n])/allowed[n], 0.)
                        self.assertLessEqual((goal[n]-rt[n])/allowed[n], .001 + 1.e-12)
                        self.assertLessEqual((goal[n]-start[n])/allowed[n], np.radians(7.))
                    remaining = contacts(goal)
                    self.assertLessEqual(remaining, active)
                    active, rt = remaining, goal
                self.assertFalse(active)
                self.assertIsNone(motion.takeover_lift)

    def test_takeover_lift_cancelled_by_operator(self):
        motion = self._takeover()
        _, _, angles, csp = self.TAKEOVERS[3]
        rt = {**dict(zip(motion.guard.names, angles)), **csp}
        # Construction alone does not arm automatic motion.
        self.assertEqual(self._frame(motion, 1, rt, rt), rt)
        self.assertEqual(self._frame(motion, 2, rt, rt), rt)
        motion.reset(1.)
        self.assertEqual(self._frame(motion, 1, rt, rt), rt)
        goal = self._frame(motion, 2, rt, rt)
        self.assertLess(goal['right_joint2'], rt['right_joint2'])
        self.assertEqual(self._frame(motion, 3, goal, goal, trigger=.2), goal)
        self.assertEqual(self._frame(motion, 4, goal, goal), goal)

    def test_takeover_lift_requires_current_contact_and_tracking(self):
        motion = self._takeover()
        _, _, angles, csp = self.TAKEOVERS[3]
        start = {**dict(zip(motion.guard.names, angles)), **csp}
        def outward(d):
            return dict(start, right_joint1=start['right_joint1']+.4*d, right_joint2=start['right_joint2']-d)
        # A lagging drive, or an RT point already across the clearance boundary.
        for measured, rt in ((start, outward(.02001)), (outward(.108), outward(.109))):
            motion.reset(1.)
            self.assertEqual(self._frame(motion, 1, measured, measured), measured)
            self.assertTrue(motion.takeover_lift)
            self.assertEqual(self._frame(motion, 2, measured, rt), rt)
            self.assertIsNone(motion.takeover_lift)

    def test_manual_right_shin_retreat(self):
        guard = self._takeover().guard
        def point(target):
            return None, 0.
        point.pinned = point
        def move(measured, rt, j2, j1=0., speed=.5):
            target = dict(rt, right_joint2=rt['right_joint2']+j2, right_joint1=rt['right_joint1']+j1)
            return guard.admit(Dexbot2Device._with_passive_joints(measured), rt, target,
                               point, StreamProgress(self.cfg), assist_speed=speed,
                               retreat=(rt, self.profile.groups['right_arm'], .02))[0]
        for stamp, sides, angles, csp in self.TAKEOVERS:
            if 'right' not in sides:
                continue
            for step in (.001, .005):
                with self.subTest(stamp=stamp, step=step):
                    guard.reset_escape()
                    measured = dict(zip(guard.names, angles, strict=True))
                    rt = {**measured, **csp}
                    self.assertEqual(move(measured, rt, step), rt)
                    self.assertEqual(move(measured, rt, -step, speed=0.), rt)
                    self.assertEqual(move(measured, rt, -step, j1=-.0002), rt)
                    for i in range(120):
                        goal = move(measured, rt, -step)
                        self.assertLess(goal['right_joint2'], rt['right_joint2'])
                        self.assertGreaterEqual(goal['right_joint2'], rt['right_joint2']-step-1.e-12)
                        self.assertEqual({n for n in rt if rt[n] != goal[n]} - guard.right_lift.keys(), set())
                        if i == 0:
                            self.assertAlmostEqual(goal['right_joint1']-rt['right_joint1'], .0004)
                            self.assertEqual(move(goal, goal, 0.), goal)
                        measured = rt = goal
                        contacts = self.g.contacts(self.g.vector(Dexbot2Device._with_passive_joints(goal)), True)
                        if ('xiaotui_Link', 'right_hand') not in contacts:
                            break
                    else:
                        self.fail('Right hand did not clear the shin')

    def test_hand_shin_entry_and_exit(self):
        for offset, angles in [(12,self.RIGHT),(5,self.LEFT)]:
            q = np.zeros(19)
            q[offset:offset+7] = angles
            self.assertTrue(self.g.contacts(q,False))
            for a in np.linspace(-.1,.1,161):
                q[2] = a
                q[0], q[1] = -.1*abs(a), .2*abs(a)
                self.agree(q)
        self.assertTrue(self.g._shin_vertices)

    def test_partner_still_checked(self):
        def point(target):
            return None,0.
        point.pinned=point
        q = np.zeros(19)
        q[12:] = self.RIGHT
        pose = dict(zip(self.g.joints,q))
        ref = {n:pose[n] for n in self.guard.names}
        target = dict(ref, left_joint1=.01)
        result, _, reason = self.guard.admit(pose,ref,target,point,StreamProgress(self.cfg),
                                               retreat=(ref,{'left_joint1'},.02))
        self.assertEqual(reason,'DEXBOT2_RETREAT_ONLY:xiaotui_Link/right_hand')
        self.assertEqual(result,target)
        expired = StreamProgress(self.cfg)
        expired.feedback_until = 0.
        with self.assertRaisesRegex(ValueError,'OBSERVATION_LOST'):
            self.guard.admit(pose,ref,target,point,expired,retreat=(ref,{'left_joint1'},.02))

    def test_blocked_partner_does_not_trap_touching_hand(self):
        # Right hand touches the shin. The left hand starts just clear,
        # but its requested step would introduce a second contact.
        q = np.zeros(19)
        q[5:12], q[12:] = self.LEFT, self.RIGHT
        q[5] += .0055
        self.assertEqual(set(self.g.contacts(q)), {('xiaotui_Link', 'right_hand')})
        pose = dict(zip(self.g.joints, q))
        ref = {n: pose[n] for n in self.guard.names}
        preview = Mock(pinned=Mock(return_value=(None, 0.)))
        requested = {'left_joint2', 'left_joint3', 'right_joint2'}
        for step in (.01, -.01):
            target = dict(ref, left_joint2=ref['left_joint2']-.03,
                          left_joint3=ref['left_joint3']+.03, right_joint2=ref['right_joint2']+step)
            result, scale, _ = self.guard.admit(pose, ref, target, preview, StreamProgress(self.cfg),
                                                retreat=(ref, requested, .06))
            if step > 0:
                self.assertEqual(result, ref)
                self.assertEqual(scale, 0.)
            else:
                self.assertEqual(result, dict(ref, right_joint2=target['right_joint2']))
                self.assertGreater(scale, 0.)
                self.assertFalse(self.g.contacts(self.g.vector({**pose, **result})))

    def test_constant_segment_and_returning_spline(self):
        segment = Mock()
        segment.sample.side_effect = lambda t: NS(q=(t,))
        samples = self.guard._segment_points
        segment.describe.return_value = [(0., 1., 0., None, ((.1, .1, .1, .1),))]
        self.assertEqual(list(samples(segment, 0., .01)), [(1.,)])
        segment.describe.return_value = [(0., 1., 0., None, ((.1, .2, .2, .1),))]
        self.assertGreater(len(list(samples(segment, 0., .01))), 1)

    def test_only_identical_straight_paths_are_shared(self):
        guard = self.guard
        zeros = np.zeros(19)
        ref = dict.fromkeys(guard.names, 0.)
        target = dict(ref, left_joint1=.08)
        rt = dict(ref, left_joint1=-.04)
        with patch.object(guard, '_line_points', wraps=guard._line_points) as lines:
            guard._path(zeros, ref, target, None, StreamProgress(self.cfg),
                        clear=set(), point_reference=dict(ref))
            self.assertEqual(lines.call_count, 1)
            lines.reset_mock()
            guard._path(zeros, ref, target, None, StreamProgress(self.cfg),
                        clear=set(), point_reference=rt)
            self.assertEqual(lines.call_count, 2)
            self.assertAlmostEqual(lines.call_args.args[0][0], -.04)

            # A spline with the same endpoints does not cover its chord.
            lines.reset_mock()
            curve = Mock(start=0.)
            curve.sample.return_value.q = tuple(ref.values())
            curve.describe.return_value = []
            guard._path(zeros, ref, target, lambda _: (curve, 0.), StreamProgress(self.cfg),
                        clear=set(), point_reference=dict(ref))
            self.assertEqual(lines.call_count, 1)

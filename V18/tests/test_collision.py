"""Use the V18 URDF and the repository's identical collision meshes."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

import numpy as np
from bindu_contracts.profile import Profile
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
        cls.cfg = json.loads((root/'Orin/config/teleop_dexbot2_bimanual.json').read_text())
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

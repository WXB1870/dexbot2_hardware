import json
import math
from pathlib import Path
import unittest

from bindu_hardware.position_mapping import PositionMapping
from dexbot2_hardware.device import SoemFeedbackGate

CONFIG = Path(__file__).resolve().parents[2] / 'config/position_mapping_wheel_gen2.json'


class PositionMappingTests(unittest.TestCase):
    def setUp(self):
        self.config = json.loads(CONFIG.read_text())
        self.mapping = PositionMapping(self.config, self.config['joints'])
        self.feedback = {n: .01*i for i, n in enumerate(self.config['channels'])}

    def test_whole_frame_round_trip_and_torso_sign(self):
        q = self.mapping.capture(dict(reversed(list(self.feedback.items()))))
        self.assertEqual(q['torso_joint'], -self.feedback['tihu_t1'])
        self.assertEqual(self.mapping.encode(q), tuple(self.feedback.values()))
        q['arm_l_joint_2'] = .5
        result = dict(zip(self.mapping.channels, self.mapping.encode(q)))
        self.assertEqual(result['arm_l_joint_2'], .5)
        self.assertEqual(len(result), 48)
        for n in self.mapping.hold_channels: self.assertEqual(result[n], self.feedback[n])


class SoemFeedbackGateTests(unittest.TestCase):
    def setUp(self):
        self.config = json.loads(CONFIG.read_text())
        self.names = self.config['channels']
        self.positions = [.01*i for i in range(48)]
        self.gate = SoemFeedbackGate(PositionMapping(self.config, self.config['joints']))
        self.healthy = 'alive=1 state=1 error=0 ready=1 hand_held_mask=0 write_enable=0'

    def test_read_only_frame_preserves_source_time_and_sign(self):
        self.assertIsNone(self.gate.latest(10.))
        self.gate.observe_status(self.healthy, 10.)
        self.gate.observe_joint_state(self.names, self.positions, 10.01, 10.02)
        stamp, mapped = self.gate.latest(10.03)
        self.assertEqual(stamp, 10.01)
        self.assertEqual(len(mapped), 16)
        self.assertEqual(mapped['torso_joint'], -self.positions[14])
        self.assertEqual(self.gate.latest(10.04)[0], stamp)

    def test_fault_or_stale_status_never_relabels_old_angles(self):
        self.gate.observe_status(self.healthy, 10.)
        self.gate.observe_joint_state(self.names, self.positions, 10.01, 10.02)
        self.assertIsNone(self.gate.latest(10.21))
        self.gate.observe_status(self.healthy.replace('alive=1', 'alive=0'), 10.22)
        self.assertIsNone(self.gate.latest(10.22))
        self.gate.observe_status(self.healthy, 10.23)
        self.assertIsNone(self.gate.latest(10.23))
        self.gate.observe_joint_state(self.names, self.positions, 10.24, 10.25)
        self.assertIsNotNone(self.gate.latest(10.25))
        with self.assertRaisesRegex(ValueError, 'DUPLICATE'):
            self.gate.observe_status(self.healthy + ' alive=1', 10.26)
        self.assertIsNone(self.gate.latest(10.26))

    def test_invalid_frames_and_hand_feedback_are_rejected(self):
        self.gate.observe_status(self.healthy, 10.)
        cases = [
            (self.names[:-1] + [self.names[0]], self.positions, 10.01, 10.02),
            (self.names, self.positions[:-1] + [float('nan')], 10.01, 10.02),
            (self.names, self.positions, 9.7, 10.02),
            (self.names, self.positions, 10.2, 10.02),
        ]
        for names, positions, stamp, received in cases:
            with self.subTest(stamp=stamp, names=len(set(names)), finite=math.isfinite(positions[-1])):
                with self.assertRaisesRegex(ValueError, 'SOEM_JOINT_STATE_INVALID'):
                    self.gate.observe_joint_state(names, positions, stamp, received)
                self.assertIsNone(self.gate.latest(received))
        self.gate.observe_joint_state(self.names, self.positions, 10.03, 10.04)
        self.assertIsNotNone(self.gate.latest(10.04))
        with self.assertRaisesRegex(ValueError, 'SOEM_JOINT_STATE_INVALID'):
            self.gate.observe_joint_state(self.names, self.positions, 10.02, 10.05)


if __name__ == '__main__':
    unittest.main()

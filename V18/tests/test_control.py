"""Run from V18 with PYTHONPATH=Orin:Orin/entry:Orin/bindu:Orin/input."""
import unittest
from types import SimpleNamespace as NS

from dexbot2_hardware.device import Dexbot2RtObserver, receipt_state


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
        sample = self.receive(193030000, 605, 606, 192744072, self.origin+181150511)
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

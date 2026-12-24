"""Checks for the host-only competition audit, independent of MuJoCo."""
import unittest
from referee import Audit, passed


class RefereeTest(unittest.TestCase):
    def test_center_displacement_and_both_bays(self):
        for y in (-180, -2100):
            audit = Audit([(150,-1140,"blue",0)])
            q = [0.] * 19
            q[12:14] = [.15,-1.6]
            audit.step(q)
            self.assertGreater(audit.peak, 400)
            self.assertGreater(audit.min_clearance, 150)
            q[13] = y/1000
            audit.step(q)
            self.assertLess(audit.min_clearance, 150)
            q[13] = -1.14
            audit.step(q)
            self.assertLess(audit.min_clearance, 150)

    def test_opponent_zone_latches(self):
        audit = Audit([])
        q = [0.,-2.30]
        audit.step(q)
        audit.step([0.,-1.])
        self.assertTrue(audit.opponent)

    def test_ramp_opening_does_not_allow_mixed_load_or_swap(self):
        audit = [["PROBE",[3],0],["FIND_ZONE",[3],0],["ESCORT",[3],0],["ESCORT",[],106]]
        d = dict(final="DONE", reported=1, delivery=[3], audit=audit,
                 max_closed=1, contact=False, opponent=False, blue_clearance=650)
        self.assertTrue(passed(d))
        for ids in ([],[3,4],[12],[6]):
            self.assertFalse(passed(dict(d,audit=audit+[["FIND_ZONE",ids,0]])))
        for change in (dict(blue_clearance=150),dict(opponent=True),dict(contact=True),
                       dict(closed_violation=[1201,"PROBE",[3,4]]),dict(final="STALL_15S")):
            self.assertFalse(passed(dict(d,**change)))

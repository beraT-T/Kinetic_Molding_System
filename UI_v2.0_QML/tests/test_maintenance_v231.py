"""v2.3.1 (kullanici karari, K45-K47): ariza kilidi modul kapsamli; onayli arizada o modulden
referans alma serbest; butun moduller ayni hedefe (bakim, tek islem, arizali moduller haric)."""
import unittest

from support import Rig, motion_cmds


def faulted_rig(sid=2, motor=5, modules=(1, 2)):
    r = Rig(modules=modules, speed=100.0)
    r.setup()
    res = r.home_all()
    assert res and res[-1][0], res
    r.br.fail_motor(sid, motor)
    r.run_s(2 * len(modules) * 2.6 + 2)
    assert f"F:{sid}:{motor}" in [a["key"] for a in r.active_alarms()]
    return r


class FaultScopeTest(unittest.TestCase):
    def test_fault_on_other_module_does_not_block(self):
        r = faulted_rig()
        r.c.currentSlaveId = 1
        self.assertEqual(r.c.testerMoveBlockReason, "")
        m = r.mark()
        r.c.moveMotor(1, 1, 100)
        r.run_s(1)
        self.assertIn("MOV:01:01:100", r.sent_since(m))

    def test_production_still_blocked_when_faulted_module_in_scope(self):
        r = faulted_rig()
        self.assertIn("Aktif arıza", r.c.productionBlockReason)
        m = r.mark()
        r.c.startProduction()
        r.run_s(2)
        self.assertEqual(motion_cmds(r.sent_since(m)), [])

    def test_faulted_module_motion_blocked(self):
        r = faulted_rig()
        r.c.currentSlaveId = 2
        self.assertIn("Aktif arıza", r.c.testerMoveBlockReason)

    def test_home_needs_ack_then_clears_fault(self):
        r = faulted_rig()
        r.c.currentSlaveId = 2
        self.assertIn("Uyarıyı gördüm", r.c.testerHomeBlockReason)
        r.c.acknowledgeAlarms()
        r.run_s(1)
        self.assertEqual(r.c.testerHomeBlockReason, "")
        m = r.mark()
        n0 = len(r.results)
        r.c.homeSlave(2)
        r.run_until(lambda: len(r.results) > n0, max_s=400)
        self.assertIn("HOME:02", r.sent_since(m))
        self.assertTrue(r.results[-1][0], r.results[-1])
        r.settle()
        self.assertNotIn("F:2:5", [a["key"] for a in r.active_alarms()])


class AllToValueTest(unittest.TestCase):
    def test_all_modules_move_together_faulted_excluded(self):
        r = faulted_rig(sid=2, modules=(1, 2, 3))
        plan = r.c.allToValuePlan()
        self.assertEqual(list(plan["modules"]), [1, 3])
        self.assertEqual(list(plan["excluded"]), [2])
        self.assertEqual(r.c.allValueBlockReason, "")
        m = r.mark()
        n0 = len(r.results)
        r.c.startAllToValueConfirmed([1, 3], 590)
        r.run_until(lambda: len(r.results) > n0, max_s=400)
        sent = motion_cmds(r.sent_since(m))
        self.assertEqual(sent, ["ALL:01:590", "ALL:03:590"])
        ok, title, msg = r.results[-1]
        self.assertTrue(ok, msg)
        self.assertIn("590 mm", msg)

    def test_context_change_rejected(self):
        r = faulted_rig(sid=2, modules=(1, 2, 3))
        m = r.mark()
        r.c.startAllToValueConfirmed([1, 2, 3], 590)     # onaylanan liste guncel degil
        r.run_s(2)
        self.assertEqual(motion_cmds(r.sent_since(m)), [])

    def test_requires_reference_and_valid_target(self):
        r = Rig(modules=(1, 2), speed=100.0)
        r.setup()
        self.assertIn("referans", r.c.allValueBlockReason)
        r.home_all()
        r.settle()
        m = r.mark()
        r.c.startAllToValueConfirmed([1, 2], 600)        # tam strok: 10-590 disi
        r.run_s(1)
        self.assertEqual(motion_cmds(r.sent_since(m)), [])
        self.assertIn("10–590", r.results[-1][2])


if __name__ == "__main__":
    unittest.main()

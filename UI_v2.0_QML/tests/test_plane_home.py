"""v2.3.2 DUZLEMLE INDIRME (firmware degismeden): bilinen bir sekilden "Referans al"
yukaridan inen bir duzlem gibi calisir; en yuksek motorlar once iner, alttakiler duzlem
gelene kadar bekler; en altta normal HOME."""
import unittest

from support import Rig, motion_cmds
from controller import slave_values
from hmi_config import PLANE_STEP_MM


def shaped_rig(speed=20.0):
    """Modul 1 yuksek (590 civari), modul 2 alcak (70): referans + sekil uygulanmis."""
    r = Rig(modules=(1, 2), speed=speed)
    r.setup(grid=None)
    grid = [300] * 144
    for sid, val in ((1, 590), (2, 70)):
        for i in range(3):
            for j in range(3):
                rr, cc = (sid - 1) // 4 * 3 + i, (sid - 1) % 4 * 3 + j
                grid[rr * 12 + cc] = val - (i * 3 + j) * 5      # modul icinde hafif egim
    r.set_grid(grid)
    r.settle()
    n0 = len(r.results)
    r.c.startProduction()                     # referans + sekil
    r.run_until(lambda: len(r.results) > n0, max_s=900)
    assert r.results[-1][0], r.results[-1]
    r.settle()
    return r, grid


class PlaneHomeTest(unittest.TestCase):
    def test_plan_available_after_shape(self):
        r, _ = shaped_rig()
        p = r.c.productionPlan["planeHome"]
        self.assertTrue(p["enabled"], p)
        self.assertGreater(p["stages"], 3)
        self.assertGreater(p["estimateS"], 0)

    def test_highest_first_low_waits_then_home(self):
        r, grid = shaped_rig()
        low = slave_values(grid, 2)               # modul 2 hedefleri (30..70)
        m = r.mark()
        n0 = len(r.results)
        r.c.startHomeAll()
        # ilk hareket komutu yalniz yuksek module (modul 2 duzlem gelene kadar komut almaz)
        r.run_s(3)
        first = motion_cmds(r.sent_since(m))
        self.assertTrue(first and first[0].startswith("ARR:01:"), first)
        self.assertFalse([c for c in first if c.startswith(("ARR:02", "HOME:02"))], first)
        # dusuk motor ilk kipirdadiginda butun motorlar duzlemin bir adim ustunu asmamali
        max_when_low_moved = None
        while len(r.results) == n0 and r.ts.now() < 3000:
            r.run(200)
            pos2 = r.br.positions(2)
            if max_when_low_moved is None and any(p < h - 0.6 for p, h in zip(pos2, low)):
                max_when_low_moved = max(r.br.positions(1) + pos2)
        ok, title, msg = r.results[-1]
        self.assertTrue(ok, msg)
        self.assertIn("Referans alma tamamlandı", msg)
        self.assertIsNotNone(max_when_low_moved)
        self.assertLessEqual(max_when_low_moved, max(low) + PLANE_STEP_MM + 1.0)
        # sonunda normal HOME (gercek referans) ve hepsi sifirda
        sent = motion_cmds(r.sent_since(m))
        self.assertEqual(sent[-2:], ["HOME:01", "HOME:02"])
        self.assertTrue(all(p < 0.5 for p in r.br.positions(1) + r.br.positions(2)))
        self.assertTrue(r.c.allHomed)

    def test_below_plane_motors_get_their_own_target(self):
        r, grid = shaped_rig()
        hi = slave_values(grid, 1)
        m = r.mark()
        r.c.startHomeAll()
        r.run_s(3)
        arr = [c for c in motion_cmds(r.sent_since(m)) if c.startswith("ARR:01:")][0]
        vals = [int(x) for x in arr.split(":")[2:]]
        lvl = max(hi) - PLANE_STEP_MM
        self.assertEqual(vals, [min(h, lvl) for h in hi])

    def test_plain_home_without_known_shape(self):
        r = Rig(modules=(1, 2), speed=50.0)
        r.setup()
        r.home_all()                              # hedefler 0 (< 10): sekil yok
        r.settle()
        self.assertFalse(r.c.productionPlan["planeHome"]["enabled"])
        m = r.mark()
        r.c.startHomeAll()
        r.run_s(2)
        self.assertEqual(motion_cmds(r.sent_since(m)), ["HOME:01", "HOME:02"])

    def test_confirm_mode_mismatch_rejected(self):
        r = Rig(modules=(1, 2), speed=50.0)
        r.setup()
        r.home_all()
        r.settle()
        m = r.mark()
        r.c.startHomeAllConfirmedMode([1, 2], True)     # pencere duzlemle dedi, simdi duz
        r.run_s(2)
        self.assertEqual(motion_cmds(r.sent_since(m)), [])
        self.assertIn("kipi", r.results[-1][2])


if __name__ == "__main__":
    unittest.main()

import unittest, importlib.util
from roboeval import fk, ik, run, scene, Reduced, Scene, DT, plan
from policies import direct, reference


class Tests(unittest.TestCase):
    def test_roundtrip(self):
        for xy in [(0.3, -0.22), (0.43, 0.19), (0.36, 0)]:
            target = (*xy, 0.1)
            for x, y in zip(fk(*ik(*target)), target):
                self.assertAlmostEqual(x, y)

    def test_unreachable(self):
        for pos in [(1, 0, 0.2), (0, 0, 0.2), (0.35, 0, -0.01)]:
            with self.assertRaises(ValueError):
                ik(*pos)

    def test_seeded(self):
        self.assertEqual(run(9, True, "direct"), run(9, True, "direct"))
        self.assertNotEqual(scene(1, True), scene(2, True))

    def test_nominal(self):
        for name in ["direct", "clearance", "reference"]:
            self.assertEqual(run(0, False, name)["outcome"], "pass")

    def test_stress_pair(self):
        self.assertEqual(run(0, True, "direct")["outcome"], "collision")
        self.assertEqual(run(0, True, "reference")["outcome"], "pass")

    def test_miss(self):
        self.assertEqual(run(59, True, "reference")["outcome"], "no_lift")

    def test_tolerance(self):
        r = run(27, True, "reference")
        self.assertGreater(r["final_mm"], 12)
        self.assertEqual(r["outcome"], "off_target")

    def test_slip(self):
        w = Reduced(Scene())
        w.last = (0.36, -0.19, 0.02)
        w.step(w.last, "close", 6, 48)
        self.assertIsNotNone(w.offset)
        w.step(w.last, "lift", 0.01, 0)
        self.assertIsNone(w.offset)

    def test_clearance(self):
        s = Scene(wall=0.15)
        self.assertGreater(plan(s, 0, reference)[0].height, s.wall)
        self.assertLess(plan(s, 0, direct)[0].height, s.wall)

    @unittest.skipUnless(
        importlib.util.find_spec("pybullet"), "optional pybullet missing"
    )
    def test_contact(self):
        self.assertEqual(run(0, False, "reference", "bullet")["outcome"], "pass")


if __name__ == "__main__":
    unittest.main()

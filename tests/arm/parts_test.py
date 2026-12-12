import math
import unittest

from robot.arm import parts, spec

ARM = spec.load()


class PartsTest(unittest.TestCase):
    def test_tube_mass_from_section(self):
        tube = next(
            s for s in parts.solids(ARM, ARM.links["upper_arm"]) if s.name == "tube"
        )
        self.assertAlmostEqual(tube.mass, 0.128, places=2)  # 6061, 1.5 x 0.035 in
        self.assertEqual(tube.inertia[1], tube.inertia[2])
        self.assertLess(tube.inertia[0], tube.inertia[1])

    def test_motor_lumps_keep_their_mass(self):
        turret = parts.solids(ARM, ARM.links["turret"])
        self.assertEqual(sum(1 for s in turret if s.shape == "cylinder"), 3)
        self.assertAlmostEqual(sum(s.mass for s in turret), 3 * 0.48 + 0.30, places=6)

    def test_mass_properties(self):
        two = [
            parts.Solid(
                "a", "box", (0.1, 0.1, 0.1), (0.0, 0.0, 0.0), "x", "petg", 1000
            ),
            parts.Solid(
                "b", "box", (0.1, 0.1, 0.1), (1.0, 0.0, 0.0), "x", "petg", 1000
            ),
        ]
        mass, com, tensor = parts.mass_properties(two)
        self.assertAlmostEqual(mass, 2.0)
        self.assertAlmostEqual(com[0], 0.5)
        # Two point-ish masses 1 m apart: m·d² each about the centre, plus their own.
        self.assertAlmostEqual(tensor[1][1], 2 * 0.25 + 2 * two[0].inertia[1])
        self.assertAlmostEqual(tensor[0][0], 2 * two[0].inertia[0])
        self.assertAlmostEqual(tensor[0][1], 0.0)

    def test_assembly_lumps_the_rod_drive_or_keeps_it(self):
        lumped, tree = parts.assembly(ARM)
        closed, hinges = parts.assembly(ARM, closed=True)
        self.assertEqual(len(tree), len(ARM.joints))
        self.assertEqual(len(hinges), len(ARM.joints) + 3)
        self.assertEqual([h.name for h in hinges if h.closes], ["elbow_flex_lug"])
        self.assertFalse(next(h for h in hinges if h.name == "elbow_flex").driven)
        total = lambda bodies: sum(s.mass for solids in bodies.values() for s in solids)
        self.assertAlmostEqual(total(lumped), total(closed), places=9)
        rod = closed["elbow_flex_rod"]
        self.assertAlmostEqual(
            sum(s.mass for s in rod), 2 * 0.027 + rod[0].mass, places=9
        )
        self.assertAlmostEqual(rod[0].mass, 0.019, places=2)  # 8 x 6 carbon over 0.46 m

    def test_balance(self):
        shoulder, elbow = parts.balance(ARM)
        self.assertGreater(shoulder, elbow)
        self.assertLess(shoulder + elbow, ARM.motors["gim8108"].continuous)
        self.assertTrue(math.isclose(shoulder, 4.4, abs_tol=0.3))

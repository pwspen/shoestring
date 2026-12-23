"""Installed mass, loose tooling and adjustable reference cord stops."""

import unittest
from dataclasses import replace

from robot.arm import catalog, spec, tripod
from robot.arm.split import check, takeoff, tension


class TensionTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.arm = spec.load(split=True)
        cls.bodies, cls.hinges = tripod.assembly(cls.arm)

    def test_moving_mass(self):
        motors = [
            (k, p.mass)
            for k, group in self.bodies.items()
            for p in group
            if p.name == "service_n20"
        ]
        mass = catalog.load().capstan.n20_mass
        self.assertCountEqual(motors, [("turret", mass), ("upper_arm", mass)])
        for k, group in self.bodies.items():
            names = {p.name for p in group}
            self.assertNotIn("tensioner", names)
            self.assertEqual("service_lock" in names, k in ("upper_arm", "elbow_hub"))
            if k != "turret":
                self.assertTrue(names.isdisjoint(tension.REMOVABLE))
            for p in group:
                if p.name in ("service_mount", "service_guide"):
                    self.assertTrue(p.printed)
                    self.assertEqual(len(p.geometry.decompose()), 1)
        self.assertLess(tension.inertia_change(self.arm), -0.002)

    def test_service_fit(self):
        a = self.arm
        solids = {
            k: check.shapes(self.bodies[k])
            for k in ("turret", "upper_arm", "elbow_hub")
        }
        for name, (distance, *_) in check.service_gaps(a, solids, self.hinges).items():
            self.assertGreater(distance, 0, name)
        for lift, k in ((True, "upper_arm"), (False, "elbow_hub")):
            screw = next(p for p in self.bodies[k] if p.name == "tension_screw")
            parts = {p.name: p for p in tension.drive(a, lift, True)}
            sleeve = parts["service_sleeve"]
            x = 0 if lift else a.links["upper_arm"].length
            z = a.arm.shoulder_height if lift else 0
            self.assertAlmostEqual(sleeve.at[2] - z, screw.at[2])
            self.assertAlmostEqual(sleeve.at[1], screw.at[1])
            overlap = (sleeve.size[2] + screw.size[1]) / 2 - abs(sleeve.at[0] - x)
            self.assertAlmostEqual(overlap, a.split.tension.overlap)
            # The lock and traveling nut have to fit between the driving
            # sleeve and the opposite screw end even at the slot limits.
            for part in self.bodies[k]:
                if part.name not in ("service_lock", "service_nut"):
                    continue
                centre = part.at[0] if lift else -part.at[0]
                span = (a.capstan.stroke + part.size[2]) / 2
                self.assertLess(centre + span, screw.size[1] / 2 - overlap)
                self.assertGreater(centre - span, -screw.size[1] / 2)

        s = a.split
        with self.assertRaises(spec.SpecError):
            list(
                tension.drive(
                    replace(a, split=replace(s, tension=replace(s.tension, park=0))),
                    True,
                )
            )

    def test_independent_shims(self):
        s = self.arm.split
        t = s.tension

        def stacks(thickness):
            a = replace(self.arm, split=replace(s, tension=replace(t, trim=thickness)))
            return {p.name: p for p in takeoff.trims(a)}

        initial = stacks(t.trim)
        next_stack = stacks((t.trim[0] + t.shim_step, t.trim[1]))
        self.assertEqual(
            initial["reference_stop1"].at, next_stack["reference_stop1"].at
        )
        self.assertNotEqual(
            initial["reference_stop-1"].at, next_stack["reference_stop-1"].at
        )
        wheel = takeoff.wheel(self.arm, False).geometry
        for part in initial.values():
            self.assertLess((wheel ^ part.geometry).volume(), 1e-12)
        with self.assertRaises(spec.SpecError):
            stacks((t.trim[0], s.counterweight.radius))

"""Rolling forearm installation, tube and actuator loads."""

import unittest
from dataclasses import replace

import numpy as np

from robot.arm import clearance, mesh, metrics, parts, spec
from robot.arm.bank import base, check, inertia

ARM = spec.load()


def variant(**kwargs):
    return replace(ARM, bank=replace(ARM.bank, **kwargs))


class BankTest(unittest.TestCase):
    def test_three_plate_holes_per_station(self):
        model = ARM.bank_model
        plate = base.plate(model.layout)
        self.assertEqual(
            [h.note for h in plate.holes], ["outlet"] + ["m3", "m3", "anchor"] * 6
        )
        self.assertAlmostEqual(
            model.fixed[0].solid.volume(), plate.area * plate.thickness * 1e9, delta=110
        )
        self.assertAlmostEqual(plate.thickness, 0.005)

    def test_common_drum_width_and_winding_budget(self):
        m = ARM.bank_model
        for i in range(ARM.bank.count):
            l = m.layout.channel(i)
            self.assertAlmostEqual(l.width, m.layout.width)
            self.assertAlmostEqual(l.turns * 2 * np.pi * l.radius, 150 + 2 * m.travel)
            self.assertAlmostEqual(l.walk, l.turns * 2.3)
            self.assertAlmostEqual(l.pitch, ARM.bank.pitches[i])

    def test_rejects_unknown_drum_or_missing_station(self):
        for pitches in ((0.025,) * 5, (0.025,) * 5 + (0.03,)):
            with self.assertRaises(spec.SpecError):
                _ = variant(pitches=pitches).bank_model

    def test_return_axle_runs_across_arm_and_hand_still_limits_fold(self):
        upper = ARM.links["upper_arm"]
        short = replace(
            upper,
            end=(0.510, 0, 0),
            cut=0.537,
            hubs=(upper.hubs[0], replace(upper.hubs[1], x=0.510)),
        )
        original = replace(ARM, links=ARM.links | {"upper_arm": short})
        self.assertGreater(clearance.roll_balance_gaps(original)["bank return_axle"], 3)
        self.assertGreater(
            clearance.roll_balance_gaps(ARM, step=0.5)["bank return_axle"], 19
        )
        parallel = replace(
            ARM,
            joints=tuple(
                replace(j, range=(16, 180)) if j.drive else j for j in ARM.joints
            ),
        )
        # With the pan dog gone, the ground disc still blocks a full fold.
        full = clearance.folded_gaps(parallel)
        self.assertGreater(full["hand to pan"], 0)
        self.assertLess(full["hand to ground"], 0)
        self.assertGreater(clearance.folded_gaps(ARM)["hand to ground"], 5)

    def test_arm_clearances_use_the_configured_bank(self):
        gaps = clearance.sweep(ARM)
        # The cradle web is two 688s thick, 2 mm less than the old 626 pair.
        self.assertAlmostEqual(gaps["bank to fork axial"], 4.200, places=3)
        self.assertGreater(gaps["rod to bank"], 2.5)
        pack = clearance.RearPack.configured(ARM)
        cylinder = replace(pack, steps=())
        self.assertAlmostEqual(
            clearance.sweep(ARM, pack=cylinder)["rod to bank"], -16.18, places=2
        )
        self.assertAlmostEqual(gaps["rod to bank"], 2.73, places=2)
        bands = list(pack.sections())
        self.assertAlmostEqual(sum(s.length for s in bands), pack.length)
        self.assertLess(bands[0].radius, 0.073)
        self.assertEqual(bands[-1].radius, pack.radius)
        oversized = replace(pack, radius=0.115, steps=())
        self.assertLess(clearance.sweep(ARM, pack=oversized)["rod to bank"], 0)
        self.assertNotIn("rod to bank", clearance.sweep(variant(enabled=False)))
        self.assertLess(
            clearance.sweep(variant(setback=0.08))["bank to fork axial"],
            0,
        )
        self.assertTrue(any("bank" in key for key in clearance.folded_gaps(ARM)))
        self.assertTrue(any("bank" in key for key in clearance.roll_balance_gaps(ARM)))

    def test_clear_bore_and_external_fasteners(self):
        self.assertAlmostEqual(check.passage(ARM), 0.5866)
        with self.assertRaisesRegex(spec.SpecError, "obstructs"):
            check.passage(ARM, 0.035)
        tube, *rotor = parts.primitives(parts.solids(ARM, ARM.links["forearm"]))
        bolts = [
            s for s in rotor if s.name.startswith("yoke_") and s.name.endswith("_bolt")
        ]
        self.assertEqual(len(bolts), 3)
        for bolt in bolts:
            self.assertGreater(abs(bolt.at[2]) - bolt.size[0], tube.size[0])
        self.assertFalse(tube.cross_holes)
        self.assertTrue(all(s.name != "socket_shaft" for s in rotor))

    def test_load_path_and_alternate_position(self):
        model = ARM.bank_model
        l = model.layout
        shoulder = ARM.links["elbow_hub"].end
        bodies, _ = parts.assembly(ARM, closed=True, mounted=True)
        mount = (
            model.fixed[0]
            .solid.rotate((0, -90, 0))
            .scale(0.001)
            .translate((-l.bank.setback, 0, 0))
        )
        tube = mesh._solid(bodies["forearm"][0])
        self.assertLess(mount.min_gap(tube, 0.01), 1e-8)
        for s in parts.primitives(bodies["forearm"]):
            self.assertLess((mesh._solid(s) ^ mount).volume(), 1e-12, s.name)
        for s in bodies["elbow_hub"]:
            self.assertLess(
                (mesh._solid(s) ^ mount.translate(shoulder)).volume(), 1e-12, s.name
            )
        lower = replace(clearance.RearPack.configured(ARM), below=True)
        self.assertLess(clearance.sweep(ARM, pack=lower)["bank to upper arm"], 0)
        tube = mesh._solid(next(s for s in bodies["upper_arm"] if s.name == "tube"))
        nose = model.fixed[0].solid.rotate((0, -90, 0)).scale(0.001)
        low = nose.translate((-l.bank.setback, 0, -shoulder[2])).rotate((0, 45, 0))
        self.assertGreater(
            (tube ^ low.translate(ARM.links["upper_arm"].end)).volume(), 1e-7
        )
        result = inertia.estimate(model)
        self.assertAlmostEqual(result.mass, 0.96339, delta=0.00001)
        high = result.added(ARM, 90, 90)
        low = result.added(ARM, 90, 90, below=True)
        self.assertAlmostEqual(high[2], low[2], delta=0.0001)
        self.assertAlmostEqual(
            high[1] - low[1],
            4 * result.mass * ARM.links["upper_arm"].length * shoulder[2],
            delta=0.0001,
        )
        self.assertGreater(
            result.added(ARM, 90, 150, below=True)[0], result.added(ARM, 90, 150)[0]
        )

    def test_forearm_carries_bank_once(self):
        loaded = metrics.Assembly(ARM)
        bare = metrics.Assembly(variant(enabled=False))
        bank = inertia.estimate(ARM.bank_model)
        np.testing.assert_allclose(bank.center, [-0.123382, 0, 0], atol=1e-6)
        np.testing.assert_allclose(
            bank.tensor, np.diag([0.00221878, 0.00172750, 0.00172754]), atol=1e-7
        )
        for field in ("moving", "total", "swing", "distal"):
            self.assertAlmostEqual(
                getattr(loaded, field) - getattr(bare, field), bank.mass
            )
        for lift, fold in ((18, 18), (90, 90), (90, 150)):
            delta = (
                loaded.pose(lift, fold).diagonal() - bare.pose(lift, fold).diagonal()
            )
            np.testing.assert_allclose(delta, bank.added(ARM, lift, fold), atol=1e-9)
        # The bank sits behind the elbow but above its axis.
        demand = np.array(parts.gravity_moments(ARM, mounted=True))
        original = parts.gravity_moments(bare.arm, mounted=True)
        offsets = np.array(
            [
                ARM.links["upper_arm"].length,
                bank.center[0],
                ARM.links["elbow_hub"].end[2],
            ]
        )
        np.testing.assert_allclose(
            demand - original, 9.81 * bank.mass * offsets, atol=1e-9
        )

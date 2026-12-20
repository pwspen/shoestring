import unittest
from dataclasses import replace
from itertools import combinations

import numpy as np
from manifold3d import Manifold, OpType

from robot.arm import (
    bowden,
    fingers,
    grasp,
    hand_study,
    mesh,
    router,
    spec,
    tool,
    tripod,
)

ARM = spec.load()
DRIVE = grasp.Drive(ARM)


class DriveTest(unittest.TestCase):
    def test_work_conservation_and_free_equilibrium(self):
        q = DRIVE.pose(*np.radians([40, 20, 12]))
        v = np.zeros_like(q)
        equilibrium = DRIVE.bias(DRIVE.travel(q))
        np.testing.assert_allclose(DRIVE.forces(q, v, equilibrium), 0, atol=1e-12)
        q[3] += 0.01
        q[4] += 0.2
        loads = np.array([14, 28, 9])
        delta = DRIVE.forces(q, v, loads) - DRIVE.forces(q, v, np.zeros(3))
        for actual, step in zip(delta, np.eye(len(q)) * 1e-6, strict=True):
            diff = DRIVE.travel(q + step) - DRIVE.travel(q - step)
            self.assertAlmostEqual(actual, loads @ diff / 2e-6)

    def test_blocked_branch_shares_tension_and_can_wrap(self):
        q = DRIVE.pose(*np.radians([20, 20, 15]))
        target = DRIVE.command(0, 0, 0, tripod.compliance())
        # Hold the index root, leave the other joints free to reach equilibrium.
        initial = DRIVE.travel(q)
        for _ in range(400):
            pulls = np.maximum(0, (target - DRIVE.travel(q)) / tripod.compliance())
            forces = DRIVE.forces(q, np.zeros_like(q), pulls)
            q[[4, 6, 7]] += 0.1 * forces[[4, 6, 7]]
        self.assertLess(q[4], q[2])
        self.assertGreater(q[6], DRIVE.bend)
        self.assertGreater(DRIVE.travel(q)[1], initial[1])
        self.assertAlmostEqual(q[6], q[7])
        # Release completely. Both torsion springs open and compression closes splay.
        tau = DRIVE.forces(q, np.zeros_like(q), np.zeros(3))
        self.assertTrue(np.all(tau[list(grasp.ROOTS)] > 0))
        self.assertTrue(np.all(tau[list(grasp.BENDS) + list(grasp.YAW)] < 0))

    def test_stroke_limit_and_dowel(self):
        with self.assertRaisesRegex(spec.SpecError, "disconnect"):
            grasp.Drive(
                replace(ARM, fingers=replace(ARM.fingers, link_open=(0.01,) * 3))
            )
        q, pulls = hand_study.wrap(ARM)
        self.assertTrue(np.all(q[list(grasp.BENDS)] > DRIVE.bend))
        self.assertTrue(np.all(q[list(grasp.ROOTS)] > 0))
        bank = hand_study.sensing(ARM, pulls)
        self.assertGreater(min(bank["margin_N"]), 0)
        self.assertGreater(min(bank["fist_reserve_mm"]), 0)
        self.assertLess(bank["fist_continuous_margin_N"][1], 0)
        short = replace(ARM, bank=replace(ARM.bank, pull=0.06))
        with self.assertRaisesRegex(spec.SpecError, "bank winding"):
            hand_study.sensing(short, pulls)
        self.assertGreater(pulls[1], pulls[0])
        np.testing.assert_allclose(
            DRIVE.command(0, 0, 0, tripod.compliance()),
            DRIVE.travel(q) + tripod.compliance() * pulls,
        )

    def test_fist_seats_roots_before_distal_stops(self):
        first = DRIVE.pose(*np.radians([-36, -36, 18]))
        fist = DRIVE.pose(*np.radians([-45, -45, 18]))
        np.testing.assert_allclose(
            np.degrees(first), [-45, 18, -45, 18, -45, 57, 57, 57]
        )
        np.testing.assert_allclose(
            np.degrees(fist), [-45, 18, -45, 18, -45, 75, 75, 75]
        )
        np.testing.assert_allclose(
            DRIVE.stroke[:2], ARM.fingers.knuckle * np.radians(170)
        )
        drum = DRIVE.command(
            DRIVE.closed, DRIVE.closed, DRIVE.spread, tripod.compliance()
        )
        pulls = (drum - DRIVE.stroke) / tripod.compliance()
        tau = DRIVE.forces(fist, np.zeros_like(fist), pulls)
        self.assertTrue(np.all(tau[list(grasp.ROOTS)] < 0))
        np.testing.assert_allclose(tau[list(grasp.BENDS)], 0, atol=1e-12)

    def test_flat_cheeks_slide_in_contact(self):
        f = ARM.fingers
        top = mesh._solid(next(fingers.pad(ARM, -1, 1))).translate((0, 0, f.lane))
        bottom = mesh._solid(next(fingers.pad(ARM, -1, -1))).translate((0, 0, -f.lane))
        for shift in np.linspace(-f.cheek, f.cheek, 9):
            slip = top.translate((shift, 0, 0))
            self.assertLess((slip ^ bottom).volume(), 1e-12)
            # A small normal squeeze must still find broad, overlapping flats.
            squeeze = ARM.tripod.running
            overlap = (slip.translate((0, 0, -squeeze)) ^ bottom).volume()
            self.assertGreater(overlap / squeeze, f.radius**2 / 2)

    def test_sleeves_install_without_stretching_over_the_joints(self):
        bodies = {"hand": []}
        fingers.install(ARM, bodies, [])
        f = ARM.fingers
        for digit in fingers.DIGITS:
            for name in (digit, digit + "_root"):
                fixed = Manifold.batch_boolean(
                    [mesh._solid(s) for s in bodies[name] if s.material != "tpu"],
                    OpType.Add,
                )
                pads = [s for s in bodies[name] if s.material == "tpu"]
                self.assertEqual(len(pads), 1 if name == digit else 2)
                for part in pads:
                    skin = mesh._solid(part)
                    self.assertEqual(len(skin.decompose()), 1)
                    self.assertAlmostEqual(
                        skin.bounding_box()[0], f.knuckle + ARM.tripod.clearance
                    )
                    direction = np.array(
                        (1, 0, 0) if name == digit else (0, np.sign(part.at[1]), 0)
                    )
                    for distance in np.linspace(0, f.distal, 17):
                        self.assertLess(
                            (skin.translate(distance * direction) ^ fixed).volume(),
                            1e-12,
                            (name, part.name, distance),
                        )
                    fixed += skin

    def test_plate_variants_and_return_clearance(self):
        for material, thickness, length in (
            ("petg", 0.0075, 0.020),
            ("aluminium", 0.003, 0.016),
        ):
            arm = replace(
                ARM, fingers=replace(ARM.fingers, material=material, plate=thickness)
            )
            bodies, hinges = {"hand": []}, []
            fingers.install(arm, bodies, hinges)
            fixed = {s.name: s for s in bodies["hand"]}
            plate = fixed["palm"]
            self.assertEqual(plate.material, material)
            self.assertEqual(plate.sheet.sheet.holes[:5], tool.pattern(arm.tripod))
            self.assertEqual(
                len(plate.sheet.sheet.holes), 11 if material == "aluminium" else 5
            )
            self.assertEqual(fixed["mount0_shank"].size[1], length)
            self.assertAlmostEqual(
                fixed["mount0_head"].at[0] - fixed["mount0_head"].size[1] / 2,
                tool.face(arm.tripod) + thickness,
            )
            frames = grasp.transforms(hinges, np.zeros(len(hinges)))
            for name in fingers.DIGITS:
                self.assertAlmostEqual(
                    frames[name + "_root"][0][0], arm.fingers.station
                )
            # Include actual wrist hardware and the complete swept coupling cylinders.
            wrist = tripod.assembly(arm)[0]["hand"]
            obstacles = [mesh._solid(s) for s in wrist]
            faces, contacts, axes = bowden.hand_tangents(arm)
            for face, contact, axis, far in zip(
                faces,
                contacts,
                axes,
                arm.fingers.link_open,
                strict=True,
            ):
                for radius, length in (
                    (arm.tripod.link_od / 2, far + arm.tripod.link_length / 2),
                    (arm.tendon.line / 2, np.linalg.norm(contact - face)),
                ):
                    path = router.cylinder(
                        "new", face, bowden.Z, axis, radius, 0, length
                    ).mesh()
                    for obstacle in obstacles[: len(wrist)]:
                        self.assertLess((path ^ obstacle).volume(), 1e-12)
                    obstacles.append(path)
            for a in np.linspace(0, DRIVE.spread, 7):
                q = DRIVE.pose(0, 0, a)
                frames = grasp.transforms(hinges, q)
                moving = [mesh._solid(s) for s in hand_study.guides(arm, q)]
                for name in ("index_yoke", "middle_yoke"):
                    p, r = frames[name]
                    moving.extend(
                        mesh._solid(s).transform(np.column_stack([r.as_matrix(), p]))
                        for s in bodies[name]
                    )
                for part in moving:
                    for obstacle in obstacles:
                        self.assertLess(
                            (part ^ obstacle).volume(), 1e-12, (material, a)
                        )

    def test_mount_rejects_impossible_stacks_and_routes(self):
        for changes, message in [
            ({"window": (0.004, 0.031)}, "window"),
            ({"window": (0.0052, 0.027)}, "window"),
            ({"return_turns": 20}, "spring"),
            ({"setback": 0.016}, "spacer gap"),
            ({"plate": 0.002}, "register screw"),
            ({"bearing": 0.004}, "screw heads"),
            ({"bend": 5}, "thrust disk"),
            ({"outlet_mid": (0.018, 0.0105, 0.008)}, "straight lead"),
            ({"fillet": 0.04}, "fillet"),
            ({"flare": 0.011}, "support"),
            ({"cheek": 0.012}, "sleeve"),
        ]:
            arm = replace(ARM, fingers=replace(ARM.fingers, **changes))
            with (
                self.subTest(changes=changes),
                self.assertRaisesRegex(spec.SpecError, message),
            ):
                fingers.install(arm, {"hand": []}, [])

    def test_supports_and_pads_clear_independent_joint_travel(self):
        bodies, hinges = {"hand": []}, []
        fingers.install(ARM, bodies, hinges)
        # Opposite curl directions and both kinds of root support. Include
        # the webs, sleeves and pins as well as the blended profiles.
        for joint in hinges:
            if joint.name not in ("thumb", "pair", "thumb_bend", "index_bend", "splay"):
                continue
            fixed = Manifold.batch_boolean(
                [mesh._solid(s) for s in bodies[joint.parent]], OpType.Add
            )
            moving = Manifold.batch_boolean(
                [mesh._solid(s) for s in bodies[joint.child]], OpType.Add
            )
            pads = Manifold.batch_boolean(
                [mesh._solid(s) for s in bodies[joint.child] if s.material == "tpu"],
                OpType.Add,
            )
            for angle in range(int(joint.range[0]), int(joint.range[1]) + 1):
                posed = moving.rotate(tuple(angle * np.array(joint.axis))).translate(
                    joint.at
                )
                self.assertLess((posed ^ fixed).volume(), 1e-12, (joint.name, angle))
                if not pads.is_empty():
                    skin = pads.rotate(tuple(angle * np.array(joint.axis))).translate(
                        joint.at
                    )
                    gap = ARM.tripod.clearance
                    self.assertGreaterEqual(
                        skin.min_gap(fixed, 2 * gap), gap - 1e-7, (joint.name, angle)
                    )

    def test_no_rigid_interference_on_release(self):
        bodies, hinges = {"hand": []}, []
        fingers.install(ARM, bodies, hinges)
        shapes = {
            k: Manifold.batch_boolean([mesh._solid(s) for s in group], OpType.Add)
            for k, group in bodies.items()
        }
        # Sweep the trigger, including the minimum measured spread. At
        # maximum asymmetric trim the pair can graze the open thumb root.
        poses = [(a, a, a * 18 / 50) for a in range(51)] + [(50, 50, 0)]
        poses.extend((0, 0, s) for s in range(19))
        for s in (ARM.fingers.curl_splay, ARM.fingers.splay):
            poses.extend((a, a, s) for a in range(-45, 1))
            poses.extend([(50, -45, s), (-45, 50, s)])
        for pose in poses:
            q = DRIVE.pose(*np.radians(pose))
            frames = grasp.transforms(hinges, q)
            posed = {
                k: shapes[k].transform(np.column_stack([r.as_matrix(), p]))
                for k, (p, r) in frames.items()
            }
            for part in hand_study.guides(ARM, q):
                posed[part.name] = mesh._solid(part)
            for a, b in combinations(posed, 2):
                self.assertLess((posed[a] ^ posed[b]).volume(), 1e-12, (a, b, pose))

    def test_soft_pinch_dissipates_impact_and_cannot_pull_pads_together(self):
        q = DRIVE.pose(0, 0, 0)
        q[5] += np.radians(1)
        v = np.zeros_like(q)

        def reaction(velocity):
            tau = np.zeros_like(q)
            DRIVE._pads(q, velocity, tau)
            return tau

        static = reaction(v)
        self.assertGreater(static[0], 0)
        self.assertLess(static[5], 0)
        v[0] = -1
        self.assertLess(v @ (reaction(v) - static), 0)
        np.testing.assert_allclose(reaction(-100 * v), 0)

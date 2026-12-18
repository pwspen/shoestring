# pyright: reportOptionalMemberAccess=false, reportArgumentType=false
import unittest
from dataclasses import replace

import newton
import numpy as np
from scipy.spatial import KDTree

from robot.arm import cad, mesh, parts, spec, tripod
from robot.arm.model import build
from robot.robots.robot import point

ARM = spec.load()
BODIES = tripod.assembly(ARM, closed=False)[0]


class ModelTest(unittest.TestCase):
    def test_layout(self):
        model = build(ARM)
        self.assertEqual(model.joint_dof_count, len(BODIES))
        self.assertEqual(model.body_count, len(BODIES))
        for i, name in enumerate(model.body_label):
            solids = BODIES[name]
            expected, _, _ = parts.mass_properties(solids)
            count = sum(
                body == i and not label.startswith("bank/")
                for body, label in zip(
                    model.shape_body.numpy(), model.shape_label, strict=True
                )
            )
            self.assertEqual(count, len({s.material for s in parts.primitives(solids)}))
            self.assertAlmostEqual(model.body_mass.numpy()[i], expected, places=5)

    def test_bank_rolls_with_forearm_mass_and_geometry(self):
        model = build(ARM)
        i = model.body_label.index("forearm")
        _, center, tensor = parts.mass_properties(BODIES["forearm"])
        np.testing.assert_allclose(model.body_com.numpy()[i], center, atol=1e-7)
        np.testing.assert_allclose(model.body_inertia.numpy()[i], tensor, atol=1e-7)
        tags = [
            i for i, label in enumerate(model.shape_label) if label.startswith("bank/")
        ]
        self.assertGreater(len(tags), 1)
        self.assertEqual(
            set(model.shape_body.numpy()[tags]), {model.body_label.index("forearm")}
        )
        vertices = np.vstack([model.shape_source[i].vertices for i in tags])
        self.assertAlmostEqual(vertices[:, 0].max(), -0.073)
        radius = np.linalg.norm(vertices[:, 1:], axis=1).max()
        self.assertLessEqual(radius, ARM.bank_model.pack.radius)
        self.assertGreater(radius, 0.076)
        face = vertices[np.isclose(vertices[:, 0], -ARM.bank_model.layout.bank.setback)]
        np.testing.assert_allclose(
            np.ptp(face[:, 1:], axis=0), [0.095, 0.095], atol=1e-6
        )
        with self.assertRaisesRegex(spec.SpecError, "six-station"):
            build(replace(ARM, bank=replace(ARM.bank, enabled=False)))

    def test_one_claw_edit_reaches_cad_and_newton(self):
        arm = replace(
            ARM,
            claw=replace(ARM.claw, offset=0.017),
            tripod=replace(ARM.tripod, flex_width=0.005),
        )
        model = build(arm)
        steps = cad.script(arm, three_finger=True)["commands"]

        def params(command):
            return [s["params"] for s in steps if s["command"] == command]

        self.assertEqual(params("joint.motion_link"), [])
        for joint, y in (("thumb", 17), ("index", -17), ("middle", -17)):
            body = joint
            pin = next(p for p in params("joint.as_built") if p["name"] == joint)
            self.assertEqual(pin["at"]["point"][1], y)
            i = model.joint_label.index(joint)
            self.assertAlmostEqual(model.joint_X_p.numpy()[i, 1] * 1000, y, places=5)
            np.testing.assert_allclose(model.joint_axis.numpy()[i], pin["at"]["z"])
            extrusion = next(
                p
                for p in params("solid.extrude")
                if p.get("body_name") == f"{body}.flexure"
            )
            self.assertEqual(extrusion["distance"], 5)
            shape = (
                model.shape_body.numpy().tolist().index(model.body_label.index(body))
            )
            width = np.ptp(model.shape_source[shape].vertices[:, 2])
            self.assertAlmostEqual(width, arm.tripod.flex_width, places=5)
        self.assertNotIn("finger", parts.sheets(arm))
        self.assertNotIn("cheek", parts.sheets(arm))

    def test_bare_wrist_and_flexible_rotors(self):
        bare = build(ARM, attached=False)
        self.assertIn("wrist_deviation", bare.joint_label)
        for k in tripod.DIGITS:
            self.assertNotIn(k, bare.body_label)
            rotor = BODIES[k]
            self.assertFalse(any(s.material == "aluminium" for s in rotor))
            self.assertEqual(rotor[0].material, "tpu")
            self.assertTrue(rotor[0].printed)
            self.assertEqual(mesh._solid(rotor[0]).genus(), 2)
        with self.assertRaises(ValueError):
            build(ARM, attached=False, payload=0.2)

    def test_thumb_and_index_have_mirrored_profiles_in_one_lane(self):
        model = build(ARM)
        state = model.state()
        hand, jaw, opposite = (
            model.body_label.index(name) for name in ("hand", "thumb", "index")
        )
        fingers = {
            model.shape_body.numpy()[i]: model.shape_source[i].vertices
            for i, material in enumerate(model.shape_label)
            if material == "tpu"
        }
        q = model.joint_q.numpy()
        q[:] = 0
        for fraction in (0, 0.25, 0.5, 0.75, 1):
            angle = np.pi / 6 * fraction
            for name in ("thumb", "index"):
                q[model.joint_label.index(name)] = angle
            model.joint_q.assign(q)
            newton.eval_fk(model, model.joint_q, model.joint_qd, state)
            poses = state.body_q.numpy()
            left, right = [
                point(poses[i], fingers[i]) - poses[hand, :3] for i in (jaw, opposite)
            ]
            # Compare the whole surfaces, independent of tessellation order.
            distances, _ = KDTree(left).query(right * [1, -1, 1])
            self.assertLess(distances.max(), 1e-6)
            self.assertGreaterEqual(left[:, 1].min(), -1e-7)
            if fraction == 0:
                face = left[np.abs(left[:, 1]) < 1e-7, 0]
                self.assertAlmostEqual(
                    np.ptp(face), ARM.claw_tip[0] - ARM.claw.shoulder[0], places=6
                )
                self.assertAlmostEqual(
                    face.max(),
                    ARM.tripod.rotor_station + ARM.links["jaw"].length,
                    places=6,
                )
            tip = point(poses[jaw], np.array(ARM.claw_tip)) - poses[hand, :3]
            self.assertAlmostEqual(
                tip[1],
                ARM.claw_tip[0] * np.sin(angle) + ARM.claw.offset * (1 - np.cos(angle)),
                places=6,
            )

    def test_payload_is_a_solid_ball_at_the_moving_tip(self):
        model = build(ARM, payload=1.0)
        shape = model.shape_label.index("caption/1.0kg")
        jaw = model.body_label.index("thumb")
        self.assertEqual(model.shape_body.numpy()[shape], jaw)
        self.assertEqual(model.shape_type.numpy()[shape], newton.GeoType.SPHERE)
        radius = model.shape_scale.numpy()[shape, 0]
        self.assertAlmostEqual(radius, 0.025)
        tip = ARM.claw_tip
        np.testing.assert_allclose(model.shape_transform.numpy()[shape, :3], tip)
        bare = build(ARM)
        mass = float(bare.body_mass.numpy()[jaw])
        com = bare.body_com.numpy()[jaw]
        inertia = bare.body_inertia.numpy()[jaw]
        self.assertAlmostEqual(
            model.body_mass.numpy()[jaw],
            mass + 1.0,
            delta=np.spacing(np.float32(mass + 1)),
        )
        self.assertAlmostEqual(
            model.body_com.numpy()[jaw, 0], (mass * com[0] + tip[0]) / (mass + 1)
        )
        # Sphere about its centre plus both masses shifted to the combined centre.
        expected = (
            inertia[1][1] + 0.4 * radius**2 + mass / (mass + 1) * (tip[0] - com[0]) ** 2
        )
        self.assertAlmostEqual(
            model.body_inertia.numpy()[jaw, 1, 1], expected, places=8
        )
        self.assertAlmostEqual(
            model.body_mass.numpy()[model.body_label.index("hand")],
            parts.mass_properties(BODIES["hand"])[0],
        )

    def test_stretched_pose_reaches(self):
        model = build(ARM, payload=0.5)
        model.joint_q.zero_()
        state = model.state()
        newton.eval_fk(model, model.joint_q, model.joint_qd, state)
        jaw = state.body_q.numpy()[model.body_label.index("thumb")][:3]
        self.assertAlmostEqual(
            jaw[0],
            ARM.reach
            - ARM.links["hand"].length
            - ARM.claw_tip[0]
            + ARM.tripod.rotor_station,
            places=3,
        )
        self.assertAlmostEqual(
            jaw[2],
            ARM.arm.shoulder_height
            + parts.assembly(ARM, mounted=True)[1][0].at[2]
            + ARM.links["elbow_hub"].end[2],
            places=3,
        )

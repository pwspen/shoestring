# pyright: reportOptionalMemberAccess=false, reportArgumentType=false
import unittest
from dataclasses import replace

import newton
import numpy as np

from robot.arm import cad, grasp, mesh, parts, spec, tripod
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
            groups = {(s.material, s.opacity) for s in parts.primitives(solids)}
            self.assertEqual(count, len(groups))
            self.assertAlmostEqual(model.body_mass.numpy()[i], expected, places=5)

    def test_the_forearm_tube_and_bank_guides_fade_in_newton(self):
        model = build(ARM)
        forearm = model.body_label.index("forearm")
        faded = ARM.links["forearm"].opacity
        opacities = model.shape_opacity.numpy()
        bodies = model.shape_body.numpy()
        clear = [i for i, o in enumerate(opacities) if o < 1]
        self.assertTrue(clear)
        self.assertEqual(set(bodies[clear]), {forearm})
        np.testing.assert_allclose(opacities[clear], faded)
        labels = [model.shape_label[i] for i in clear]
        self.assertIn("aluminium", labels)
        self.assertTrue(any(l.startswith("bank/") for l in labels))
        # The yoke's aluminium and the rest of the bank stay solid.
        solid = [i for i, o in enumerate(opacities) if o == 1 and bodies[i] == forearm]
        self.assertIn("aluminium", [model.shape_label[i] for i in solid])
        self.assertTrue(any(model.shape_label[i].startswith("bank/") for i in solid))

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

    def test_one_palm_edit_reaches_cad_and_newton(self):
        arm = replace(ARM, fingers=replace(ARM.fingers, lane=0.011))
        model = build(arm)
        steps = cad.script(arm, three_finger=True)["commands"]
        pins = {
            s["params"]["name"]: s["params"]["at"]
            for s in steps
            if s["command"] == "joint.as_built"
        }
        for name, z in (("thumb", 0), ("splay", 11), ("middle_splay", -11)):
            self.assertEqual(pins[name]["point"][2] - pins["thumb"]["point"][2], z)
            i = model.joint_label.index(name)
            self.assertAlmostEqual(model.joint_X_p.numpy()[i, 2] * 1000, z, places=5)
            np.testing.assert_allclose(model.joint_axis.numpy()[i], pins[name]["z"])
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
            self.assertEqual(len(mesh._solid(rotor[0]).decompose()), 1)
        with self.assertRaises(ValueError):
            build(ARM, attached=False, payload=0.2)

    def test_pads_share_a_pinch_point_and_splay_symmetrically(self):
        model = build(ARM)
        state = model.state()
        drive = grasp.Drive(ARM)
        q = model.joint_q.numpy()
        q[:] = 0
        for opening, splay in ((0, 0), (25, 0), (25, 18), (50, 18)):
            for k, v in zip(
                grasp.AXES,
                drive.pose(*np.radians([opening, opening, splay])),
                strict=True,
            ):
                q[model.joint_label.index(k)] = v
            model.joint_q.assign(q)
            newton.eval_fk(model, model.joint_q, model.joint_qd, state)
            poses = state.body_q.numpy()
            thumb, index, middle = [
                point(
                    poses[model.body_label.index(k)],
                    np.array(grasp.tip(ARM.fingers, side, lane)),
                )
                for k, side, lane in zip(
                    tripod.DIGITS, (1, -1, -1), (0, 1, -1), strict=True
                )
            ]
            np.testing.assert_allclose(index[:2], middle[:2], atol=1e-6)
            self.assertAlmostEqual((index[2] + middle[2]) / 2, thumb[2], places=6)
            if not opening:
                np.testing.assert_allclose(thumb, index, atol=1e-6)
            else:
                self.assertGreater(thumb[1] - index[1], 0.06)
            if splay:
                self.assertGreater(index[2] - middle[2], 0.04)

    def test_payload_is_a_solid_ball_at_the_moving_tip(self):
        model = build(ARM, payload=1.0)
        shape = model.shape_label.index("caption/1.0kg")
        jaw = model.body_label.index("thumb")
        self.assertEqual(model.shape_body.numpy()[shape], jaw)
        self.assertEqual(model.shape_type.numpy()[shape], newton.GeoType.SPHERE)
        radius = model.shape_scale.numpy()[shape, 0]
        self.assertAlmostEqual(radius, 0.025)
        tip = grasp.tip(ARM.fingers)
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
            inertia[1][1]
            + 0.4 * radius**2
            + mass / (mass + 1) * ((tip[0] - com[0]) ** 2 + (tip[2] - com[2]) ** 2)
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
            + ARM.fingers.station
            + ARM.fingers.proximal,
            places=3,
        )
        self.assertAlmostEqual(
            jaw[2],
            ARM.arm.shoulder_height
            + parts.assembly(ARM, mounted=True)[1][0].at[2]
            + ARM.links["elbow_hub"].end[2],
            places=3,
        )

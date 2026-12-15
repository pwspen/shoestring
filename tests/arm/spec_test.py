import tempfile
import unittest
from dataclasses import replace
from pathlib import Path

from robot.arm import spec


def load_text(text: str) -> spec.Arm:
    with tempfile.NamedTemporaryFile("w", suffix=".toml", delete=False) as file:
        file.write(text)
    return spec.load(Path(file.name))


class SpecTest(unittest.TestCase):
    def test_default_arm(self):
        arm = spec.load()
        self.assertEqual([j.name for j in arm.joints][-1], "gripper")
        self.assertEqual(len(arm.index), 7)
        self.assertAlmostEqual(arm.reach, 1.23, places=2)
        self.assertEqual(arm.link_of(arm.joints[1]).end, (0.51, 0.0, 0.0))
        for joint in arm.joints:
            self.assertLess(joint.range[0], joint.range[1])
        kinds = [h.kind for link in arm.links.values() for h in link.hubs]
        self.assertEqual(kinds, ["shoulder", "elbow", "fork", "socket", "yoke"])

    def test_turret_motor(self):
        motor = spec.load().motors["gim8108"]
        self.assertEqual((motor.driver, motor.voltage), ("MKS XDrive Mini", 48))
        self.assertEqual((motor.peak, motor.continuous), (22, 7.5))
        self.assertEqual(motor.max_rpm, 320)
        curve = motor.torque_curve
        self.assertEqual((curve[0], curve[-1]), ((0, 22), (204, 0)))
        for invalid in (
            (),
            curve[1:],
            curve[:-1],
            (curve[0], *curve),
            ((0, 22), (1, 23), (2, 0)),
        ):
            with self.subTest(curve=invalid), self.assertRaises(spec.SpecError):
                replace(motor, torque_curve=invalid)
        with self.assertRaises(spec.SpecError):
            replace(motor, max_rpm=200)

    def test_rejects_unknown_keys_and_wrong_types(self):
        good = spec.DEFAULT.read_text()
        with self.assertRaisesRegex(spec.SpecError, "unknown key spring"):
            load_text(good.replace("post = ", "spring = ", 1))
        with self.assertRaisesRegex(spec.SpecError, "expected float"):
            load_text(good.replace(f"post = {spec.load().arm.post}", 'post = "17 cm"'))
        with self.assertRaisesRegex(spec.SpecError, "unknown link"):
            load_text(good.replace('link = "jaw"', 'link = "claw"'))
        with self.assertRaisesRegex(spec.SpecError, "two joints before"):
            drive = good[good.index("[joints.drive]") :].split("[[joints]]")[0]
            motor = '\nmotor = "gim8108"\n'
            load_text(good.replace(drive, "").replace(motor, motor + drive, 1))
        with self.assertRaisesRegex(spec.SpecError, "expected 3 values"):
            load_text(good.replace("axis = [0, 0, 1]", "axis = [0, 1]", 1))
        with self.assertRaisesRegex(spec.SpecError, "unknown hub kind"):
            load_text(good.replace('kind = "yoke"', 'kind = "yolk"'))
        with self.assertRaisesRegex(spec.SpecError, "hub at each end"):
            load_text(good.replace(', { x = 0.5736, kind = "yoke" }', ""))

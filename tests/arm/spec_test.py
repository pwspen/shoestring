import tempfile
import unittest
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
        self.assertAlmostEqual(arm.reach, 1.17, places=2)
        self.assertEqual(arm.link_of(arm.joints[1]).end, (0.51, 0.0, 0.0))
        for joint in arm.joints:
            self.assertLess(joint.range[0], joint.range[1])

    def test_rejects_unknown_keys_and_wrong_types(self):
        good = spec.DEFAULT.read_text()
        with self.assertRaisesRegex(spec.SpecError, "unknown key spring"):
            load_text(good.replace("post = 0.10", "spring = 0.10"))
        with self.assertRaisesRegex(spec.SpecError, "expected float"):
            load_text(good.replace("post = 0.10", 'post = "10 cm"'))
        with self.assertRaisesRegex(spec.SpecError, "unknown link"):
            load_text(good.replace('link = "jaw"', 'link = "claw"'))
        with self.assertRaisesRegex(spec.SpecError, "two joints before"):
            load_text(
                good.replace(
                    'name = "shoulder_pan"',
                    'name = "shoulder_pan"\ndrive = { crank = 0.06, offset = -0.04, rod = [0.008, 0.006], rod_end = 0.027 }',
                )
            )
        with self.assertRaisesRegex(spec.SpecError, "expected 3 values"):
            load_text(good.replace("axis = [0, 0, 1]", "axis = [0, 1]", 1))

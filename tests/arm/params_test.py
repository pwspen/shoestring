import unittest

from robot.arm import params as p


class ParamsTest(unittest.TestCase):
    def test_tube_and_lengths(self):
        self.assertAlmostEqual(p.TUBE.mass, 0.128, places=2)  # 6061, 1.5 x 0.035 in
        self.assertAlmostEqual(p.LINK, 0.51, places=3)
        self.assertAlmostEqual(p.REACH, 1.17, places=2)

    def test_chain(self):
        names = [joint.name for joint, _ in p.CHAIN]
        self.assertEqual(len(set(names)), 7)
        self.assertEqual(names[-1], "gripper")
        self.assertEqual(p.JOINTS["wrist_flex"], 4)
        for joint, _ in p.CHAIN:
            self.assertLess(joint.range[0], joint.range[1])
            if joint.coupled:
                self.assertIn(joint.coupled, p.JOINTS)

    def test_gravity_balance(self):
        # Shoulder spring carries everything, elbow spring only the forearm chain.
        self.assertGreater(p.SHOULDER_SPRING, p.ELBOW_SPRING)
        self.assertLess(p.SHOULDER_SPRING + p.ELBOW_SPRING, p.GIM8108.continuous)

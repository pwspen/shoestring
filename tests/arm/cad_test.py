import json
import unittest

from robot.arm import cad, parts, spec

ARM = spec.load()


class CadTest(unittest.TestCase):
    def test_script(self):
        out = cad.script(ARM)
        json.dumps(out)  # a batch file
        commands = [step["command"] for step in out["commands"]]
        self.assertEqual(commands.count("component.create"), len(ARM.joints) + 1)
        self.assertEqual(commands.count("joint.as_built"), len(ARM.joints))
        # Materials per density: nominal ones plus one per lump with a set mass.
        created = [
            s["params"] for s in out["commands"] if s["command"] == "material.create"
        ]
        self.assertIn("arm motor 1.528", [m["name"] for m in created])  # the servos
        assigned = {
            s["params"]["material"]
            for s in out["commands"]
            if s["command"] == "material.assign"
        }
        self.assertEqual(assigned, {m["name"] for m in created})
        solids = sum(len(parts.solids(ARM, ARM.link_of(j))) for j in ARM.joints)
        self.assertEqual(out["expect"]["bodies"], solids + 1)
        # Three round motors; two tubes and four bracket cores, each with its bore.
        self.assertEqual(commands.count("solid.cylinder"), 3 + 2 * (2 + 4))

    def test_joints_sit_at_the_zero_pose(self):
        joints = [
            s["params"]
            for s in cad.script(ARM)["commands"]
            if s["command"] == "joint.as_built"
        ]
        self.assertEqual(joints[0]["a"], cad.BASE)
        self.assertEqual(joints[1]["at"]["point"], [0.0, 0.0, 120.0])
        self.assertEqual(joints[2]["at"]["point"], [510.0, 0.0, 120.0])
        self.assertEqual(joints[4]["at"]["point"], [1020.0, 0.0, 120.0])
        self.assertEqual(joints[2]["limits"], [[15.0, 135.0]])

import json
import tempfile
import unittest
from pathlib import Path

from robot.arm import cad, parts, spec

ARM = spec.load()


class CadTest(unittest.TestCase):
    def test_script(self):
        out = cad.script(ARM)
        json.dumps(out)  # a batch file
        commands = [step["command"] for step in out["commands"]]
        self.assertEqual(
            commands.count("component.create"), len(ARM.joints) + 3
        )  # base, crank, rod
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
        bodies, hinges = parts.assembly(ARM, closed=True)
        self.assertEqual(out["expect"]["bodies"], sum(map(len, bodies.values())) + 3)
        # The plate and the lime floor cross, 1 m out from the base centre each way.
        floor = [
            s["params"]
            for s in out["commands"]
            if s["params"].get("body_name", "").startswith("base.floor")
        ]
        self.assertEqual(sorted(f["length"] for f in floor), [10.0, 2000.0])
        self.assertTrue(all(f["center"][:2] == [0.0, 0.0] for f in floor))
        # Three round motors; two tubes, four bracket cores and the rod, each with its bore.
        self.assertEqual(commands.count("solid.cylinder"), 3 + 2 * (2 + 4 + 1))
        self.assertEqual(commands.count("joint.as_built"), len(hinges))
        self.assertEqual(commands.count("joint.limits"), len(ARM.joints))
        # Limits come after every joint, so the loop closes at the zero pose first.
        self.assertGreater(
            commands.index("joint.limits"),
            max(i for i, c in enumerate(commands) if c == "joint.as_built"),
        )

    def test_running_the_script_saves_a_design_beside_it(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "arm.json"
            cad.write(ARM, path)
            last = json.loads(path.read_text())["commands"][-1]
        self.assertEqual(last["command"], "file.save_as")
        self.assertEqual(last["params"]["path"], str(path.resolve().with_suffix(".sc")))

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
        lug = next(j for j in joints if j["name"] == "elbow_flex_lug")
        self.assertEqual(
            lug["at"]["point"], [450.0, -40.0, 120.0]
        )  # behind the elbow, beside the arm

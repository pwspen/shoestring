"""Measured stack datums and native SolidCraft registration."""

import unittest

from robot.arm import catalog, xdrive_cad


class XDriveCadTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.steps = xdrive_cad.script()["commands"]

    def entries(self, key):
        return [s["params"] for s in self.steps if s["command"] == key]

    def test_datums(self):
        p = catalog.load().xdrive_mini
        self.assertEqual(
            (p.width, p.depth, p.height, p.mass), (0.055, 0.05, 0.023, 0.065)
        )
        self.assertAlmostEqual(p.plate + p.spacer, 0.0045)
        self.assertAlmostEqual(p.plate + p.spacer - p.encoder, 0.0035)
        params = {s["name"]: s["expression"] for s in self.entries("parameters.add")}
        self.assertEqual(params["chipFace"], "boardZ - encoder")
        self.assertEqual(params["terminalTop"], "height - studDrop")
        sensor = next(
            b for b in self.entries("solid.box") if b.get("body_name") == "AS5047"
        )
        self.assertEqual(sensor["center"], [0, 0, "boardZ - encoder/2"])
        self.assertEqual(sensor["height"], "encoder")
        self.assertEqual(
            self.entries("document.metadata.set")[0]["values"]["org.robot.xdrive"][
                "assembly_mass_g"
            ],
            65,
        )

    def test_shared_hole_locations(self):
        cylinders = self.entries("solid.cylinder")
        studs = [
            b["base"][:2]
            for b in cylinders
            if b.get("body_name", "").startswith("Stud ")
        ]
        self.assertEqual(len({tuple(p) for p in studs}), 6)
        for body in ("Mini PCB", "Heat spreader"):
            self.assertCountEqual(
                studs,
                [
                    b["base"][:2]
                    for b in cylinders
                    if b.get("targets") == [body] and b["diameter"] == "bore"
                ],
            )
        self.assertCountEqual(
            studs, [b["center"] for b in self.entries("sketch.polygon.circumscribed")]
        )
        self.assertEqual(len(self.entries("sketch.slot.center_to_center")), 4)

    def test_native_component_membership(self):
        self.assertFalse(self.entries("file.insert_mesh"))
        bodies = [
            s["params"]["body_name"]
            for s in self.steps
            if s["params"].get("operation") == "new"
        ]
        self.assertEqual(len(set(bodies)), len(bodies))
        for op in ("component.move_bodies", "appearance.assign"):
            self.assertCountEqual(
                bodies, [name for group in self.entries(op) for name in group["bodies"]]
            )

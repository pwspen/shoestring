"""Registration, editable features and colors in the installed CAD script."""

import json
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import numpy as np
import trimesh

from robot.arm import cad, installed_cad, integrated, spec
from robot.arm.solid import WORLD


class InstalledCadTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        path = Path(tmp.name) / "arm.json"
        cls.arm = spec.active()
        installed_cad.write(cls.arm, path, build=False)
        cls.commands = json.loads(path.read_text())["commands"]

    def entries(self, key):
        return [s["params"] for s in self.commands if s["command"] == key]

    def test_only_optimized_parts_are_meshes(self):
        bodies, hinges, _ = integrated.cad_assembly(self.arm)
        origins = cad.component_origins(hinges, WORLD)
        imports = self.entries("file.insert_mesh")
        self.assertEqual(
            {p["name"] for p in imports}, {"Shoulder lift", "Elbow fork", "Rotor 01"}
        )
        groups = self.entries("joint.rigid_group")
        for p in imports:
            path = Path(p["path"])
            component = "elbow_hub" if path.stem == "drum" else "upper_arm"
            self.assertIn({"occurrences": [component + ":1", p["name"] + ":1"]}, groups)
            self.assertEqual(p["up"], "z")
            obj = trimesh.load_scene(path).to_geometry()
            source = next(s for s in bodies[component] if s.name == path.stem)
            np.testing.assert_allclose(
                obj.vertices, source.visual.vertices + origins[component], atol=1e-7
            )
            self.assertTrue(obj.is_volume)
            self.assertIsNotNone(obj.visual.material.baseColorFactor)
            if path.stem == "lift":
                self.assertAlmostEqual(obj.volume * 1e9, 141587.47, places=1)

    def test_native_parts_are_colored_and_assigned(self):
        members = [
            n for p in self.entries("component.move_bodies") for n in p["bodies"]
        ]
        colors = [n for p in self.entries("appearance.assign") for n in p["bodies"]]
        native = [
            p["body_name"]
            for s in self.commands
            if (p := s["params"]).get("operation") == "new"
        ]
        self.assertCountEqual(members, colors)
        self.assertCountEqual(native, members)
        self.assertEqual(len(set(native)), len(native))
        for name in (
            "hand.frame",
            "thumb.thumb TPU",
            "pair.fork TPU",
            "turret.turret",
            "base.pan bridge",
            "pinion.pinion",
        ):
            self.assertIn(name, members)
        self.assertEqual(self.entries("solid.sweep")[0]["targets"], ["pinion.pinion"])
        self.assertEqual(
            self.entries("joint.motion_link"),
            [{"a": "elbow_flex", "b": "pinion_turn", "ratio": 2}],
        )

    def test_optional_local_save_stays_out_of_device_script(self):
        def run(command, check):
            self.assertTrue(check)
            self.assertEqual(command[:2], [cad.CLI, "run"])
            script = json.loads(Path(command[2]).read_text())
            self.assertEqual(script["commands"][-1]["command"], "file.save_as")
            self.assertEqual(
                script["commands"][-1]["params"]["path"], str(path.with_suffix(".sc"))
            )

        with (
            tempfile.TemporaryDirectory() as tmp,
            mock.patch.object(installed_cad.shutil, "which", return_value=cad.CLI),
            mock.patch.object(installed_cad.subprocess, "run", side_effect=run) as cli,
        ):
            path = Path(tmp).resolve() / "custom.json"
            installed_cad.write(self.arm, path)
            cli.assert_called_once()
            self.assertNotIn("file.save_as", path.read_text())

    def test_preview_has_importable_materials(self):
        scene = integrated.scene(self.arm, *self.arm.trio.preview_pose)
        glb = scene.export(file_type="glb")
        data = json.loads(glb[20 : 20 + int.from_bytes(glb[12:16], "little")])
        self.assertGreater(len(data["materials"]), 3)
        for mesh in data["meshes"]:
            for primitive in mesh["primitives"]:
                self.assertIn("material", primitive)

    def test_cord_follows_both_tangencies(self):
        origins = cad.component_origins(integrated.assemble(self.arm)[1], WORLD)
        origin = 1000 * np.array(origins["upper_arm"])
        route = (
            1000 * integrated.route(self.arm, self.arm.trio.preview_pose[1]) + origin
        )
        ends = np.flatnonzero(np.linalg.norm(np.diff(route, axis=0), axis=1) > 100)
        strands = [
            p
            for p in self.entries("solid.cylinder")
            if p["name"].startswith("upper_arm.strand")
        ]
        self.assertEqual(len(strands), 2)
        for p, i in zip(strands, ends, strict=True):
            np.testing.assert_allclose(p["base"], route[i])
            np.testing.assert_allclose(
                p["base"] + np.array(p["axis"]) * p["height"], route[i + 1]
            )

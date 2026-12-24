"""HOLD trials use the actual split frames, including the guided fold."""

import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import trimesh
from manifold3d import Manifold as M

from robot.arm import cad, catalog, mesh, spec, tripod
from robot.arm.split import check
from robot.arm.turned import _geometry
from robot.arm.vision import bench, export, inertia, install, profiles, sight
from robot.arm.vision.harness import bow, length
from robot.arm.vision.model import Pose, Study, guided
from robot.arm.vision.sweep import installed, sweep


class VisionTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.study = Study(spec.load(split=True))
        v = cls.study.v
        cls.poses, cls.loom = installed(cls.study, v.working, v.stations[v.station])

    def test_main_arm_uses_the_trial_geometry_once(self):
        arm = self.study.arm
        bodies, _ = cad.assembly(arm, three_finger=True)
        bare, _ = tripod.assembly(arm, cameras=False)
        standard, _ = tripod.assembly(spec.load())
        for group in (bare, standard, self.study.bodies):
            self.assertFalse(
                any(
                    isinstance(p, install.CameraPart) for g in group.values() for p in g
                )
            )
        for link, prefix, cam in zip(
            ("hand", "hand", "forearm"),
            ("uvc_upper_", "uvc_lower_", "a010_"),
            self.loom.cams,
            strict=True,
        ):
            pieces = [p for p in bodies[link] if p.name.startswith(prefix)]
            self.assertEqual(sum(p.printed for p in pieces), 2)
            for p in pieces:
                key = p.name.removeprefix(prefix).replace("_", " ")
                if not key.startswith("ears"):
                    self.assertIs(mesh._solid(p), cam.parts[key][0])
                # Portable profiles and detailed printable meshes have equal volume.
                proxy = _geometry(tuple(profiles.profiles(p)))
                self.assertAlmostEqual(proxy.volume(), p.volume, delta=p.volume * 0.002)
            if link == "hand":
                board = {"board", "plug", "barrel", "glass"}
                mass = sum(
                    p.mass for p in pieces if p.name.removeprefix(prefix) in board
                )
                self.assertAlmostEqual(mass, catalog.load().cameras.module_mass)
        for link, count in (("hand", 2), ("forearm", 2)):
            lengths = {
                p.name: p.size[1] for p in bare[link] if p.name.endswith("_shank")
            }
            extra = [
                p.size[1] - lengths[p.name]
                for p in bodies[link]
                if p.name in lengths and p.size[1] != lengths[p.name]
            ]
            np.testing.assert_allclose(extra, [arm.vision.web] * count)

    def test_installed_inertia_and_supported_leads(self):
        arm = self.study.arm
        for lift, fold, pitch in ((0, 0, 0), (18, 18, 0), (80, 150, -40)):
            before, changes = inertia.comparison(arm, lift=lift, fold=fold, pitch=pitch)
            hand, fore = changes["hand"], changes["forearm"]
            if pitch == 0:
                self.assertLess(before[3], 0.00031)
            self.assertAlmostEqual(hand[0] + fore[0], 0.05715, places=5)
            self.assertTrue((hand[1] > 0).all())
            np.testing.assert_array_equal(fore[1][4:], [0, 0])
            after = before + hand[1] + fore[1]
            np.testing.assert_allclose(
                after[1:4], check.measures(arm, lift, fold, pitch)["inertia"]
            )
        leads = list(inertia.supported(self.loom, self.study.frames(Pose()), range(3)))
        hand_load = sum(m for link, m, *_ in leads if link == "hand")
        self.assertAlmostEqual(hand_load, 0.00468, places=5)
        self.assertAlmostEqual(sum(m for _, m, *_ in leads), 0.03785, places=5)

    def test_focus_options_preserve_target_and_angle(self):
        s = self.study
        for d in s.v.focus:
            a, b = s.pair(d)
            self.assertAlmostEqual(a.axis @ b.axis, 0)
            self.assertAlmostEqual(np.linalg.norm(a.eye - b.eye), d * np.sqrt(2))
            for cam in (a, b):
                np.testing.assert_allclose(cam.eye + cam.axis * d, s.pinch, atol=1e-12)
                self.assertAlmostEqual(cam.axis @ cam.lead, 0)

    def test_direct_mounts(self):
        mass = 0
        for cam in self.loom.cams:
            parts = dict(cam.shapes())
            sockets = [k for k in parts if k.endswith("socket")]
            self.assertEqual(sockets, ["root socket", "tip socket"])
            self.assertFalse({"tray", "rail", "lock", "spine", "mast"} & parts.keys())
            for key in sockets:
                mass += parts[key].volume() * self.study.arm.materials["petg"].density
                for k, shape in parts.items():
                    if k != key:
                        self.assertLess((parts[key] ^ shape).volume(), 1e-12, (key, k))
            contact = "bond" if cam.lead is not None else "ears"
            self.assertAlmostEqual(
                parts[contact].min_gap(parts["tip socket"], 0.001), 0
            )
        # Keep all six printed ends below 30 g even at solid PETG density.
        self.assertLess(mass, 0.030)

    def test_socket_flats_stops_and_bolt_access(self):
        for cam in self.loom.cams:
            pair = cam.pair
            s = pair.socket
            shapes = bench.on_table(cam)
            tube = shapes["tube"][0]
            np.testing.assert_allclose(
                tube.bounding_box(),
                [0, -0.004, 0.0026, pair.length, 0.004, 0.0106],
                atol=1e-8,
            )
            for side, stop, direction in (("root", 0, 1), ("tip", pair.length, -1)):
                body = shapes[side + " socket"][0]
                self.assertAlmostEqual(bench.footprint(body) * 1e6, 171, places=4)
                # Approach along a line through the end wall of the nominal tube.
                hits = body.ray_cast(
                    [stop + direction * 0.025, 0.0035, s.base],
                    [stop - direction * 0.02, 0.0035, s.base],
                )
                self.assertAlmostEqual(hits[0].position[0], stop)
                for part in ("socket", "bolt", "nut"):
                    solid = shapes[side + " " + part][0]
                    self.assertLess((solid ^ tube).volume(), 1e-12)
                # Same-side 7 mm driver path at both ends, horizontal above the bench.
                at = [
                    stop + direction * s.seat / 2,
                    pair.head_side * s.width / 2,
                    s.base + s.bolt_height,
                ]
                reach = (
                    M.cylinder(0.05, 0.0035)
                    .rotate([-90 * pair.head_side, 0, 0])
                    .translate(at)
                )
                for name, m in cam.shapes():
                    if name != side + " bolt":
                        self.assertLess((reach ^ pair.bench(m)).volume(), 1e-12, name)

    def test_socket_exports(self):
        with TemporaryDirectory() as folder:
            path = Path(folder)
            bench.write(self.loom, path)
            self.assertEqual(
                len(trimesh.load_scene(path / "alignment.glb").geometry), 21
            )
            files = list(path.glob("*.stl"))
            self.assertEqual(len(files), 9)
            for file in files:
                part = trimesh.load_mesh(file)
                self.assertTrue(part.is_volume, file.name)
                self.assertEqual(part.body_count, 1)
                self.assertAlmostEqual(part.bounds[0, 2], 0, places=5)

    def test_board_orientation_from_lens_side(self):
        for cam in self.loom.cams[:2]:
            # With the plug at the bottom, the optical axis is 6 mm
            # from the right and top edges of the 14.9 by 35.1 mm board.
            board = dict(cam.shapes())["board"].to_mesh()
            points = board.vert_properties[:, :3] - cam.eye
            right = np.cross(-cam.lead, cam.axis)
            np.testing.assert_allclose(
                [(points @ right).max(), (points @ cam.lead).min()],
                [0.006, -0.006],
                atol=1e-7,
            )

    def test_visibility_changes_with_fingers_and_pitch(self):
        s = self.study
        d = s.v.working
        self.assertEqual(sight.stereo(s, d, Pose(opening=0.5))[0], 81)
        self.assertLess(sight.stereo(s, d, Pose())[0], 20)
        cam = self.loom.cams[2]

        def seen(pitch):
            return sight.depth_view(
                s, cam, Pose(pitch=pitch, opening=0.5), s.v.approach
            )[0]

        self.assertEqual(seen(0), 81)
        self.assertLess(seen(-40), seen(0))

    def test_fixed_post_crosses_tendons(self):
        s = self.study
        fixed, rolling = sight.post_gaps(
            s, s.v.stations[s.v.station], self.loom.cams[2]
        )
        self.assertAlmostEqual(fixed[0], 0)
        self.assertGreater(rolling[0], 0.004)

    def test_slack_and_fold(self):
        s = self.study
        folded = guided(s.arm, s.arm.split.lift, s.arm.split.command[1])
        self.assertIn(folded, self.poses)
        self.assertEqual(folded.opening, 0)
        self.assertEqual(folded.pitch, s.arm.split.pitch)
        for p in [Pose(), Pose(pitch=-60), folded]:
            f = s.frames(p)
            for i in range(3):
                a, b = self.loom.anchors(f, i)[:2]
                budget = self.loom.budget[i, 0]
                path = bow(a, b, f["forearm"][1].apply(s.v.bows[i]), budget)
                self.assertAlmostEqual(length(path), budget)
                np.testing.assert_allclose(path[[0, -1]], [a, b], atol=1e-12)
        checks = sweep(
            s,
            [folded, Pose(pitch=-60, opening=0.5), Pose(pitch=80, opening=0.5)],
            self.loom,
        )
        for label, rows in checks.items():
            self.assertGreater(min(rows)[0], 0, label)

    def test_inspection_mesh(self):
        scene = export.scene(self.study, self.loom, Pose(opening=0.5), detail=True)
        self.assertTrue(
            {"top board", "bottom barrel", "A010 case", "A010 tube"}
            <= scene.geometry.keys()
        )
        self.assertNotIn("optical axis 2", scene.geometry)
        self.assertTrue(scene.export(file_type="glb").startswith(b"glTF"))

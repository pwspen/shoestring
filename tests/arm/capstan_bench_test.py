import tempfile
import unittest
from math import cos, sin, tau
from pathlib import Path
from zipfile import ZipFile

import numpy as np
import trimesh
from scipy.spatial import cKDTree

from robot.arm import bench, capstan_bench
from robot.arm import bench_drive as drive
from robot.arm import bench_support as mount
from robot.arm.bench_axle import AXLE


class Transmission(unittest.TestCase):
    def test_tracking(self):
        for side in (-1, 1):
            small, large = [drive.Track(side, index) for index in (1, 2)]
            for degree in range(-90, 91):
                output = degree / 360
                contact = []
                for track in (small, large):
                    wrap = track.turns(output)
                    self.assertGreaterEqual(wrap, 1.7 if track == small else 0.25)
                    # Measure from the pinion midpoint or drum anchor.
                    angle, z = track.point(track.turns(0) - wrap)
                    angle += tau * output * 2 / track.wheel
                    self.assertAlmostEqual(angle, side * drive.ANGLE)
                    contact.append(
                        [track.radius * cos(angle), track.radius * sin(angle), z]
                    )
                dx, dy, dz = np.subtract(*contact)
                dx -= drive.DISTANCE
                self.assertAlmostEqual(dx * cos(angle) + dy * sin(angle), 0)
                self.assertAlmostEqual(
                    dz / drive.SPAN, side * drive.LEAD / (tau * small.radius)
                )
                self.assertAlmostEqual(
                    small.turns(output) + 2 * large.turns(output), drive.HALF_WRAP + 1
                )

    def test_continuous_helix(self):
        upper, lower = (drive.Track(side, 1) for side in (1, -1))
        self.assertGreaterEqual(drive.LEAD - 2 * drive.GROOVE, 0.49)
        self.assertGreater(drive.GROOVE, drive.LINE / 2)
        for output in np.linspace(-drive.LIMIT, drive.LIMIT, 101):
            total = upper.turns(output) + lower.turns(output)
            self.assertAlmostEqual(total, 2 * drive.HALF_WRAP)
            # The lower tangent must land on the very same cut as the upper.
            a, z = upper.point(total - 2 * output)
            b, w = lower.point(2 * output)
            self.assertAlmostEqual(a - b, 5 * tau)
            self.assertAlmostEqual(z, w)
            self.assertGreater(min(w - drive.MID + 10, drive.MID + 10 - z), drive.LINE)
        pinion = drive.pinion()
        for x, y in bench.circle(6, bench.MOTOR.output_holes.circle * 500):
            self.assertTrue((pinion ^ drive.pin(x, y, -1, 1.5, 42)).is_empty())
            self.assertTrue((pinion ^ drive.pin(x, y, bench.SEAT, 3.5, 40)).is_empty())

    def test_anchor_and_track_spacing(self):
        tracks = []
        for side in (-1, 1):
            track = drive.Track(side, 2)
            turns = np.linspace(-drive.LIMIT, track.turns(0), 4001)
            a, z = track.point(turns)
            tracks.append(
                np.column_stack([track.radius * np.cos(a), track.radius * np.sin(a), z])
            )
            # Leave stock around the radial port, including under the ticks.
            self.assertGreater(
                min(z.min() - drive.REAR, drive.FACE - z.max()), 1.35 + 0.7
            )
            self.assertGreater(abs(z[-1] - drive.MID), 5.2 + 1.35)
        self.assertGreater(cKDTree(tracks[0]).query(tracks[1])[0].min(), 2.7)

    def test_stack_and_swing(self):
        self.assertIn(0.030, drive.M4.lengths)
        self.assertGreaterEqual(30 - AXLE.clamp_width, drive.M4.nut[1] * 1000 + 1.6)
        self.assertGreater(drive.AXIS - bench.BORE / 2 - drive.SHAFT_END, 1)
        self.assertEqual(drive.FACE - drive.REAR - AXLE.width, 23)
        self.assertIn(0.016, drive.M4.lengths)
        self.assertGreater(drive.AXIS - bench.BORE / 2, drive.LENGTH)
        # Rear envelope of the existing tie clamp also clears the motor.
        self.assertGreater(drive.AXIS - 25.5, drive.LENGTH)
        for d in (*mount.SLEEVES, drive.M4.head[0] * 1000):
            self.assertTrue(90 < mount.limit(d) < 0.28 * 360)
        support = mount.support()
        self.assertEqual(
            support.bounding_box()[1], bench.stand().solid.bounding_box()[1]
        )
        # Full rotating rim and saddle envelopes versus bracket and pointer.
        self.assertTrue((support ^ drive.pin(0, 0, drive.REAR, 51, 60)).is_empty())
        self.assertGreater(80, drive.RADIUS * 2 + drive.LINE / 2)
        self.assertGreater(drive.DISTANCE, 80 + 62)
        for angle in range(-90, 91):
            for side in (-1, 1):
                rad = tau * (110 * side + angle) / 360
                x, y = mount.STOP * sin(rad), -mount.STOP * cos(rad)
                self.assertGreater(
                    np.hypot(x, y + mount.STOP), 4.5 + max(mount.SLEEVES) / 2
                )
                self.assertGreater(np.hypot(x, y), 17 + 4.5)

    def test_rib_roots(self):
        support = mount.support()
        for side in (-1, 1):
            x = side * 14.5
            # Full web through each interface, then >1 mm flare per
            # side within 0.5 mm of the upright and the foot.
            for width, depth in [(7, 4), (9, 0.5)]:
                upright = drive.box(x, -40, -12 - depth, width, 36, depth + 1)
                foot = drive.box(x, -68, -58, width, depth * 2, 36)
                self.assertTrue((upright - support).is_empty())
                self.assertTrue((foot - support).is_empty())

    def test_fixed_shaft(self):
        shaft = drive.pin(0, 0, drive.SHAFT_END - 100, 4, 100)
        for bracket in (mount.support(), mount.shaft_gauge()):
            self.assertTrue((shaft ^ bracket).is_empty())
            for z in AXLE.screws:
                screw = (
                    drive.pin(0, 0, -12, 2, 30).rotate((0, 90, 0)).translate((0, 11, z))
                )
                self.assertTrue((bracket ^ screw).is_empty())
                self.assertTrue((shaft ^ screw).is_empty())
        for two_line in (False, True):
            drum = drive.drum(two_line)
            self.assertTrue((drum ^ shaft).is_empty())
            # Push both bearings in from opposite ends and stop at the shoulders.
            for start, depth, sign in [(0, 15, 1), (31, 43, -1)]:
                plug = drive.pin(0, 0, start, 11, depth)
                self.assertTrue((drum ^ plug).is_empty())
                self.assertGreater((drum ^ plug.translate((0, 0, sign))).volume(), 100)
            collar = drive.pin(0, 0, drive.COLLAR_START, 8, 8)
            key = drive.pin(0, 0, 8, 2, 70).rotate((-90, 0, 0)).translate((0, 0, 44))
            self.assertTrue((drum ^ (collar + key)).is_empty())

    def test_two_line_tracking(self):
        for side in (-1, 1):
            small, large = [drive.Track(side, index, True) for index in (1, 2)]
            for angle in range(-90, 91):
                output = angle / 360
                a, z = small.point(2.5 - small.turns(output))
                b, w = large.point(0.5 - large.turns(output))
                self.assertAlmostEqual(a + 2 * tau * output, side * drive.ANGLE)
                self.assertAlmostEqual(b + tau * output, side * drive.ANGLE)
                self.assertAlmostEqual(z, 20 + side * 6 - 5 * output)
                self.assertAlmostEqual((z - w) / drive.SPAN, side * 2.5 / (tau * 25))
                self.assertTrue(11.5 < w < 34.5)

    def test_sliding_nuts_and_tube(self):
        saddle = drive.clamp(False)
        cap = drive.clamp(True)
        tube = drive.pin(0, 0, -30, bench.spec.load().tube.outer * 500, 60)
        tube = tube.rotate((-90, 0, 0)).translate((0, 0, drive.AXIS))
        self.assertTrue(((saddle + cap) ^ tube).is_empty())
        flat, height = np.multiply(drive.M4.nut, 1000)
        # Rectangular swept envelopes include the nut corners along insertion.
        for side in (-1, 1):
            for y in (-12, 12):
                x = side * 26
                slot = drive.box(x + side * 5, y, drive.AXIS - 8.8, 18.2, flat, height)
                self.assertTrue((slot ^ saddle).is_empty())
                bolt = drive.pin(x, y, drive.AXIS + 6 - 16, drive.M4.diameter * 500, 16)
                self.assertTrue((bolt ^ (saddle + cap)).is_empty())
        stop = drive.pin(0, -mount.STOP, -17, 2, 16)
        self.assertTrue((mount.support() ^ stop).is_empty())
        stop_slot = drive.box(13, -mount.STOP, -9.3, 34.2, flat, height)
        self.assertTrue((mount.support() ^ stop_slot).is_empty())

    def test_pack(self):
        with tempfile.TemporaryDirectory() as folder:
            with ZipFile(capstan_bench.write(Path(folder))) as pack:
                self.assertIsNone(pack.testzip())
                self.assertIn("assembly-two-line.glb", pack.namelist())
                for name in (
                    "bearing-gauge",
                    "shaft-gauge",
                    "pinion-two-line",
                    "drum-two-line",
                    "pinion",
                    "drum",
                    "support",
                    "cap",
                    "lug",
                    "spacer",
                    "tie-base",
                    "tie-eye",
                    "stand",
                ):
                    self.assertIn(name + ".stl", pack.namelist())
            section = trimesh.load_scene(Path(folder) / "axle-section.glb")
            for name in ("608 0", "608 1", "shaft collar", "4138N79 fixed shaft"):
                self.assertIn(name, section.graph.nodes)
            view = trimesh.load_scene(Path(folder) / "assembly.glb")
            self.assertIn("cord", view.graph.nodes)
            self.assertIn("lever", view.graph.nodes)

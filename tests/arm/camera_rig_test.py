import tempfile
import unittest
from math import atan2, degrees
from pathlib import Path

import numpy as np
import trimesh

from robot.arm import camera_rig as rig


def meets(a, b):
    return (a ^ b).volume() > 1e-6


class CameraRigTest(unittest.TestCase):
    def test_board_fits_and_is_held_by_its_edges(self):
        board, head, clamp = rig.camera(), rig.head(), rig.clamp()
        self.assertFalse(meets(board, head))
        self.assertFalse(meets(board, clamp))
        self.assertFalse(meets(head, clamp))
        # Pushed back or forwards 0.1 mm it lands on the tray or the clamp.
        self.assertTrue(meets(board.translate([0, -0.1, 0]), head))
        self.assertTrue(meets(board.translate([0, 0.1, 0]), clamp))
        for x in (-0.3, 0.3):
            self.assertTrue(meets(board.translate([x, 0, 0]), head))
        # It slides straight in from the front with the clamp off.
        for y in np.linspace(0, 20, 21):
            self.assertFalse(meets(board.translate([0, y, 0]), head))

    def test_tall_parts_clear_the_clamp(self):
        s = rig.stock()
        (x0, x1), (z0, z1), (_, front) = rig.edges()
        parts = rig.box(
            (x0 + rig.SEAT, x1 - rig.SEAT), (front, front + s.plug[2]), (z0, z1)
        )
        self.assertFalse(meets(parts, rig.clamp()))

    def test_every_screw_passes_and_reaches_its_nut(self):
        s = rig.stock()
        for length in rig.SCREWS:
            swivel = rig.swivel_screw(length)
            for at in (rig.NEAR, 50, rig.FAR):
                for side in (-1, 1):
                    self.assertFalse(
                        meets(swivel.translate([side * at, 0, 0]), rig.rail())
                    )
            self.assertFalse(meets(swivel, rig.head()))
            self.assertFalse(meets(swivel, rig.camera()))
            self.assertGreater(swivel.bounding_box()[5], rig.FLOOR + s.nut)
            clamp = rig.clamp_screws(length)
            for part in (rig.head(), rig.clamp(), rig.camera()):
                self.assertFalse(meets(clamp, part))
            nut_back = rig.edges()[2][0] - rig.RELIEF - rig.WEB + 1.2 + 0.2
            self.assertLess(clamp.bounding_box()[1], nut_back)
            grip_screw = rig.rod(3, (-length, 0), y=rig.GRIP_BOLT)
            self.assertFalse(meets(grip_screw, rig.rail() + rig.grip()))
            self.assertLessEqual(rig.THICK + rig.GRIP_FLOOR + s.nut, length)

    def test_screws_stay_reachable(self):
        key = rig.rod(8, (-90, -rig.THICK - 2))
        for side in (-1, 1):
            self.assertFalse(meets(key.translate([side * rig.NEAR, 0, 0]), rig.grip()))
        for x, z in rig.ears():
            driver = rig.along_y(rig.rod(6, (0, 80)), x, 4, z)
            self.assertFalse(
                meets(driver, rig.head() + rig.rail() + rig.camera() + rig.clamp())
            )

    def test_heads_clear_across_the_whole_range(self):
        head = rig.head() + rig.clamp() + rig.camera() + rig.clamp_screws(20)
        bolts = rig.M()
        for side in (-1, 1):
            bolts += rig.rod(6, (0, 3.5), y=side * rig.GRIP_BOLT)
        fixed = rig.rail() + rig.grip() + bolts
        for spacing in np.linspace(2 * rig.NEAR, 2 * rig.FAR, 12):
            for angle in range(0, 111, 10):
                left, right = (rig.place(head, s, spacing, angle) for s in (-1, 1))
                with self.subTest(spacing=spacing, angle=angle):
                    self.assertFalse(meets(left, right))
                    self.assertFalse(meets(left + right, fixed))

    def test_lens_stays_on_the_swivel_and_sees_past_its_own_mount(self):
        own = rig.head() + rig.clamp() + rig.clamp_screws(20) + rig.swivel_screw(20)
        points = rig.mesh(own).vertices - [0, 0, rig.LENS]
        ahead = points[points[:, 1] > 0.01]
        off = np.degrees(np.arctan2(np.hypot(ahead[:, 0], ahead[:, 2]), ahead[:, 1]))
        self.assertGreater(off.min(), 58)
        self.assertGreater(degrees(atan2(rig.LENS, rig.WIDTH / 2)), 58)
        box = rig.camera().bounding_box()
        self.assertAlmostEqual(box[4], 0, places=4)

    def test_lines_of_sight_meet_at_the_target(self):
        for spacing, angle in ((134, 90), (150, 60), (100, 40)):
            ahead = rig.target(spacing, angle)
            for side in (-1, 1):
                dot = rig.rod(1, (0, 1)).translate([0, np.hypot(spacing / 2, ahead), 0])
                low = np.array(rig.place(dot, side, spacing, angle).bounding_box())
                np.testing.assert_allclose(
                    (low[:2] + low[3:5]) / 2, [0, ahead], atol=0.02
                )
        self.assertAlmostEqual(rig.target(134, 90), 67, places=6)

    def test_rail_marks_read_at_the_disc_edge(self):
        # An engraved mark meets the disc edge when the axis is at 40 mm.
        mark = rig.box((40 + 12 - 0.3, 40 + 12 + 0.3), (3, 7), (-0.5, 0))
        self.assertFalse(meets(mark, rig.rail()))
        self.assertTrue(meets(mark.translate([2.5, 0, 0]), rig.rail()))

    def test_print_poses_need_no_support(self):
        for name in rig.PARTS:
            part = rig.flat(name)
            self.assertTrue(part.is_volume)
            self.assertAlmostEqual(part.bounds[0, 2], 0)
            down = part.face_normals[:, 2] < -0.72
            high = part.triangles_center[:, 2] > 0.01
            # Only short bridges remain: marks, hole roofs, nut pockets, tie slots.
            roofs = trimesh.Trimesh(part.vertices, part.faces[down & high])
            for roof in roofs.split(only_watertight=False):
                self.assertLess(roof.extents[:2].min(), 5, name)
        # Nuts drop into the grip from above while it lies on the bed.
        lying = rig.flat("grip")
        top = lying.bounds[1, 2]
        ups = lying.triangles_center[lying.face_normals[:, 2] > 0.99][:, 2]
        self.assertGreater(np.sum(ups < top - 5), 0)

    def test_plate_fits_the_bed_with_parts_apart(self):
        with tempfile.TemporaryDirectory() as folder:
            whole = trimesh.load_mesh(rig.write(Path(folder)))
        parts = whole.split(only_watertight=False)
        self.assertEqual(len(parts), 6)
        self.assertTrue((whole.bounds[0] >= [2.9, 2.9, -1e-6]).all())
        self.assertTrue((whole.bounds[1][:2] <= 177.1).all())
        for i, a in enumerate(parts):
            for b in parts[i + 1 :]:
                gap = np.maximum(a.bounds[0] - b.bounds[1], b.bounds[0] - a.bounds[1])
                self.assertGreater(gap[:2].max(), 4)


if __name__ == "__main__":
    unittest.main()

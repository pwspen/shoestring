"""Recheck the actual bed-oriented STL and registration against the installed lift."""

import unittest

import numpy as np
import trimesh
from manifold3d import Manifold, Mesh

from robot.arm import integrated, spec
from robot.arm.trio import fork_clamps, fork_fit, installed_fork, links
from robot.arm.trio.layout import P, bolt_y, box, pin


class ForkTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mesh = trimesh.load_mesh(integrated.FORK)
        vertices = cls.mesh.vertices - [0, 0, P.fork_flat]
        cls.part = Manifold(Mesh(vertices.astype("f"), cls.mesh.faces.astype("uint32")))

    def test_print_and_alignment(self):
        self.assertTrue(self.mesh.is_volume)
        self.assertEqual(self.mesh.body_count, 1)
        self.assertTrue(np.all(self.mesh.extents < P.print_volume))
        flat = (self.mesh.triangles[:, :, 2] == 0).all(axis=1)
        self.assertGreaterEqual(self.mesh.area_faces[flat].sum(), np.prod(P.fork_land))
        fork_fit.gauges(self.part)
        arm = spec.active()
        bodies = integrated.cad_assembly(arm)[0]["upper_arm"]
        parts = {
            p.name: p.visual.vertices
            for p in bodies
            if isinstance(p, integrated.Component)
        }
        self.assertAlmostEqual(parts["lift"][:, 1].min(), parts["support"][:, 1].min())
        np.testing.assert_allclose(
            parts["support"].min(axis=0),
            [
                arm.links["upper_arm"].length - (P.support_seat + P.socket) / 1000,
                -P.fork_flat / 1000,
                -self.mesh.bounds[1, 1] / 1000,
            ],
            atol=1e-7,
        )

    def test_four_clamp_bolts_and_open_splits(self):
        for x in links.STATIONS:
            screw = pin(-P.support_seat - x, -links.PINCH, -40, 2, 80)
            self.assertLess((self.part ^ screw).volume(), 1e-4)
        for z in links.SCREWS:
            self.assertLess((self.part ^ bolt_y(17, z, 40)).volume(), 1e-3)
        self.assertLess((self.part ^ box(20, 0, -40, 40, 1.59, 80)).volume(), 1e-4)
        slit = box(-P.support_seat - P.socket / 2, -20, -0.99, P.socket, 40, 1.98)
        self.assertLess((self.part ^ slit).volume(), 1e-4)
        self.assertLess((installed_fork.interfaces() - self.part).volume(), 0.01)

    def test_side_loading_only_on_all_four_screws(self):
        # A full-size nut fits sideways, with bearing material above and below.
        nut = links.nut_tool(7, 3.2).translate((0, 0, 0.2))
        paths = list(fork_clamps.place(nut))
        self.assertEqual(len(paths), 4)
        for path in paths:
            self.assertLess((self.part ^ path).volume(), 1e-4)
        # Both flats of each seated nut must bear against side walls.
        for side in (-1, 1):
            wall = box(side * 4.45, 0, 9, 1.5, 4, 3.6)
            for gauge in fork_clamps.place(wall):
                self.assertLess((gauge - self.part).volume(), 1e-3)
        for start, end, radius in [(-9, -8, 5), (8, 9, 4.2), (12.6, 15, 4.2)]:
            annulus = pin(0, 0, start, radius, end - start) - pin(
                0, 0, start, 2.3, end - start
            )
            for seat in fork_clamps.place(annulus):
                self.assertLess((seat - self.part).volume(), 1e-3)

    def test_slide_rotor_between_jaws_before_installing_axle(self):
        rotor = fork_fit.original("drum")
        for offset in range(0, 90, 2):
            gap = self.part.min_gap(rotor.translate((offset, 0, 0)), 3)
            self.assertGreaterEqual(gap, P.fork_gap, offset)

    def test_inside_blend_and_rotor(self):
        root = box(-55, 0, -links.FRONT, 18, 80, 2 * links.FRONT)
        self.assertGreater((self.part ^ root).volume(), 1000)
        self.assertLess((fork_fit.original("support") ^ root).volume(), 1)
        for angle in (-P.extension, 0, 90, 180, P.rotor_fold):
            for body in fork_fit.moving():
                self.assertGreaterEqual(
                    self.part.min_gap(body.rotate((0, 0, angle)), 3), P.fork_gap
                )

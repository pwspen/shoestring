import unittest

import manifold3d as mf
import numpy as np

from robot.arm import mesh, parts, sheet, spec
from robot.arm.split import bank

ARM = spec.load()
PLATE = sheet.Sheet(
    "plate",
    "al 1.5",
    0.0015,
    2700,
    outline=((0.0, 0.0), (0.1, 0.0), (0.1, 0.05), (0.0, 0.05)),
    corners=0.01,
    holes=(sheet.Hole((0.02, 0.025), 0.006), sheet.Hole((0.08, 0.025), 0.006)),
)
DISC = sheet.Sheet(
    "disc", "al 1.5", 0.0015, 2700, disc=0.05, holes=(sheet.Hole((0.0, 0.0), 0.008),)
)
# Allow for polygonal cutouts removing a large fraction of a plate.
POLYGON = 0.012


def bounds(s: parts.Solid) -> tuple[np.ndarray, np.ndarray]:
    """The box a solid fits in, body frame."""
    if s.sheet:
        centre, size = s.sheet.centre, list(s.sheet.size)
    elif s.shape == "box":
        centre, size = s.at, list(s.size)
    else:
        outer, _, length = s._round
        size = [2 * outer] * 3
        size[parts.AXES[s.axis]] = length
        centre = s.at
    half = np.array(size) / 2
    return np.array(centre) - half, np.array(centre) + half


class ContourTest(unittest.TestCase):
    def test_outline_and_holes_match_the_sheet_area(self):
        for part in (PLATE, DISC):
            with self.subTest(sheet=part.name):
                polygons = mesh.contours(part)
                self.assertEqual(len(polygons), 1 + len(part.holes))
                area = mf.CrossSection(polygons).area()
                self.assertAlmostEqual(area, part.area, delta=POLYGON * part.area)

    def test_every_sheet_of_the_arm(self):
        for name, (_, part) in parts.sheets(ARM).items():
            with self.subTest(sheet=name):
                area = mf.CrossSection(mesh.contours(part)).area()
                self.assertAlmostEqual(area, part.area, delta=POLYGON * part.area)


class PlacedTest(unittest.TestCase):
    def test_sheet_lands_where_placed(self):
        for plane in ("XZ", "XY", "YZ"):
            for mirror in (False, True):
                with self.subTest(plane=plane, mirror=mirror):
                    placed = sheet.Placed(PLATE, plane, 0.03, (0.2, -0.01), mirror)
                    solid = parts.Solid(
                        "s",
                        "box",
                        placed.size,
                        placed.centre,
                        "x",
                        "aluminium",
                        2700,
                        sheet=placed,
                    )
                    [m] = mesh.meshes(ARM, [solid])
                    lo, hi = bounds(solid)
                    np.testing.assert_allclose(m.vertices.min(0), lo, atol=1e-6)
                    np.testing.assert_allclose(m.vertices.max(0), hi, atol=1e-6)
                    volume = PLATE.area * PLATE.thickness
                    self.assertAlmostEqual(m.volume, volume, delta=POLYGON * volume)


class BodyTest(unittest.TestCase):
    def test_form_geometry_depends_only_on_its_sections(self):
        def block(depth, mass):
            section = bank.block(np.zeros(3), bank.X, bank.Y, (0.004, 0.004, depth))
            return bank.form(ARM, "block", [section], mass=mass)

        first = block(0.02, 0.001)
        heavier = block(0.02, 0.002)
        self.assertIs(first.geometry, heavier.geometry)
        self.assertAlmostEqual(heavier.mass, 2 * first.mass)
        longer = block(0.04, 0.001)
        self.assertAlmostEqual(longer.volume / first.volume, 2)

    def test_repeated_forms_reuse_geometry_with_independent_arrays(self):
        def draw(x):
            section = bank.block(
                np.array([x, 0, 0]), bank.X, bank.Y, (0.004, 0.004, 0.02)
            )
            part = bank.form(ARM, "block", [section])
            [result] = mesh.meshes(ARM, [part])
            return result

        first = draw(0)
        hits = mesh._fused.cache_info().hits
        second = draw(0)
        self.assertEqual(mesh._fused.cache_info().hits, hits + 1)
        for field in ("vertices", "indices", "normals"):
            a, b = getattr(first, field), getattr(second, field)
            np.testing.assert_array_equal(a, b)
            self.assertFalse(np.shares_memory(a, b))
        moved = draw(0.01)
        self.assertAlmostEqual(
            moved.vertices[:, 0].min() - first.vertices[:, 0].min(), 0.01
        )

    def test_fork_clears_both_fixed_ears_and_their_fasteners(self):
        bodies, _ = parts.assembly(ARM, closed=True)
        span = ARM.links["upper_arm"].length
        fixed = mf.Manifold.batch_boolean(
            [
                mesh._solid(s).translate((-span, 0, 0))
                for s in bodies["upper_arm"]
                if s.name.startswith("elbow_") or s.name == "tube"
            ],
            mf.OpType.Add,
        )
        fork = mf.Manifold.batch_boolean(
            [mesh._solid(s) for s in bodies["elbow_hub"]], mf.OpType.Add
        )
        self.assertGreater(fork.volume(), 0)
        self.assertGreater(fixed.volume(), 0)
        lo, hi = ARM.joints[ARM.index["elbow_flex"]].range
        for degrees in range(int(lo), int(hi) + 1):
            overlap = fixed ^ fork.rotate((0, degrees, 0))
            self.assertLess(overlap.volume(), 1e-12, degrees)

    def test_bodies_fuse_closed_within_their_solids(self):
        bodies, _ = parts.assembly(ARM, closed=True)
        for name, solids in bodies.items():
            with self.subTest(body=name):
                solids = parts.primitives(solids)
                meshes = mesh.meshes(ARM, solids)
                groups = list(dict.fromkeys((s.material, s.opacity) for s in solids))
                self.assertEqual([(m.material, m.opacity) for m in meshes], groups)
                total = sum(
                    s.sheet.sheet.area * s.sheet.sheet.thickness
                    if s.sheet
                    else s.volume
                    for s in solids
                )
                fused = sum(m.volume for m in meshes)
                self.assertLessEqual(fused, total * (1 + POLYGON))  # overlaps once
                self.assertGreater(fused, 0.8 * total)
                lo = np.min([bounds(s)[0] for s in solids], axis=0)
                hi = np.max([bounds(s)[1] for s in solids], axis=0)
                for m in meshes:
                    self.assertTrue((m.vertices.min(0) >= lo - 1e-6).all())
                    self.assertTrue((m.vertices.max(0) <= hi + 1e-6).all())
                    self.assertEqual(m.indices.shape[1], 3)
                    self.assertLess(m.indices.max(), len(m.vertices))
                    lengths = np.linalg.norm(m.normals, axis=1)
                    np.testing.assert_allclose(lengths, 1.0, atol=1e-3)

    def test_the_forearm_tube_is_its_own_see_through_mesh(self):
        """The tendons run inside the tube, so it fades while the yoke's
        aluminium and every other link stay solid."""
        bodies, _ = parts.assembly(ARM, closed=True)
        faded = ARM.links["forearm"].opacity
        self.assertLess(faded, 1)
        for name, solids in bodies.items():
            with self.subTest(body=name):
                meshes = mesh.meshes(ARM, parts.primitives(solids))
                clear = [m for m in meshes if m.opacity < 1]
                if name != "forearm":
                    self.assertEqual(clear, [])
                    continue
                [tube] = clear
                self.assertEqual((tube.material, tube.opacity), ("aluminium", faded))
                expected = next(s for s in solids if s.name == "tube").volume
                self.assertAlmostEqual(tube.volume, expected, delta=POLYGON * expected)
                solid = [m.material for m in meshes if m.opacity == 1]
                self.assertIn("aluminium", solid)
        guides = [m for m in ARM.bank_model.visuals if m.opacity < 1]
        self.assertTrue(guides)
        self.assertTrue(all(m.opacity == faded for m in guides))
        self.assertTrue(any(m.opacity == 1 for m in ARM.bank_model.visuals))

"""Simulation-only claw. Keep each span convex so contacts follow the
inside of the hook, including the space between the pad and the palm.
"""

import manifold3d as mf

from robot.arm.mesh import SEGMENTS, Mesh, surface
from robot.arm.spec import Arm, Vec


def _disc(station: Vec, width: float) -> mf.Manifold:
    x, y, radius = station
    return mf.Manifold.cylinder(width, radius, radius, SEGMENTS, center=True).translate(
        (x, y, 0)
    )


def meshes(arm: Arm, body: str) -> list[Mesh]:
    """Build both fingers in hinge coordinates, mirrored when closed."""
    c = arm.claw
    fixed = body == "hand"
    shapes = []

    def add(shape: mf.Manifold, material: str = "petg") -> None:
        if fixed:
            shape = shape.mirror((0, 1, 0)).translate((c.palm, 0, 0))
        shapes.append(surface(arm, material, shape))

    pivot = (0.0, 0.0, c.pivot)
    if fixed:
        # A short housing with two cheeks straddling the moving finger.
        length, _, height = c.housing
        add(
            mf.Manifold.cube(c.housing, center=True).translate(
                (length / 2 - c.palm, 0, 0)
            ),
            "motor",
        )
        cheek = mf.Manifold.batch_hull(
            [
                _disc((length - c.palm, 0, c.pivot), c.cheek),
                _disc(pivot, c.cheek),
            ]
        )
        for sign in (-1, 1):
            add(cheek.translate((0, 0, sign * (height - c.cheek) / 2)))
        add(_disc((0, 0, c.pin), height + c.cheek), "aluminium")

    root = _disc(c.root if fixed else pivot, c.width)
    bend = _disc(c.bend, c.width)
    hook = _disc(c.hook, c.width)
    add(mf.Manifold.batch_hull([root, bend]))
    add(mf.Manifold.batch_hull([bend, hook]))

    # A flat seat all the way along the pad, with the free corner at the tip.
    length, thickness, _ = c.pad
    x = arm.claw_tip[0] - length / 2
    seat = mf.Manifold.cube((length, thickness, c.width), center=True)
    add(
        mf.Manifold.batch_hull(
            [hook, _disc(c.nose, c.width), seat.translate((x, 1.5 * thickness, 0))]
        )
    )
    add(mf.Manifold.cube(c.pad, center=True).translate((x, thickness / 2, 0)), "carbon")
    return shapes

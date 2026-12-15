"""Rigid simulation prototype. Build one open-web finger in the closed
position and reflect it across the wrist centreline for the opposite jaw.
"""

import manifold3d as mf

from robot.arm.mesh import SEGMENTS, Mesh, surface
from robot.arm.spec import Arm


def _finger(arm: Arm) -> mf.Manifold:
    c = arm.claw
    tip = arm.claw_tip[0]
    # Work in the plane of motion, with y=0 on the gripping face.
    start, height = c.shoulder
    root = mf.CrossSection.circle(c.pivot, SEGMENTS).translate((0, c.offset))
    base = root + mf.CrossSection(
        [
            [
                (0, c.offset - c.pivot),
                (start, 0),
                (start, height),
                (0, c.offset + c.pivot),
            ]
        ]
    )
    # Shallow V grooves leave flat lands all the way to the nose.
    pitch = (tip - start) / c.teeth
    edge = [(start, 0)]
    for i in range(c.teeth):
        x = start + (i + 0.5) * pitch
        edge.extend([(x - c.groove, 0), (x, c.groove), (x + c.groove, 0)])
    outline = base + mf.CrossSection(
        [[*edge, (tip, 0), (tip, c.nose), (start, height)]]
    )

    # Cut slanted windows between the rails. Intersect the diagonal sides
    # x = x0 + slope * (y - rail) with the taper of the outside rail.
    taper = (height - c.nose) / (tip - start)

    def outer(x: float) -> tuple[float, float]:
        gap = (height - 2 * c.rail - taper * (x - start)) / (1 + taper * c.slope)
        return x + c.slope * gap, c.rail + gap

    windows = []
    spacing = (tip - start - c.rail) / c.windows
    for i in range(c.windows):
        x = start + i * spacing
        end = x + spacing - c.rib
        windows.append([(x, c.rail), (end, c.rail), outer(end), outer(x)])
    cut = mf.CrossSection(windows)
    cut = cut.offset(-c.fillet).offset(c.fillet, quality=SEGMENTS)
    profile = (
        outline - cut - mf.CrossSection.circle(c.pin, SEGMENTS).translate((0, c.offset))
    )
    return profile.extrude(c.width).translate((0, -c.offset, -c.width / 2))


def meshes(arm: Arm, body: str) -> list[Mesh]:
    c = arm.claw
    if body != "hand":
        shape = _finger(arm)
        if body == "opposite":
            shape = shape.mirror((0, 1, 0))
        return [surface(arm, "finger", shape)]

    length, _, height = c.housing
    housing = mf.Manifold.cube(c.housing, center=True).translate((length / 2, 0, 0))
    shapes = [surface(arm, "motor", housing)]
    # Cheeks straddle both fingers. The pins stay with the palm.
    boss = mf.Manifold.cylinder(c.cheek, c.pivot, c.pivot, SEGMENTS, center=True)
    pin = mf.Manifold.cylinder(height + c.cheek, c.pin, c.pin, SEGMENTS, center=True)
    bosses = []
    for sign in (-1, 1):
        at = c.hinge(sign)
        shapes.append(surface(arm, "aluminium", pin.translate(at)))
        bosses.extend([boss.translate(at), boss.translate((length, at[1], 0))])
    cheek = mf.Manifold.batch_hull(bosses)
    for sign in (-1, 1):
        z = sign * (height - c.cheek) / 2
        shapes.append(surface(arm, "motor", cheek.translate((0, 0, z))))
    return shapes

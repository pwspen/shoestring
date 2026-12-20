"""Six-line tube end, stock shaft and single moving plate. Local x=0 at pitch."""

import math
from dataclasses import replace

from robot.arm import bowden, cardan, catalog, claw, fairlead, router
from robot.arm.sheet import Hole, Placed, Sheet
from robot.arm.spec import SpecError


def slot(y, z, width, height):
    a, b = width / 2, height / 2
    return Sheet(
        "slot",
        "",
        0,
        0,
        outline=((y - a, z - b), (y + a, z - b), (y + a, z + b), (y - a, z + b)),
    )


def adapt(arm, fore):
    """Extend the supplier-cut roll tube, retaining the pitch station."""
    t = arm.tripod
    shift = t.guide + t.fan - arm.arm.bracket
    for i, s in enumerate(fore):
        x, y, z = s.at
        if s.name == "tube":
            r, b, length = s.size
            if length - shift <= arm.bank.setback + arm.arm.socket:
                raise SpecError("fan intrudes into roll joint")
            fore[i] = replace(s, size=(r, b, length - shift), at=(x - shift / 2, y, z))


def lower_levels(t):
    z = (t.drum_width + t.web) / 2 + t.clearance
    upper = -z - t.web - t.lower_gap
    return upper, upper - 2 * z


def plate(arm, fore, palm, eyes, mount_holes):
    t = arm.tripod
    alu = arm.materials["aluminium"].density
    ports = bowden.ports(t)
    # Only the moving plate remains. Wide roots carry the three keyholes,
    # side wings and the offset lower ferrule clear the tool blank.
    y = bowden.feet(arm)[0, 0] + t.waist
    bottom_y, bottom_z = bowden.feet(arm)[2]
    edge = t.stop_pitch / 2 + t.waist
    lower = bottom_z - edge
    n = t.neck
    tip = t.radius + t.rim
    a, b = eyes[1]
    corners = []
    for sign in (-1, 1):
        corners.append(
            (
                a + sign * n / 2 + t.rim * math.sqrt(3) / 2,
                b + sign * n * math.sqrt(3) / 2 - t.rim / 2,
            )
        )
    left, right = corners
    root = t.spoke_root
    ledge = -tip / 2 - (t.plate * 2 if t.wide else 0)
    # The third housing approaches through an open notch.
    notch = bottom_y + t.stop_foot / 2
    h = t.socket_od / 2 + 2 * t.clearance
    outline = (
        (n, tip),
        (-n, tip),
        (-2 * n, root),
        (-root, edge),
        (-y, edge),
        (-y, -edge),
        (-right[0], right[1]),
        (-left[0], left[1]),
        (-root, ledge),
        (-root + n, -tip / 2),
        (bottom_y - t.neck, -tip / 2),
        (bottom_y - t.neck, lower),
        (bottom_y + t.neck, lower),
        (bottom_y + t.neck, bottom_z - h),
        (notch, bottom_z - h),
        (notch, bottom_z + h),
        (root, ledge),
        (left[0], ledge) if arm.split.enabled else left,
        right,
        (y, -edge),
        (y, edge),
        (root, edge),
        (2 * n, root),
    )
    anchor = Sheet(
        "anchor",
        "",
        t.plate,
        alu,
        outline=outline,
        windows=tuple(fairlead.keyhole(t, pt) for pt in eyes),
        holes=bowden.holes(arm)
        # Keep solid bearing lands under all four tool nuts.
        + (Hole((0, t.spoke_root - t.waist), t.eye),)
        + mount_holes
        + cardan.holes(True)
        + (Hole((0, 0), catalog.load().cardan.diameter + 2 * t.running),),
    )
    palm.append(claw._profile("anchor", Placed(anchor, "YZ", t.anchor), "aluminium"))
    fore.extend(router.cartridge(arm, eyes, ports))

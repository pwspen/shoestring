"""Stepped radial ribs and split socket under the unloaded sensor board, mm."""

from robot.arm.bank.bodies import Body
from robot.arm.bank.fit import GUIDE, GUIDE_RADIUS
from robot.arm.bank.frame import METAL
from robot.arm.spec import SpecError

NECK = 22
ROOT = 8


def band():
    """Envelope for a swaged stainless band around the slotted neck."""
    return (
        Body("Clamp_band", METAL)
        .pin((0, 0, -16), NECK + 0.7, 9)
        .pin((0, 0, -17), NECK, 11, "inside", cut=True)
    )


def base(l, depth=ROOT):
    """Machine from one blank. Index the work for each pair of guide flats."""
    b = l.bank
    socket = l.arm.tube.outer * 500 + 0.05
    if socket >= NECK - 1 or b.bore >= l.arm.tube.outer - 2 * l.arm.tube.wall:
        raise SpecError("check tube fit and tendon passage")
    # The tube abuts the shoulder at z=0. Step out from the neck to
    # the rail pads then neck down to the board and anti-twist guides.
    body = Body("Nose", METAL).pin((0, 0, -17), NECK, 22)
    body.pin((0, 0, 0), 36, 5, "web")
    body.pin((0, 0, -1), b.bore * 500 + 0.1, 7, "outlet", cut=True)
    x, y = l.tip_xy
    tx, ty, _ = l.point(l.u, l.v, 0)
    gap = b.guide_gap * 1000
    for i in range(b.count):
        # Circular pads overlap to give a scalloped, stepped taper.
        label = f" {i + 1}"
        for radius, rise, width in ((29, depth, 10), (l.rail_radius, 5, 10)):
            scale = radius / l.rail_radius
            body.pin((tx * scale, ty * scale, 5 - rise), width, rise, "rib" + label)
        body.pin((x - 5, y, 0), 10, 2, "tongue web" + label)
        body.pin((x, y, 0), GUIDE_RADIUS, GUIDE, "key boss" + label)
        body.box(
            (x - 5.8, y - 5 - gap, -1),
            (11.6, 10 + 2 * gap, GUIDE + 2),
            "slide" + label,
            cut=True,
        )
        body.pin((43, 0, 0), 9, 2, "board web" + label)
        body.pin((*l.board_bolt, 0), 5, 5, "board seat" + label)
        body.pin((*l.board_bolt, -1), 1.25, 7, "board tap" + label, cut=True)
        body.index(l.step)
    for i in range(b.count):
        label = f" {i + 1}"
        body.pin((tx, ty, -depth), 2.25, depth + 6, "tie" + label, cut=True)
        body.pin((tx, ty, -depth), 3.8, depth + 1.5, "tie head" + label, cut=True)
        body.pin((tx, ty, 3.5), 7, 2, "seat register" + label, cut=True)
        for side in (-1, 1):
            foot = (l.exit + l.idler, side * 6.25, -depth)
            body.pin(foot, 1.7, depth + 6, f"foot {side}" + label, cut=True)
            body.pin(foot, 3, depth + 3.2, f"foot recess {side}" + label, cut=True)
        body.index(l.step)
    body.pin((0, 0, -18), socket, 18, "socket", cut=True)
    body.box((-23, -0.6, -18), (46, 1.2, 13), "clamp slit", cut=True)
    return body


def flex(l, depth, modulus):
    """Single loaded socket, other stations slack. N, mm and MPa.

    Ignore plate load sharing, key and idler reactions. Integrate curvature
    of a stepped radial strip, taking the full root bending magnitude in
    the flexible direction. This is a stiffness comparison, not a stress limit.
    """
    import numpy as np

    from robot.arm.bank.pocket import SLEEVE

    length = l.rail_radius - NECK
    dx = length / 100
    x = (np.arange(100) + 0.5) * dx
    # 14 effective mm of the 20 mm rib, stepping to the seat pad.
    h = np.where(x < 10, depth, 5)
    inertia = 14 * h**3 / 12
    worst = np.zeros(3)
    for travel in (0, l.stroke / 2, l.stroke):
        for wind in (0, l.turns / 2, l.turns):
            start, touch, *_ = l.contacts(travel, wind)
            vector = np.subtract(touch, start)
            force = 60 * vector / np.linalg.norm(vector)
            seat = (l.u, l.v, 5 - l.station)
            couple = np.cross(np.subtract(start, seat), force)
            moment = np.linalg.norm(couple[:2]) + abs(force[2]) * (length - x)
            curvature = moment / (modulus * inertia)
            rise = dx * np.dot(curvature, length - x)
            lever = l.slider(travel) + SLEEVE / 2 - seat[2]
            shift = lever * dx * curvature.sum()
            worst = np.maximum(worst, [rise, shift, max(moment * h / (2 * inertia))])
    return worst


def comparison(l):
    materials = l.arm.materials
    for name, depth, modulus, density in (
        ("Aluminium", ROOT, 69000, materials["aluminium"].density),
        ("PETG", 11, 1800, materials["petg"].density * l.bank.print_fraction),
        ("PETG softened", 11, 600, materials["petg"].density * l.bank.print_fraction),
    ):
        mass = base(l, depth).solid.volume() * density * 1e-6
        cases = [flex(l.channel(i), depth, modulus) for i in range(l.bank.count)]
        yield (
            name,
            depth,
            mass,
            modulus,
            *(max(column) for column in zip(*cases, strict=True)),
        )


def report(l):
    yield "## Base stiffness with one tendon at 60 N"
    yield ""
    yield "| Material | Root mm | Base g | E MPa | Seat rise mm | Sleeve shift mm | Bending MPa |"
    yield "|---|---:|---:|---:|---:|---:|---:|"
    for name, depth, mass, modulus, rise, shift, stress in comparison(l):
        yield f"| {name} | {depth} | {mass:.1f} | {modulus} | {rise:.3f} | {shift:.3f} | {stress:.1f} |"
    yield ""
    yield (
        "Clamped 14 mm strip, 5 mm seat pad, no neighbouring support. "
        "Worst sampled bending at the seat, excluding rail flex, local counterbores and joint slip. "
        "Reduced modulus illustrates sensitivity to creep. Lifetime remains unknown. "
        f"Allow {1000 * l.bank.guide_gap:g} mm per guide face. Verify stiffness and retention on a fixture."
    )
    yield ""

"""Provisional bank load path into the rotating rear clamp, in bank mm."""

from itertools import product

from robot.arm import catalog
from robot.arm.bank.bodies import Body, spin
from robot.arm.bank.frame import FRONT, METAL
from robot.arm.bank.pocket import screw
from robot.arm.spec import SpecError


def interface(l):
    b, g = l.bank, l.arm.arm
    stock = catalog.load().roll
    m4 = catalog.load().bolts["m4"]
    boss, projection = stock.register
    rear = g.socket - projection - stock.shaft
    length = (b.setback + rear) * 1000
    plate = b.flange * 1000
    pitch = stock.hub[2] * 500
    radius = b.bolt_circle * 500
    depth = m4.head[1] * 1000
    grip = length - depth
    if (
        b.spigot >= g.roll_relief
        or not 0 < (65 if l.parallel else 50) - grip <= stock.hub_tap_depth * 1000
    ):
        raise SpecError("bank spigot needs roll clearance and M4 hub engagement")
    flange = Body("Roll_flange", METAL).pin((0, 0, -plate), radius + 5.5, plate)
    flange.pin((0, 0, -length), b.spigot * 500, length - plate + 1, "spigot")
    flange.pin(
        (0, 0, -length - 1),
        boss * 500 + 0.1,
        projection * 1000 + 1.2,
        "register",
        cut=True,
    )
    flange.pin((0, 0, -length - 1), 5, length + 2, "core", cut=True)
    for i, (x, y) in enumerate(product((-pitch, pitch), repeat=2)):
        flange.pin(
            (x, y, -length - 1),
            m4.clearance * 500,
            length + 2,
            f"hub hole {i}",
            cut=True,
        )
        flange.pin(
            (x, y, -depth), m4.head[0] * 500 + 0.3, depth + 1, f"socket {i}", cut=True
        )
        # As for the plug, stop the shank model at the tapped hub face.
        yield screw(f"Hub_bolt_{i}", (x, y, -depth), grip, "m4")
    for i in range(b.count):
        x, y, _ = spin((radius, 0, 0), i * l.step + l.flange_phase)
        flange.pin(
            (x, y, -plate - 1), m4.tap_drill * 500, plate + 2, f"nose tap {i}", cut=True
        )
        if l.parallel:
            # The flange covers the rail screw heads. Leave key access while
            # holding the tapped caps at the free ends of the tubes.
            tx, ty, _ = spin(l.point(l.u, l.v, 0), i * l.step)
            flange.pin((tx, ty, -plate - 1), 2.25, plate + 2, f"rail key {i}", cut=True)
            flange.pin((tx, ty, -2.8), 3.8, 3, f"rail head {i}", cut=True)
        yield screw(f"Nose_bolt_{i}", (x, y, FRONT), 10, "m4", tapped=True)
    yield flange

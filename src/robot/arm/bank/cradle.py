"""Plate-mounted servo socket, in station coordinates (mm)."""

import math

from robot.arm import catalog
from robot.arm.bank.bodies import METAL, Body, screw
from robot.arm.bank.cartridge import DARK, Y
from robot.arm.spec import SpecError


def hexagon(x, y, flat):
    r = flat / math.sqrt(3)
    return [
        (x + r * math.cos(i * math.pi / 3), y + r * math.sin(i * math.pi / 3))
        for i in range(6)
    ]


class Cradle:
    def __init__(self, l):
        self.layout = l
        c = l.bank.cradle
        self.bolt = b = catalog.load().bolts["m3"]
        self.flat, self.thick = (v * 1000 for v in b.nut)
        self.hole = b.clearance * 500
        self.anchor = ax, ay, az = tuple(v * 1000 for v in c.anchor)
        length, width, depth = l.body
        self.floor = l.plate_top + c.floor * 1000
        self.rim = self.floor + c.rim * 1000
        self.top = self.floor + length
        self.seat = self.top + c.cap * 1000
        self.fit = c.fit * 1000
        self.wall = c.wall * 1000
        self.back = -l.face - depth
        self.y = self.back + depth / 2
        self.half = width / 2 + self.fit
        self.pad = c.boss * 500
        self.centers = (
            l.spindle - self.half - self.pad,
            l.spindle + self.half + self.pad,
        )
        self.slot = c.slot_fit * 1000
        self.nut_z = self.rim - c.roof * 1000 - self.slot - self.thick

        def stock(grip):
            return catalog.pick(b.lengths, (grip + b.pitch * 1000) / 1000) * 1000

        self.anchor_length = stock(az + self.thick)
        self.length = stock(self.seat - self.nut_z)
        corners = self.flat * 2 / math.sqrt(3)
        if (
            min(c.fit, c.slot_fit, c.wall, c.floor, c.roof, c.cap, c.rim, c.drum_gap)
            <= 0
            or self.flat + 2 * self.slot >= corners
            or corners + 2 * self.slot >= 2 * self.pad
            or c.socket * 1000 <= corners
            or c.driver < b.head[0]
            or self.rim
            >= self.floor + (l.servo.shaft_from_end - l.servo.horn.diameter / 2) * 1000
            or self.seat - self.length <= l.plate_top
            or self.nut_z - self.slot <= l.plate_top
            or abs(ax - self.centers[0]) + b.head[0] * 500 >= self.pad
            or ay - b.head[0] * 500 <= self.y + self.pad
            or ay + b.head[0] * 500 >= -l.face + self.fit + self.wall
            or az <= self.rim
        ):
            raise SpecError("check servo socket, bolt seats and nut slots")

    def nut(self, name, x, y, z):
        return (
            Body(name, METAL)
            .prism(hexagon(x, y, self.flat), z, self.thick, "hex")
            .pin(
                (x, y, z - 1),
                self.bolt.diameter * 500,
                self.thick + 2,
                "nominal thread",
                cut=True,
            )
        )

    def build(self, a):
        """Join to the guide over its height. Keep the drum and radial pin clear."""
        l = self.layout
        z = l.plate_top
        x, y, h = self.anchor
        pad = self.pad
        inner, outer = self.centers
        left = inner + pad
        front = -l.face + self.fit + self.wall
        rear = self.back - self.fit - self.wall
        # The sloping web carries the plate bolt on a flat above the socket.
        a.prism(
            [
                (self.y - pad, z),
                (front, z),
                (front, h),
                (self.y + pad, h),
                (self.y - pad, self.rim),
            ],
            inner - pad,
            2 * pad,
            "guide gusset",
            yz=True,
        )
        a.box(
            (left - self.wall, rear, z),
            (2 * (self.half + self.wall), front - rear, self.rim - z),
            "socket blank",
        )
        a.box(
            (outer - pad - self.wall, self.y - pad, z),
            (2 * pad + self.wall, 2 * pad, self.rim - z),
            "outer boss",
        )
        a.box(
            (left, self.back - self.fit, self.floor),
            (2 * self.half, l.body[2] + 2 * self.fit, self.rim - self.floor + 1),
            "case pocket",
            cut=True,
        )
        a.pin((x, y, z - 1), self.hole, h - z + 2, "plate through", cut=True)
        yield screw("Anchor_bolt", self.anchor, self.anchor_length)
        yield self.nut("Anchor_nut", x, y, -self.thick)
        cap = Body("Servo_clamp", "#398981").box(
            (inner - pad, self.y - pad, self.top),
            (outer - inner + 2 * pad, 2 * pad, self.seat - self.top),
        )
        for i, x in enumerate(self.centers):
            side = 1 if i else -1
            label = str(i)
            # Parallel slot walls restrain the flats. Blind end locates the nut.
            stop = self.flat / math.sqrt(3) + self.slot
            width = self.flat + 2 * self.slot
            a.box(
                (
                    x - stop if side > 0 else x - pad - 1,
                    self.y - width / 2,
                    self.nut_z - self.slot,
                ),
                (stop + pad + 1, width, self.thick + 2 * self.slot),
                "nut slot " + label,
                cut=True,
            )
            a.pin(
                (x, self.y, self.seat - self.length - 1),
                self.hole,
                self.length + 2,
                "bolt well " + label,
                cut=True,
            )
            cap.pin(
                (x, self.y, self.top - 1),
                self.hole,
                self.seat - self.top + 2,
                "through " + label,
                cut=True,
            )
            yield screw("Clamp_bolt_" + label, (x, self.y, self.seat), self.length)
            yield self.nut("Clamp_nut_" + label, x, self.y, self.nut_z + self.slot)
        yield a
        yield cap
        length, width, depth = l.body
        yield Body("STS3215", DARK).box(
            (l.spindle - width / 2, self.back, self.floor), (width, depth, length)
        )
        w, h, d = (v * 1000 for v in l.bank.guide.connector)
        yield Body("Connector", "#788591").box(
            (l.spindle - w / 2, self.back - d, self.floor + (length - h) / 2), (w, d, h)
        )
        yield Body("Spindle", METAL).pin(
            (l.spindle, -l.face, self.floor + l.servo.shaft_from_end * 1000),
            l.servo.horn.diameter * 500,
            l.face,
            axis=Y,
        )

    def tools(self):
        """Straight approaches before fitting the board, shown in cartridge.json."""
        c = self.layout.bank.cradle
        reach = self.seat + self.length
        positions = [self.anchor, *[(x, self.y, self.seat) for x in self.centers]]
        for i, (x, y, h) in enumerate(positions):
            yield Body(f"Driver_{i}", "#d190ee").pin(
                (x, y, h + self.bolt.head[1] * 1000), c.driver * 500, reach - h
            )
        x, y, _ = self.anchor
        yield Body("Nut_socket", "#d190ee").pin(
            (x, y, 0),
            c.socket * 500,
            -self.layout.foot_head + self.bolt.head[1] * 1000,
            axis=(0, 0, -1),
        )

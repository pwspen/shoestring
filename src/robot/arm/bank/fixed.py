"""Fixed-servo six-station bank, mm. X radial, Y along the idler, Z aft."""

import math
from functools import cached_property

import numpy as np

from robot.arm import catalog
from robot.arm.bank import base, inertia, ring
from robot.arm.bank.bodies import ACCENT, FRAME, METAL, Body, screw
from robot.arm.bank.cartridge import DARK, LINE, MAGNET, X, Y, wheel, winding
from robot.arm.bank.layout import Layout
from robot.arm.bank.mount import BankModel
from robot.arm.spec import SpecError

BRIDGE = 18  # axle to spring face
EAR = 4
PIN_LENGTH = 16  # common axle and cross pin span
SLOT = 4  # transverse stop pin diameter
CASE_Z = 10
GUIDE = 17  # width across square tower
PIN_SPAN = 6 + EAR  # centre distance of axle supports
OMITTED = {"Connector", "Wrap"}
PRINTED = {"Saddle", "Plunger", "Strap_A", "Strap_B"}


class Fixed(BankModel):
    """Use the installed plate datum, drum geometry, stroke budget and tube clamp."""

    def __init__(self, arm):
        self.layout = l = Layout(arm, arm.bank.pitch_range[1])
        self.axle = catalog.load().bearings["625"].bore * 1000
        self.guide = s = l.bank.guide
        self.travel = s.travel * 1000
        self.x = l.exit + l.idler
        self.spindle = l.spindle
        self.drum_z = CASE_Z + l.servo.shaft_from_end * 1000
        self.height = s.axle_height * 1000
        self.spring = spring = catalog.load().idler_spring
        self.seat = self.height - BRIDGE - (spring.free - s.preload) * 1000
        if not 0 <= s.alignment <= s.travel:
            raise SpecError("Hall alignment outside plunger travel")
        self.ring = ring.Ring(self)
        if self.reserve <= 0 or s.preload <= 0 or s.travel <= 0:
            raise SpecError("spring unseated or solid before stop")
        a, b = (d / 2 for d in s.key)
        r = s.corner
        if not 0 < r < min(a, b) or not 0 < s.play < s.relief:
            raise SpecError("check key corner and running clearances")
        if math.hypot(a - r, b - r) + r >= spring.outer / 2 - spring.wire:
            raise SpecError("rounded key hits spring")
        if b + s.relief >= (base.FOOT_OFFSET - base.PILOT) / 1000:
            raise SpecError("entry relief cuts through a foot pilot")
        if min(a, b) < s.magnet[0] / 2 + 0.0011 or s.magnet[0] + 0.0002 >= 0.006:
            raise SpecError("magnet bore leaves insufficient wall or fork access")
        self.lower = s.lower * 1000
        self.land = s.land * 1000
        self.span = self.seat - self.land - self.lower
        if not (
            self.land > 0
            and l.plate_top < self.tip(self.travel)
            and self.tip(0) < self.lower
            and self.lower + self.land < s.stop_height * 1000 - self.travel - SLOT / 2
            and s.stop_height * 1000 + SLOT / 2 < self.seat - self.land
            and s.slot_play > s.play
        ):
            raise SpecError(
                "both lands must engage the key clear of the stop slot and plate"
            )

    def key(self, body, low, high, name, clearance=None):
        """Offset the rounded rectangle concentrically for each bore clearance."""
        gap = 0 if clearance is None else clearance * 1000
        cut = clearance is not None
        w, d = (v * 1000 + 2 * gap for v in self.guide.key)
        r = self.guide.corner * 1000 + gap
        x, y, h = self.x - w / 2, -d / 2, high - low
        body.box((x + r, y, low), (w - 2 * r, d, h), name + " sides", cut)
        body.box((x, y + r, low), (w, d - 2 * r, h), name + " flats", cut)
        for i, dx in enumerate((r, w - r)):
            for j, dy in enumerate((r, d - r)):
                body.pin((x + dx, y + dy, low), r, h, f"{name} corner {i}{j}", cut=cut)
        return body

    @cached_property
    def pack(self):
        from robot.arm.bank.idler_check import swept_pack

        return swept_pack(self)

    @property
    def reserve(self):
        return (
            self.spring.free - self.guide.preload - self.spring.solid
        ) * 1000 - self.travel

    @cached_property
    def plate(self):
        return base.plate(self.layout)

    @property
    def prints(self):
        """One representative per unique fit print. Omit envelope-only parts."""
        return [
            p
            for p in [*self.fixed, *self.stations[0]]
            if p.name in {"Saddle", "Plunger", "Tube_clamp", "Idler"}
        ]

    @cached_property
    def fixed(self):
        return [
            base.blank(self.plate, METAL, 0),
            *base.collar(self.layout, self.plate),
            self.ring.board,
        ]

    @cached_property
    def components(self):
        return inertia.components(
            self, printed=PRINTED, omitted=OMITTED, spring=self.spring
        )

    @cached_property
    def stations(self):
        return [
            list(self.station(self.layout.channel(i), self.travel / 2, 0))
            for i in range(6)
        ]

    def contacts(self, l, travel, walk):
        """Opposite tangents at drum and pulley. Walk is signed along the spool."""
        dx = self.spindle - self.x
        dz = self.height - travel - self.drum_z
        angle = math.atan2(dx, dz) - math.asin(
            (l.radius + l.idler) / math.hypot(dx, dz)
        )
        c, s = math.cos(angle), math.sin(angle)
        start = np.array(
            [self.spindle - l.radius * c, walk, self.drum_z - l.radius * s]
        )
        touch = np.array([self.x + l.idler * c, 0, self.height - travel + l.idler * s])
        return start, touch, angle

    def path(self, l, travel, walk):
        start, _, angle = self.contacts(l, travel, walk)
        z = self.height - travel
        arc = [
            (self.x + l.idler * math.cos(a), 0, z + l.idler * math.sin(a))
            for a in np.linspace(angle, math.pi, 65)
        ]
        return [start, *arc, (l.exit, 0, 0)]

    def variable(self, l, suffix="", travel=None, walk=0):
        if travel is None:
            travel = self.travel / 2
        yield winding(l, self.drum_z, suffix)
        start, touch, _ = self.contacts(l, travel, walk)
        span = touch - start
        distance = np.linalg.norm(span)
        yield Body("Tendon" + suffix, LINE).pin(
            tuple(start), l.line / 2, distance, axis=tuple(span / distance)
        )

    def saddle(self, l):
        """Each printed saddle uses two existing clamp screws. Strap loops clear the plate."""
        x = self.x
        z = l.plate_top
        half = GUIDE / 2
        slot = SLOT / 2 + self.guide.slot_play * 1000
        top = self.guide.stop_height * 1000
        a = Body("Saddle", FRAME).box(
            (x - half, -9, z), (GUIDE, 18, self.ring.base - z)
        )
        self.ring.support(a)
        self.key(a, z - 1, self.seat + 1, "running fit", self.guide.play)
        self.key(a, z - 1, self.lower, "entry relief", self.guide.relief)
        self.key(
            a,
            self.lower + self.land,
            self.seat - self.land,
            "centre relief",
            self.guide.relief,
        )
        a.box(
            (x - 10, -slot, top - self.travel - SLOT / 2),
            (20, 2 * slot, self.travel + SLOT),
            "stop slot",
            cut=True,
        )
        for i, (fx, fy) in enumerate(base.feet(l)):
            a.pin((fx, fy, z - 1), base.PILOT, 10, f"pilot {i}", cut=True)
            yield screw(
                "Foot_" + str(i),
                (fx, fy, l.foot_head),
                l.foot_screw,
                axis=(0, 0, -1),
                tapped=True,
            )
        yield from self.ring.station()

        length, width, depth = l.body
        left = self.spindle - width / 2
        end = -l.face - depth
        floor = CASE_Z - 3.5
        # Extend the ledge into the tower at the spindle end.
        a.box(
            (x + half - 1, -14.5, floor),
            (left + width - x - half + 1, 8, CASE_Z - floor),
            "bridge",
        )
        a.box(
            (x + 3, -14.5, z),
            (left - x - 3, 14.5 - l.face, self.drum_z - z),
            "inboard rib",
        )
        a.box((left, end, floor), (width, depth, CASE_Z - floor), "bed")
        for i, y in enumerate((end - 1.8, -l.face)):
            a.box(
                (left + 2, y, floor),
                (width - 4, 1.8 if i == 0 else 1, 10),
                f"end lip {i}",
            )
        yield a
        yield Body("STS3215", DARK).box((left, end, CASE_Z), (width, depth, length))
        plug = tuple(v * 1000 for v in self.guide.connector)
        yield Body("Connector", "#788591").box(
            (self.spindle - plug[0] / 2, end + 8, CASE_Z + length), plug
        )
        for name, y in (("A", end + 3), ("B", -l.face - 12)):
            yield (
                Body("Strap_" + name, "#398981")
                .box(
                    (left - 1, y, floor - 1),
                    (width + 2, 4, length + CASE_Z - floor + 2),
                )
                .box(
                    (left, y - 1, floor),
                    (width, 6, length + CASE_Z - floor),
                    "case",
                    cut=True,
                )
            )
        horn = l.servo.horn
        yield Body("Spindle", METAL).pin(
            (self.spindle, -l.face, self.drum_z), horn.diameter * 500, l.face, axis=Y
        )

    def tip(self, travel):
        return self.guide.tip * 1000 - travel

    def slider(self, l, travel):
        x = self.x
        z = self.height - travel
        bottom = z - BRIDGE
        stop = self.guide.stop_height * 1000 - travel
        p = Body("Plunger", "#398981").box((x - 8.5, -8.5, bottom), (17, 17, 4))
        for i, y in enumerate((-3 - EAR, 3)):
            p.box((x - 5, y, bottom), (10, EAR, BRIDGE + 5), f"ear {i}")
        p.pin((x, -8, z), self.axle / 2, 16, "axle", Y, True)
        self.key(p, self.tip(travel), bottom + 1, "key")
        p.pin((x - 5, 0, stop), SLOT / 2, 10, "stop", X, True)
        r, h = self.guide.magnet[0] * 500, self.guide.magnet[1] * 1000
        # Insert through the fork before installing the wheel. Leave all flats intact.
        center = self.ring.die_z + self.guide.alignment * 1000 - travel
        if center - h / 2 <= stop + SLOT / 2 + 1:
            raise SpecError("magnet too close to stop pin")
        floor = center - h / 2
        p.pin((x, 0, floor), r + 0.1, bottom + 5 - floor, "blind magnet bore", cut=True)
        yield p
        yield Body("Magnet", MAGNET).pin((x, 0, center - h / 2), r, h)
        yield Body("Cross_pin", METAL).pin(
            (x - PIN_LENGTH / 2, 0, stop), SLOT / 2, PIN_LENGTH, axis=X
        )
        spring = self.spring
        yield (
            Body("Spring", ACCENT)
            .pin((x, 0, self.seat), spring.outer * 500, bottom - self.seat)
            .pin(
                (x, 0, self.seat - 1),
                (spring.outer / 2 - spring.wire) * 1000,
                bottom - self.seat + 2,
                "ID",
                cut=True,
            )
        )
        yield from wheel(l, x, z, PIN_LENGTH)
        yield Body("Outlet", LINE).pin((l.exit, 0, 0), l.line / 2, z)
        # Half-wrap envelope for SolidCraft. The mesh check uses the exact contact angle.
        yield (
            Body("Wrap", LINE)
            .pin((x, -1, z), l.idler + 1, 2, axis=Y)
            .pin((x, -2, z), l.idler - 1, 4, "inside", Y, True)
            .box((x - 16, -2, z - 16), (32, 4, 16), "lower", cut=True)
        )

    def station(self, l, travel, walk):
        yield from self.saddle(l)
        yield from self.slider(l, travel)
        yield from self.variable(l, travel=travel, walk=walk)

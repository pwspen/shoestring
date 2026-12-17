"""Fixed-servo six-station bank, mm. X radial, Y along the idler, Z aft."""

import math
from dataclasses import replace
from functools import cached_property

import numpy as np

from robot.arm import catalog
from robot.arm.bank import base, fit, inertia, ring
from robot.arm.bank.bodies import Body
from robot.arm.bank.cartridge import DARK, LINE, MAGNET, X, Y, wheel, winding
from robot.arm.bank.frame import ACCENT, FRAME, METAL
from robot.arm.bank.mount import BankModel
from robot.arm.bank.parallel import Parallel
from robot.arm.bank.pocket import screw
from robot.arm.spec import SpecError

BRIDGE = 18  # axle to spring face
EAR = 4
SLOT = 4  # transverse stop pin diameter
CASE_Z = 10
GUIDE = 17  # width across square tower
PIN_SPAN = 6 + EAR  # centre distance of axle supports
OMITTED = {"Connector", "Wrap"}
PRINTED = {"Saddle", "Plunger", "Strap_A", "Strap_B"}


class Fixed(BankModel):
    """Use the installed plate datum, drum geometry, stroke budget and tube clamp."""

    def __init__(self, arm):
        b = arm.bank
        fit.validate(b)
        if not arm.hollow or b.count != 6:
            raise SpecError("fixed bank requires six parallel stations")
        # Share the tube datum and plate holes without sizing sliding motor rails.
        bank = replace(b, setback=b.parallel_stack[0], rail_offset=b.parallel_offset)
        l = Parallel(replace(arm, bank=bank), 0, False, b.pitch_range[1], 0)
        self.axle = catalog.load().bearings["625"].bore * 1000
        self.study = s = l.bank.study
        self.travel = s.travel * 1000
        self.x = l.exit + l.idler
        self.spindle = s.drum_radius * 1000
        self.layout = replace(l, takeoff=self.spindle - l.axis_v)
        self.drum_z = CASE_Z + l.servo.shaft_from_end * 1000
        self.height = s.axle_height * 1000
        self.spring = spring = catalog.load().idler_spring
        self.seat = self.height - BRIDGE - (spring.free - s.preload) * 1000
        if not 0 <= s.alignment <= s.travel:
            raise SpecError("Hall alignment outside plunger travel")
        self.ring = ring.Ring(self)
        if not math.isclose(2 * self.travel, l.stroke):
            raise SpecError("moving pulley must take up the original spring allowance")
        if self.reserve <= 0 or s.preload <= 0:
            raise SpecError("spring unseated or solid before stop")
        if s.key * math.sqrt(2) >= spring.outer - 2 * spring.wire:
            raise SpecError("key corners hit spring")
        if s.key <= s.magnet[0] or s.play <= 0:
            raise SpecError("check magnet pocket and guide fit")

    @cached_property
    def pack(self):
        from robot.arm.bank.idler_check import swept_pack

        return swept_pack(self)

    @property
    def reserve(self):
        return (
            self.spring.free - self.study.preload - self.spring.solid
        ) * 1000 - self.travel

    @cached_property
    def fixed(self):
        return [
            base.blank(base.plate(self.layout), METAL, 0),
            *base.collar(self.layout),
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
        for p in winding(l, self.drum_z - l.station, suffix):
            if p.name.startswith("Winder"):
                yield p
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
        key = (self.study.key / 2 + self.study.play) * 1000
        top = self.study.stop_height * 1000
        a = Body("Saddle", FRAME).box(
            (x - half, -9, z), (GUIDE, 18, self.ring.base - z)
        )
        self.ring.support(a)
        a.box(
            (x - key, -key, z - 1),
            (2 * key, 2 * key, self.seat - z + 2),
            "square guide",
            cut=True,
        )
        a.box(
            (x - 10, -SLOT / 2 - 0.15, top - self.travel - SLOT / 2),
            (20, SLOT + 0.3, self.travel + SLOT),
            "stop slot",
            cut=True,
        )
        for i, (fx, fy) in enumerate(base.feet(l)):
            a.pin((fx, fy, z - 1), 1.25, 10, f"pilot {i}", cut=True)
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
        plug = tuple(v * 1000 for v in self.study.connector)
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
        return self.study.stop_height * 1000 - travel - 21

    def slider(self, l, travel):
        x = self.x
        z = self.height - travel
        bottom = z - BRIDGE
        stop = self.study.stop_height * 1000 - travel
        key = self.study.key * 1000
        p = Body("Plunger", "#398981").box((x - 8.5, -8.5, bottom), (17, 17, 4))
        for i, y in enumerate((-3 - EAR, 3)):
            p.box((x - 5, y, bottom), (10, EAR, BRIDGE + 5), f"ear {i}")
        p.pin((x, -8, z), self.axle / 2, 16, "axle", Y, True)
        p.box(
            (x - key / 2, -key / 2, self.tip(travel)),
            (key, key, bottom - self.tip(travel) + 1),
            "key",
        )
        p.pin((x - 5, 0, stop), SLOT / 2, 10, "stop", X, True)
        r, h = self.study.magnet[0] * 500, self.study.magnet[1] * 1000
        # Side-load the axially magnetized disc from +X, bond flush inside the key.
        center = self.ring.die_z + self.study.alignment * 1000 - travel
        if center - h / 2 <= stop + SLOT / 2 + 1:
            raise SpecError("magnet too close to stop pin")
        p.box(
            (x - r - 0.1, -r - 0.1, center - h / 2 - 0.1),
            (key, 2 * r + 0.2, h + 0.2),
            "magnet pocket",
            cut=True,
        )
        yield p
        yield Body("Magnet", MAGNET).pin((x, 0, center - h / 2), r, h)
        yield Body("Cross_pin", METAL).pin((x - 8, 0, stop), SLOT / 2, 16, axis=X)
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
        yield from wheel(l, x, z, 16)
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

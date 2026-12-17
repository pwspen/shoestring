"""Straight carriage travel. U follows the tangential shaft, V points outwards."""

import math
from dataclasses import dataclass, replace

import numpy as np

from robot.arm import catalog
from robot.arm.bank.layout import Layout
from robot.arm.bank.pocket import SLEEVE
from robot.arm.spec import SpecError


@dataclass(frozen=True)
class Parallel(Layout):
    takeoff: float  # radial winding datum, mm

    @property
    def origin(self):
        return self.takeoff

    @property
    def rail_radius(self):
        return math.hypot(*self.point(self.u, self.v, 0)[:2])

    @property
    def stalk(self):
        return self.u

    @property
    def tip_v(self):
        return self.v + 19

    @property
    def tip_xy(self):
        return self.point(self.stalk, self.tip_v, 0)[:2]

    def tongue(self, bottom, top):
        """10 mm flats in the servo saddle, local U, V, W."""
        return (self.stalk - 5, self.tip_v - 5, bottom), (10, 10, top - bottom)

    @property
    def hall_z(self):
        # The package sits on the elbow face of the board.
        return self.bank.pcb * 1000 - 1.5

    def magnet(self, travel):
        return self.along(self.stalk, self.hall_z) + self.stroke / 2 - travel

    @property
    def front_limit(self):
        # The exposed magnet is closest to the elbow at full load.
        return self.station + self.magnet(self.stroke) - self.bank.magnet[1] * 500

    @property
    def rail_ends(self):
        return self.plate_top - self.station, self.slider(0) + SLEEVE

    @property
    def plate_top(self):
        return catalog.load().sheets[self.bank.mount.sheet].thickness * 1000

    @property
    def fork_base(self):
        return self.plate_top + self.bank.mount.web * 1000

    @property
    def guide_box(self):
        d = self.bank.mount.tongue_block * 1000
        return (
            self.stalk - d / 2,
            self.tip_v - d / 2,
            self.plate_top - self.station,
        ), (d, d, self.bank.mount.guide_top * 1000 - self.plate_top)

    @property
    def foot_head(self):
        return -1000 * self.bank.mount.clamp[2]

    @property
    def foot_screw(self):
        bolt = catalog.load().bolts["m3"]
        return 1000 * catalog.pick(
            bolt.lengths, (self.fork_base - self.foot_head) / 1000 + 1.5 * bolt.diameter
        )

    def point(self, u, v, w):
        return (self.origin + v, -u, self.station + w)

    def place(self, solid):
        return solid.rotate((0, 0, -90)).translate((self.origin, 0, self.station))

    @property
    def tie_seats(self):
        c = catalog.load()
        shoulder = self.rail_ends[1] + self.station
        shoulder += sum(
            c.shims[name].thickness * 1000 for name in ("bank_stop", "bank_spacer")
        )
        return -self.station, shoulder - self.station

    @property
    def tie_length(self):
        bolt = catalog.load().bolts["m4"]
        head, nut = self.tie_seats
        return 1000 * catalog.pick(
            bolt.lengths, (nut - head) / 1000 + bolt.nyloc + 2 * bolt.pitch
        )

    @property
    def board_bolt(self):
        return self.bank.mount.pcb_radius * 1000, 0

    def contacts(self, travel, turns):
        """External common tangent. Groove walk is along the two parallel axes."""
        walk = (turns - self.turns / 2) * self.lead
        z = self.drum(travel)
        v = self.exit + self.idler - self.origin
        offset = self.axis_v - v
        angle = math.atan2(offset, z) - math.asin(
            (self.radius - self.idler) / math.hypot(offset, z)
        )
        s, c = math.sin(angle), math.cos(angle)
        start = (walk, self.axis_v - self.radius * c, z + self.radius * s)
        touch = (0, v - self.idler * c, self.idler * s)
        return start, touch, angle, angle

    def approach(self, travel, turns):
        start, touch, *_ = self.contacts(travel, turns)
        u, v, w = np.subtract(start, touch)
        fleet = math.degrees(math.atan2(u, math.hypot(v, w)))
        return fleet, -fleet


def seat_gap(l):
    """Minimum land to the idler ears and both foot rectangles on every spoke."""
    from robot.arm.bank.bodies import spin
    from robot.arm.bank.fit import FORK_HALF_DEPTH, FORK_HALF_WIDTH
    from robot.arm.bank.frame import SEAT_RADIUS

    centre = l.point(l.u, l.v, 0)
    gaps = []
    for i in range(l.bank.count):
        x, y, _ = spin(centre, i * l.step)
        dx = abs(x - l.exit - l.idler)
        for depth, width in ((FORK_HALF_DEPTH, FORK_HALF_WIDTH), (3.25, 9)):
            gaps.append(
                math.hypot(max(0, dx - depth), max(0, abs(y) - width)) - SEAT_RADIUS
            )
    return min(gaps)


def solve(arm):
    """Find the innermost whole-mm takeoff shared by all pitch combinations."""
    from robot.arm.bank import fit

    b = arm.bank
    setback, pcb, rear, length = b.parallel_stack
    if pcb >= -0.0008 or rear <= 0 or length <= 0:
        raise SpecError(
            "straight bank needs room under the nose for the PCB and above it for the stops"
        )
    bank = replace(
        b,
        setback=setback,
        rail_offset=b.parallel_offset,
        rear_plate=rear,
        pcb=pcb,
        length=length,
    )
    arm = replace(arm, bank=bank)
    trials = []
    for origin in range(
        math.ceil((b.exit_radius + b.idler / 2) * 1000), math.ceil(b.diameter * 500)
    ):
        l = Parallel(arm, 0, False, b.pitch_range[1], origin)
        gap = seat_gap(l)
        if gap < 1:
            continue
        margins = fit.gaps(l)
        radius = math.ceil(l.envelope_radius - margins["swept radius reserve"] + 1)
        if radius > l.envelope_radius:
            break
        sized = replace(bank, diameter=radius * 0.002 + 2 * b.radial_reserve)
        l = replace(l, arm=replace(arm, bank=sized))
        margins = fit.gaps(l)
        margins["spring seat to fork"] = gap
        trial = fit.Trial(l, margins, -90)
        trials.append(trial)
        if trial.gap >= 1:
            return trial, trials
    if trials:
        best = max(trials, key=lambda t: t.gap)
        raise SpecError(
            f"straight rails need 1 mm clearance: {best.worst} {best.gap:.2f} mm"
        )
    raise SpecError("straight rail seats and cartridges exceed diameter allowance")


def board(l):
    """Leave clearance around all four tongue corners."""
    from robot.arm.bank.bodies import spin
    from robot.arm.bank.fit import BOARD
    from robot.arm.bank.frame import nose_radius
    from robot.arm.sheet import Hole, Sheet

    holes = [Hole((0, 0), 0.090)]
    for i in range(l.bank.count):
        for xy, diameter, note in ((l.tip_xy, 16, "tongue"), (l.board_bolt, 3.4, "M3")):
            x, y, _ = spin((*xy, 0), i * l.step)
            holes.append(Hole((x / 1000, y / 1000), diameter / 1000, note=note))
    return Sheet(
        "Board",
        "",
        BOARD / 1000,
        l.bank.pcb_density,
        disc=nose_radius(l) / 500,
        holes=tuple(holes),
    )


def frame(l):
    from robot.arm.bank import base
    from robot.arm.bank.fit import BOARD
    from robot.arm.bank.frame import BOARD_COLOR, METAL

    return [
        base.blank(base.plate(l), METAL, 0),
        base.guides(l),
        base.blank(board(l), BOARD_COLOR, l.bank.pcb * 1000 - BOARD / 2),
        *base.collar(l),
    ]


def seats(l):
    """Stock steel seat, stop washer, spacer and locknut. No custom caps."""
    from robot.arm.bank.bodies import Body
    from robot.arm.bank.frame import METAL

    c = catalog.load()
    x, y, _ = l.point(l.u, l.v, 0)
    for name, key, z in (
        (
            "Spring_seat",
            "bank_seat",
            l.seat + l.station - c.shims["bank_seat"].thickness * 1000,
        ),
        ("Rail_stop", "bank_stop", l.rail_ends[1] + l.station),
        (
            "Rail_spacer",
            "bank_spacer",
            l.rail_ends[1] + l.station + c.shims["bank_stop"].thickness * 1000,
        ),
    ):
        ring = c.shims[key]
        height = ring.thickness * 1000
        yield (
            Body(name, METAL)
            .pin((x, y, z), ring.outer * 500, height)
            .pin((x, y, z - 1), ring.bore * 500, height + 2, "bore", cut=True)
        )
    m4 = c.bolts["m4"]
    z = l.tie_seats[1] + l.station
    yield (
        Body("Rail_nut", METAL)
        .pin((x, y, z), m4.nut[0] * 1000 / math.sqrt(3), m4.nyloc * 1000)
        .pin((x, y, z - 1), m4.diameter * 500, m4.nyloc * 1000 + 2, "thread", cut=True)
    )

"""Straight carriage travel. U follows the tangential shaft, V points outwards."""

import math
from dataclasses import dataclass, replace

import numpy as np

from robot.arm.bank.layout import Layout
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
        return self.seat - 6, self.tie_seats[1] - 7

    def point(self, u, v, w):
        return (self.origin + v, -u, self.station + w)

    def place(self, solid):
        return solid.rotate((0, 0, -90)).translate((self.origin, 0, self.station))

    @property
    def tie_seats(self):
        head = self.along(self.u, 1.5)
        return head, head + 110

    @property
    def board_bolt(self):
        return (51, 0)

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
    """Only the FR4 is planar. Leave clearance around all four tongue corners."""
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
    from robot.arm.bank.base import band, base
    from robot.arm.bank.bodies import Body
    from robot.arm.bank.fit import BOARD
    from robot.arm.bank.frame import BOARD_COLOR

    pcb = board(l)
    z = l.bank.pcb * 1000 - BOARD / 2
    body = Body(pcb.name, BOARD_COLOR).pin((0, 0, z), pcb.disc * 500, BOARD)
    for i, h in enumerate(pcb.holes):
        x, y = (v * 1000 for v in h.at)
        body.pin((x, y, z - 1), h.diameter * 500, BOARD + 2, f"hole {i}", cut=True)
    return [base(l), band(), body]


def seats(l):
    """Each tube and its two stops are clamped by a through tie."""
    from robot.arm.bank.bodies import Body
    from robot.arm.bank.fit import BOARD, SLEEVE
    from robot.arm.bank.frame import FRAME, METAL, SEAT_RADIUS

    b = l.bank
    u, v = l.u, l.v
    bore = l.rail_diameter / 2 + 0.04
    base = l.along(u, 5)
    seat = Body("Spring_seat", METAL).pin((u, v, base), SEAT_RADIUS, l.seat - base)
    seat.pin((u, v, base - 1.5), 6.95, 1.5, "register")
    seat.pin((u, v, l.seat), 5.4, l.relaxed - l.stroke, "stop")
    seat.pin((u, v, l.rail_ends[0]), bore, l.relaxed + 10, "socket", cut=True)
    seat.pin((u, v, base - 2), 2.25, 6, "tie", cut=True)
    yield seat.place(l)
    end = l.slider(0) + SLEEVE
    rim = l.tie_seats[1] + 2
    stop = Body("Rail_stop", METAL).pin((u, v, end), 6, rim - end)
    stop.pin((u, v, end - 1), bore, l.rail_ends[1] - end + 1, "socket", cut=True)
    stop.pin((u, v, end - 1), 1.65, l.tie_seats[1] - end + 3, "tap M4", cut=True)
    yield stop.place(l)

    z = b.pcb * 1000 + BOARD / 2
    yield (
        Body("Board_spacer", FRAME)
        .pin((*l.board_bolt, z), 4, -z)
        .pin((*l.board_bolt, z - 1), 1.7, 8, "bore", cut=True)
    )

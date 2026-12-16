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
    def retainer_radius(self):
        # Keep 2 mm of material outside the lead holes.
        x, y, _ = self.point(*self.wire, 0)
        return math.ceil(math.hypot(x, y) + self.bank.wire_diameter * 500 + 3)

    def point(self, u, v, w):
        return (self.origin + v, -u, self.station + w)

    def place(self, solid):
        return solid.rotate((0, 0, -90)).translate((self.origin, 0, self.station))

    @property
    def wire(self):
        return self.u + 12, self.v + 6.2

    @property
    def tie_seats(self):
        return self.along(self.u, 4.2), self.along(
            self.u, self.bank.rear_plate * 1000 + 1
        )

    @property
    def board_bolt(self):
        return (45, 0)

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
    rear, pcb, length = b.parallel_stack
    bank = replace(
        b, rail_offset=b.parallel_offset, rear_plate=rear, pcb=pcb, length=length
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


def plates(l):
    """Planar drill patterns in SI, shared with the DXF and 3D blanks."""
    from robot.arm.bank.bodies import spin
    from robot.arm.bank.fit import BOARD, RING
    from robot.arm.bank.frame import FRONT, nose_radius
    from robot.arm.sheet import Hole, Sheet

    b = l.bank
    density = l.arm.materials["aluminium"].density

    def ring(name, radius, thickness, bore, pattern):
        holes = [Hole((0, 0), bore / 1000)]
        for i in range(b.count):
            for xy, d, note in pattern:
                x, y, _ = spin((*xy, 0), i * l.step)
                holes.append(Hole((x / 1000, y / 1000), d / 1000, note=note))
        return Sheet(
            name,
            "",
            thickness / 1000,
            b.pcb_density if name == "Board" else density,
            disc=radius / 500,
            holes=tuple(holes),
        )

    rail = l.point(l.u, l.v, 0)[:2]
    stalk = l.point(l.stalk, l.v, 0)[:2]
    wire = l.point(*l.wire, 0)[:2]
    leads = (wire, b.wire_diameter * 1000 + 2, "leads")
    front = ring(
        "Nose",
        nose_radius(l),
        FRONT,
        b.bore * 1000,
        [
            ((b.bolt_circle * 500, 0), 4.5, "flange"),
            *[((l.exit + l.idler, y), 3.4, "foot") for y in (-6.25, 6.25)],
            (rail, 4.5, "tie"),
        ],
    )
    rear = ring(
        "Retainer",
        l.retainer_radius,
        RING,
        b.bore * 1000,
        [
            (rail, 4.5, "nut"),
            (stalk, 15.3, "pilot"),
            leads,
            (l.board_bolt, 2.5, "tap M3"),
        ],
    )
    pcb = ring(
        "Board",
        l.retainer_radius,
        BOARD,
        b.bore * 1000,
        [(stalk, 12, "stalk"), leads, (l.board_bolt, 3.4, "M3")],
    )
    return front, rear, pcb


def frame(l):
    from robot.arm.bank.bodies import Body
    from robot.arm.bank.fit import BOARD
    from robot.arm.bank.frame import BOARD_COLOR, METAL

    stack = []
    for plate, z in zip(
        plates(l),
        (0, l.bank.rear_plate * 1000, l.bank.pcb * 1000 - BOARD / 2),
        strict=True,
    ):
        depth = plate.thickness * 1000
        body = Body(plate.name, BOARD_COLOR if plate.name == "Board" else METAL).pin(
            (0, 0, z), plate.disc * 500, depth
        )
        for i, h in enumerate(plate.holes):
            x, y = (v * 1000 for v in h.at)
            body.pin((x, y, z - 1), h.diameter * 500, depth + 2, f"hole {i}", cut=True)
            if h.note == "foot":
                body.pin((x, y, -1), 3, 4.2, f"foot recess {i}", cut=True)
            if h.note == "tie":
                body.pin((x, y, -1), 3.8, 5.2, f"tie recess {i}", cut=True)
            if h.note == "nut":
                body.pin((x, y, z + 1), 6, depth, f"nut recess {i}", cut=True)
        stack.append(body)
    return stack


def seats(l):
    """The keyed pilot passes through the rear plate beside the rail tie."""
    from robot.arm.bank.bodies import Body
    from robot.arm.bank.fit import BOARD, RING, SLEEVE
    from robot.arm.bank.frame import FRAME, FRONT, SEAT_RADIUS

    b = l.bank
    u, v = l.u, l.v
    bore = l.rail_diameter / 2 + 0.12
    base = l.along(u, FRONT)
    seat = Body("Spring_seat", FRAME).pin((u, v, base), SEAT_RADIUS, l.seat - base)
    seat.pin((u, v, l.seat), 5.4, l.relaxed - l.stroke, "stop")
    seat.pin((u, v, l.rail_ends[0]), bore, l.relaxed + 10, "socket", cut=True)
    seat.pin((u, v, base - 1), 2.25, 5, "tie", cut=True)
    yield seat.place(l)
    rear = l.along(u, b.rear_plate * 1000)
    end = l.slider(0) + SLEEVE
    stop = Body("Rail_stop", FRAME).pin((u, v, end), 7, rear - end)
    stop.box((l.stalk, v - 5, rear - 7), (u - l.stalk, 10, 7), "web")
    stop.pin((l.stalk, v, rear - 8), 7.5, 8 + RING, "pilot")
    for i, shift in enumerate((0, -0.8, 0.8)):
        stop.pin(
            (l.stalk + shift, v, rear - 9),
            5 + b.guide_gap * 1000,
            16,
            f"keyway {i}",
            cut=True,
        )
    stop.pin((u, v, end - 1), bore, l.rail_ends[1] - end + 1, "socket", cut=True)
    stop.pin((u, v, end - 1), 2.25, rear - end + 2, "tie", cut=True)
    yield stop.place(l)
    z = rear + l.station + RING
    yield (
        Body("Board_spacer", FRAME)
        .pin((*l.board_bolt, z), 4, b.pcb * 1000 - BOARD / 2 - z)
        .pin((*l.board_bolt, z - 1), 1.7, 8, "bore", cut=True)
    )

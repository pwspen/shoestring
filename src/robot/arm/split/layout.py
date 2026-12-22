"""Installed dimensions shared by the prototype geometry and its screens."""

import itertools
import math
from dataclasses import replace

from robot.arm import balance, catalog, hubs
from robot.arm.spec import SpecError
from robot.arm.split import shaft


def winding(arm):
    """Pinion angle remaining in degrees and strand tension change in N."""
    s = arm.split
    roll = arm.joints[arm.index["forearm_roll"]]
    if roll.ratio != 2 or s.pinion <= 0 or s.roll_limit <= 0:
        raise SpecError("expected a positive 2:1 roll drive")
    twist = s.roll_limit / shaft.series(arm)
    wind = max(map(abs, roll.range)) + math.degrees(twist)
    half = s.roll_limit / (2 * s.pinion * roll.ratio * arm.arm.roll_efficiency)
    return 180 - wind * roll.ratio, half


def case_limit(arm, width):
    """Minimum case apothem to clear adjacent corners in one regular ring."""
    half_angle = math.pi / arm.bank.count
    return (width * math.cos(half_angle) + arm.tripod.clearance) / (
        2 * math.sin(half_angle)
    )


def check_bank(arm):
    s = arm.split
    c = catalog.load()
    motor = c.motors["sts3215"]
    length, width, _ = motor.body
    fit = arm.bank.cradle.fit
    if arm.bank.count != 6 or s.case_inner < max(
        case_limit(arm, width), arm.tube.outer / 2 + fit + s.wall
    ):
        raise SpecError("no room for six cases and the carrier")
    bolt = c.bolts["m2"]
    a, b = s.keepers
    flange = length - motor.shaft_from_end - max(arm.bank.pitches) / 2 - s.lip
    ear = bolt.clearance + 2 * s.wall
    if (
        s.keeper_od <= bolt.clearance
        or a < ear / 2
        or b - a < ear
        or b + max(ear, s.keeper_od) / 2 + arm.tripod.clearance > flange
    ):
        raise SpecError("case keeper loses support or fouls the drum")
    rear, front = s.flange_offsets
    if not (
        rear + s.collar / 2 < motor.shaft_from_end - length - fit - s.wall
        and front - s.collar / 2 > motor.shaft_from_end + fit + s.wall
        and 0
        < s.sleeve_gap
        < arm.bank.cradle.fit + s.case_inner - arm.tube.outer / 2 - s.wall
        and min(s.oil_gap, s.friction_speed, s.bank_travel, s.race_land) > 0
        and min(
            s.bank_delay, s.wire_rate, s.bank_drag, s.bank_friction, s.oil_viscosity
        )
        >= 0
    ):
        raise SpecError("invalid rotating carrier or damper")
    race = catalog.load().bearings[s.race]
    land = (race.bore + race.outer) / 4 + s.sleeve_gap
    if not (
        arm.tube.outer < race.bore
        and land
        <= s.oil_band[0]
        < s.oil_band[1]
        < s.encoder_ring[0]
        < s.encoder_ring[1]
        and min(s.read_gap, s.spoke_width, s.backing - 2 * s.sleeve_gap) > 0
    ):
        raise SpecError("invalid bearing or shear annulus")
    radius, spacing = s.sensor_bolts
    hole = c.bolts["m3"].clearance / 2
    tangent, radial = s.sensor_centre
    length, width, height = s.sensor_box
    if (
        min(length, width, height, s.sensor_mass, s.line_compliance, s.minimum_tension)
        <= 0
        or not 0 < s.takeup_reserve < s.pull
        or spacing <= 2 * hole
        or math.hypot(radius, spacing / 2) + hole + s.wall > s.mount_radius
        or radius - hole <= arm.tube.outer / 2 + s.wall
        or abs(tangent) + spacing / 2 + hole > width / 2
        or abs(radius - radial) + hole > height / 2
    ):
        raise SpecError("invalid downstream sensor space or flange holes")


def stock_links(arm, split):
    """Use one full stock tube per link, after the wrist replaces the yoke."""
    length = arm.tube.length
    clamps = hubs.layout(arm)
    upper = length + clamps.shoulder.start + clamps.elbow_clamp.start
    fore = length - split.rear + arm.tripod.guide + arm.tripod.fan

    def span(name, distance, cut):
        link = arm.links[name]
        start, end = link.hubs
        return replace(
            link, end=(distance, 0, 0), cut=cut, hubs=(start, replace(end, x=distance))
        )

    # Keep the common hub datums. shaft.fixed installs the stock tube on the fork.
    return {
        "upper_arm": span("upper_arm", upper, length),
        "forearm": span("forearm", fore, fore - arm.arm.socket - arm.arm.bracket),
    }


def configure(arm):
    s = arm.split
    lo, hi = s.command
    if hi - lo < 180 or not s.range[0] < lo < hi < s.range[1]:
        raise SpecError("need 180 degrees inside the modeled elbow range")
    if not (s.guide[0] < s.guide[1] < hi and s.lift - hi >= s.crank_min):
        raise SpecError("fold conflicts with guide or absolute forearm limit")
    low, high = s.guided_lifts
    travel = arm.joints[1].range
    if not (travel[0] <= low <= s.lift <= high <= travel[1] and s.cable_gap >= 0):
        raise SpecError("guided lift band must lie in lift travel around the demo")
    if s.centres <= 3 * s.pinion or s.lane * 2 <= arm.tendon.line:
        raise SpecError("roll wheels or line lanes overlap")
    check_bank(arm)
    if s.enabled:
        check_wrap(arm)
        return arm
    # Put the wrist-side edge of the front tie land on the common normal
    # (x = 0). Translate every station on the roll assembly by the same amount.
    shift = -(arm.arm.roll_core[1] + s.bearing_shift + arm.arm.edge)
    bearing_shift = s.bearing_shift + shift
    s = replace(
        s, enabled=True, spindle=s.spindle + shift + s.bank_shift, rear=s.rear - shift
    )
    # Only the opposed winch and its cradle move behind the stock tube.
    shift -= s.drive_setback
    drive = arm.compact
    link = arm.links["elbow_hub"]
    c = s.counterweight
    b = arm.balance
    if (
        not 0 < c.bore < c.journal < c.radius - c.rim / 2
        or c.elbow_eye <= c.journal + arm.arm.edge
    ):
        raise SpecError("invalid forearm reference journal or eye")
    lift = replace(
        b.lift,
        part=c.parts[0],
        twins=c.twins[0],
        cable=c.cables[0],
        minimum=c.posts[0],
        maximum=c.posts[0],
    )
    crank = replace(
        b.crank,
        part=c.parts[1],
        twins=c.twins[1],
        cable=c.cables[1],
        lane=c.eye_lane,
        minimum=c.posts[1],
        maximum=c.posts[1],
    )
    coils = sorted((lane, s.outer) for s in (lift, crank) for lane in s.lanes)
    for (y0, d0), (y1, d1) in itertools.pairwise(coils):
        if y1 - y0 < (d0 + d1) / 2 + b.trial_gap:
            raise SpecError("balance springs interfere")
    if min(c.bias) < 0:
        raise SpecError("negative spring bias load")
    result = replace(
        arm,
        split=s,
        capstan=replace(
            arm.capstan, return_discs=s.return_layers, brace_span=s.first_tie
        ),
        compact=replace(
            drive,
            travel=s.slot_travel,
            belt_x=drive.belt_x + shift,
            servo_face=drive.servo_face + shift,
            bolts=tuple(x + shift for x in drive.bolts),
        ),
        balance=replace(
            b,
            lift_eye=c.lift_eye,
            spring_back=s.shoulder.back,
            return_height=s.shoulder.top,
            eye_height=s.shoulder.eye,
            lift=lift,
            crank=crank,
        ),
        arm=replace(
            arm.arm,
            anchor=c.elbow_eye,
            anchor_angle=c.phase,
            post=c.posts[0],
            roll_bearings=tuple(x + bearing_shift for x in arm.arm.roll_bearings),
            roll_core=tuple(x + bearing_shift for x in arm.arm.roll_core),
        ),
        links=arm.links
        | stock_links(arm, s)
        | {"elbow_hub": replace(link, end=(0, 0, s.height))},
        joints=tuple(
            replace(j, range=s.range, drive=replace(j.drive, crank_min=s.crank_min))
            if j.name == "elbow_flex"
            else j
            for j in arm.joints
        ),
        bank=replace(arm.bank, pull=s.pull, setback=s.rear, exit_radius=s.inlet),
        wide_wrist=replace(
            arm.wide_wrist,
            housing=s.housing,
            loop_clock=s.clock,
            loop_bias=s.bias,
            top=s.top,
            lower=s.lower,
            bar_span=s.bars,
        ),
        stops=replace(arm.stops, hand_guide=s.guide),
    )
    if s.crank_min < crank_floor(result):
        raise SpecError("forearm floor lets the spring cable reach the lift spacers")
    check_wrap(result)
    return result


def check_wrap(arm):
    # Use the installed length including the drive setback for shaft twist.
    reserve, half = winding(arm)
    if not 0 < arm.split.reserve <= reserve or half >= arm.compact.pretension:
        raise SpecError("insufficient roll wrap or strand pretension at torque limit")


def spacer_sweep(arm):
    """Radius the lift journal spacers sweep about the shoulder axis, metres."""
    stock = catalog.load()
    radius = max(math.hypot(*hole.at) for hole in hubs._boss_holes(stock))
    return radius + stock.spacers["m3"].outer / 2


def cable_gap(slide, angle, sweep, cable_radius):
    """Spring cable surface to the swept spacers at a crank angle in radians.

    The cable leaves the follower eye for the front sheave. Fold turns the
    spacers past that line, so every clocking is bounded by the sweep.
    """
    p = slide.pull(angle)
    dx, dz = -math.sin(p.tangent), math.cos(p.tangent)
    along = max(0.0, -(p.x * dx + p.z * dz))
    return math.hypot(p.x + along * dx, p.z + along * dz) - sweep - cable_radius


def crank_floor(arm, step=0.1):
    """Lowest lift minus fold in degrees keeping `cable_gap` to the spacers.

    Scan down from the top of crank travel, so the floor is the first angle
    below which the cable would cross the spacer sweep.
    """
    s = arm.split
    slide = balance.slides(arm)[1]
    sweep = spacer_sweep(arm)
    radius = arm.balance.cable_radius
    angle = arm.joints[1].range[1] - s.range[0]
    while angle - step >= -180:
        below = round(angle - step, 6)
        if cable_gap(slide, math.radians(below), sweep, radius) < s.cable_gap:
            break
        angle = below
    return angle


def guide(arm, lift, fold):
    """Degrees. The deep fold is only commanded inside the screened lift band."""
    s = arm.split
    low, high = s.guide
    fold = min(fold, lift - arm.drive.crank_min)
    band = s.guided_lifts
    if not band[0] <= lift <= band[1]:
        fold = min(low, fold)
    return fold, min(1, max(0, (fold - low) / (high - low)))

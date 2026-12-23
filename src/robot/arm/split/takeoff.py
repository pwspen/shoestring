"""Two opposed, anchored cords transfer elbow rotation to the free spring wheel."""

import math

from robot.arm import catalog, hubs, router
from robot.arm.sheet import Hole, Placed, Sheet, circle_holes
from robot.arm.solid import Solid
from robot.arm.spec import SpecError
from robot.arm.split.bank import X, Y, Z, form, rod
from robot.arm.turned import Section


def reserve(arm):
    """Minimum wrap on any end, in degrees. Each end starts with half a turn."""
    lo, hi = arm.split.range
    return 180 - (hi - lo) / 2


def fasteners(arm):
    c = arm.split.counterweight
    return circle_holes(
        3, c.journal + c.radius, catalog.load().bolts["m3"].clearance, start=math.pi / 6
    )


def pockets(arm):
    c = arm.split.counterweight
    mid = math.radians(sum(arm.split.range) / 2)
    radial = math.sin(mid) * X - math.cos(mid) * Z
    root = c.radius - arm.capstan.cord / 2
    for sign in (-1, 1):
        yield sign, sign * radial, sign * c.channel, (c.journal + root) / 2


def trims(arm):
    """Captive steel spacers between each swaged end and its shoulder."""
    c, t = arm.split.counterweight, arm.split.tension
    outer = c.channel - t.fit
    bore = arm.capstan.groove_radius
    for sign, n, y, seat in pockets(arm):
        thickness = t.trim[0 if sign < 0 else 1]
        face = (c.lane + y) * Y + seat * n
        if not (
            0 < t.shim_step <= thickness
            and bore < outer
            and seat - thickness - t.stopper > c.journal
        ):
            raise SpecError("reference trim cannot seat")
        back = face - thickness * n
        yield rod(arm, f"reference_trim{sign}", back, face, outer, bore=bore)
        yield rod(
            arm, f"reference_stop{sign}", back - t.stopper * n, back, outer, bore=bore
        )


def wheel(arm, driver):
    c = arm.split.counterweight
    origin = c.lane * Y
    half = c.width / 2
    groove = arm.capstan.groove_radius
    outer, root = c.radius + c.rim, c.radius - arm.capstan.cord / 2
    if not (0 < groove < c.channel < half - groove and reserve(arm) > 0):
        raise SpecError("reference cord crosses a lip or unwinds")
    bore = arm.capstan.bore / 2 if driver else c.journal
    points = [(outer, -half)]
    cuts = []
    # At mid-fold the top run ends on the underside of each wheel.
    # At zero fold the ports are advanced by half travel about -Y.
    for sign, n, y, seat in pockets(arm):
        points.extend(
            (
                (outer, y - groove),
                (root, y - groove),
                (root, y + groove),
                (outer, y + groove),
            )
        )
        cuts.append(
            router.cylinder("cut", origin + y * Y, Y, n, groove, seat, outer + groove)
        )
        if not driver:
            # Counterbore up to a flat radial seat. Install before the journal.
            cuts.append(
                router.cylinder("cut", origin + y * Y, Y, n, c.channel, 0, seat)
            )
            continue
        cuts.append(
            router.cylinder(
                "cut",
                origin + seat * n,
                X,
                Y,
                groove + c.rim,
                min(y, sign * half),
                max(y, sign * half),
            )
        )
    points.extend(((outer, half), (bore, half)))
    start = -half
    holes = fasteners(arm)
    if driver:
        layout = hubs.layout(arm)
        start = layout.fork_inner + layout.t - c.lane
        if start >= -half:
            raise SpecError("reference wheel reaches fork")
        points.extend(((bore, start), (c.journal, start), (c.journal, -half)))
        holes = hubs._boss_holes(catalog.load())
    else:
        points.append((bore, -half))
    for h in holes:
        x, z = h.at
        cuts.append(
            router.cylinder(
                "cut",
                origin + x * X + z * Z,
                X,
                Y,
                h.diameter / 2,
                start - groove,
                half + groove,
            )
        )
    name = "reference_driver" if driver else "reference_follower"
    return form(arm, name, [Section("new", origin, X, Y, tuple(points)), *cuts])


def solids(arm, name):
    c = arm.split.counterweight
    if name == "elbow_hub":
        yield wheel(arm, True)
    if name != "upper_arm":
        return
    length = arm.links["upper_arm"].length
    stock = catalog.load()
    t = stock.sheets[c.flange].thickness
    r = arm.capstan.cord / 2
    # Each cord winds and unwinds equally on the two drums. Allocate both
    # half-wraps to its straight run, as a distributed inertia approximation.
    mass = (
        arm.materials["tendon"].density
        * math.pi
        * r
        * r
        * (length + math.tau * c.radius)
    )
    for sign in (-1, 1):
        start = (c.lane + sign * c.channel) * Y + sign * c.radius * Z
        yield rod(
            arm, f"reference_strand{sign}", start, start + length * X, r, "tendon", mass
        )
    start = hubs.layout(arm).shoulder.head_face
    end = c.lane + c.width / 2 + t
    yield Solid(
        "reference_journal",
        "tube",
        (c.journal, c.bore, end - start),
        (0, (start + end) / 2, 0),
        "y",
        "acetal",
        arm.materials["acetal"].density,
    )
    yield wheel(arm, False)
    yield from trims(arm)
    phase = math.radians(c.phase)
    eye = Hole(
        (c.elbow_eye * math.cos(phase), c.elbow_eye * math.sin(phase)),
        stock.bolts["m3"].clearance,
    )
    plate = Sheet(
        "reference_flange",
        c.flange,
        t,
        arm.materials["aluminium"].density,
        disc=2 * (c.elbow_eye + arm.arm.edge),
        holes=(Hole((0, 0), 2 * c.journal), eye, *fasteners(arm)),
    )
    yield hubs._sheet(plate.name, Placed(plate, "XZ", end - t), plate.density)

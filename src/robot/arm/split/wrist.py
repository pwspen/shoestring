"""External wrist paths and three independent Bowden seats."""

import itertools

import numpy as np

from robot.arm import bowden, cardan, claw, router, routing, tripod
from robot.arm.sheet import Hole, Placed, Sheet, wrap
from robot.arm.solid import with_mass
from robot.arm.spec import SpecError
from robot.arm.split.bank import FEED_ORDER, X, axes, departures, ends, rod


def feeds(arm):
    t = arm.tripod
    ports = np.array(bowden.ports(t)) * arm.split.inlet / t.radius
    start = departures(arm)
    finish = np.column_stack((np.full(3, -t.guide - t.fan), ports))
    throat = np.column_stack(
        (
            [arm.split.top[0], arm.wide_wrist.lower[0], arm.wide_wrist.lower[0]],
            routing.outlets(arm)[:3],
        )
    )
    return [np.stack((a, b)) for a, b in zip(start[:3], throat, strict=True)] + [
        np.stack((a, b, b + (t.flange - t.ferrule_depth) * X))
        for a, b in zip(start[3:], finish, strict=True)
    ]


def sensor_entries(arm):
    """Fixed rear eyes retain the neutral drum departure directions."""
    s = arm.split
    start = ends(arm)[1]
    length, width, height = s.sensor_box
    y, z = s.sensor_centre
    for i, path in zip(FEED_ORDER, feeds(arm), strict=True):
        n, t = axes(arm, i)
        a, b = path[:2] + arm.links["forearm"].length * X
        if not a[0] < start < start + length < b[0]:
            raise SpecError("sensor space outside free tendon span")
        point = a + (b - a) * ((start - a[0]) / (b[0] - a[0]))
        if (
            min(width / 2 - abs(point @ t - y), height / 2 - abs(point @ n - z))
            < arm.tendon.line / 2
        ):
            raise SpecError(f"line misses sensor space at station {i + 1}")
        yield i, point


def sensor_exits(arm):
    s = arm.split
    length, _, height = s.sensor_box
    tangent, radius = s.sensor_centre
    if abs(s.exit_land - radius) + arm.tendon.line / 2 > height / 2:
        raise SpecError("line misses sensor space at exit")
    for i, entry in sensor_entries(arm):
        n, t = axes(arm, i)
        yield i, (entry[0] + length) * X + s.exit_land * n + tangent * t


def leads(arm):
    """Neutral polylines in the shaft frame. Points 2 and 3 straddle roll."""
    shift = arm.links["forearm"].length * X
    for j, (path, (_, entry), (_, exit_point)) in enumerate(
        zip(feeds(arm), sensor_entries(arm), sensor_exits(arm), strict=True)
    ):
        a, b = path[:2] + shift
        # The upper strand turns at the cap relief before entering its flare.
        if j == 0:
            x = arm.tube.length - arm.split.rear
            yield np.vstack(
                (a, entry, exit_point, a + (b - a) * (x - a[0]) / (b[0] - a[0]), b)
            )
        else:
            yield np.vstack((a, entry, exit_point, path[1:] + shift))


def cartridge(arm):
    t = arm.tripod
    x = arm.links["forearm"].length - t.guide - t.fan
    frames = list(router.stations(arm, tripod.eyes(arm)))
    holes = tuple(h for _, _, pair in frames for h in pair) + cardan.holes(False)
    ports = tuple(tuple(b[1:]) for _, b, _ in feeds(arm)[3:])
    alu = arm.materials["aluminium"].density
    shoulder = t.flange - t.ferrule_depth
    rear = Sheet(
        "split_seat",
        "",
        shoulder,
        alu,
        disc=arm.tube.outer - 2 * (arm.tube.wall + t.clearance),
        holes=cardan.holes(False),
    )
    yield claw._profile("wrist_seat", Placed(rear, "YZ", x), "aluminium")
    # Counterbores seat against separate washers behind the enlarged cap.
    bore = tuple(Hole(p, t.housing_od + 2 * t.running) for p in ports)
    outline, corners = wrap(holes + bore, t.brace_pad)
    offset, diameter = arm.split.relief
    relief = tuple(
        Hole(tuple(np.array(p) * offset / arm.split.inlet), diameter, "plain")
        for p in ports
    )
    # The top line crosses the cap outside the tube. Drill on its mid-plane tangent.
    a, b = feeds(arm)[0]
    point = a + (b - a) * (
        (-t.guide - t.fan + shoulder + t.ferrule_depth / 2 - a[0]) / (b[0] - a[0])
    )
    relief += (
        Hole(
            tuple(point[1:]),
            arm.tendon.line
            + 2 * (t.clearance + t.running)
            + t.ferrule_depth * abs((b[2] - a[2]) / (b[0] - a[0])),
            "plain",
        ),
    )
    plate = Sheet(
        "split_cap",
        "",
        t.ferrule_depth,
        alu,
        outline,
        corners,
        holes=holes + bore + relief,
    )
    cap = claw._profile(
        "wrist_cartridge", Placed(plate, "YZ", x + shoulder), "aluminium"
    )
    yield with_mass(
        cap, cap.mass + 3 * (t.housing / 2 + t.ferrule_depth) * t.housing_density
    )
    for i, p in enumerate(ports):
        yield rod(
            arm,
            f"ferrule_seat{i}",
            (x, *p),
            (x + shoulder, *p),
            t.brace_pad,
            "aluminium",
            bore=t.line_bore / 2,
        )

    from robot.arm.split import guides

    yield from guides.supports(arm, frames)


def cords(arm):
    """Neutral CAD cable centrelines, dynamic paths are drawn by CableView."""
    from robot.arm.routing import wrist_lines

    origin = arm.links["forearm"].length * X
    paths = [*wrist_lines(arm, 0, 0), *(p - origin for p in leads(arm))]
    for i, path in enumerate(paths):
        for j, (a, b) in enumerate(itertools.pairwise(path)):
            length = np.linalg.norm(b - a)
            if length > 1e-6:
                yield (
                    (i >= 3 and j < 2),
                    rod(
                        arm,
                        f"external_{i}_{j}",
                        origin + a,
                        origin + b,
                        arm.tendon.line / 2,
                        "tendon",
                        arm.tripod.wire_density * length,
                    ),
                )

"""Motor seats and rounded load paths. Housing plates are 11 mm thick."""

from manifold3d import Manifold as M

from robot.arm import bench

from .layout import P, box, housing, mount, pin

BACK = 1000 * (bench.MOTOR.housing[1] + bench.MOTOR.boss[1])
LEFT = P.lift_face - BACK
RIGHT = P.drive_face + BACK
CENTER = (LEFT + RIGHT) / 2


def outline(t):
    """One U cross section in YZ. Leave stock for the edge roundover."""
    from math import cos, pi, sin

    def arc(y, z, r, a):
        for i in range(17):
            angle = a + pi * i / 32
            yield y + r * cos(angle), z + r * sin(angle)

    outside = P.blend + 11
    y0 = -P.height + outside
    y1 = -P.height + 13 + P.blend
    points = [
        (56, RIGHT + 11 - t),
        *arc(y0, RIGHT - P.blend, outside - t, pi / 2),
        *arc(y0, LEFT + P.blend, outside - t, pi),
        (56, LEFT - 11 + t),
        (56, LEFT - t),
        *reversed(list(arc(y1, LEFT + P.blend, P.blend + t, pi))),
        *reversed(list(arc(y1, RIGHT - P.blend, P.blend + t, pi / 2))),
        (56, RIGHT + t),
    ]
    return points


def section():
    from manifold3d import CrossSection

    return (
        CrossSection([outline(P.roundover)])
        .extrude(120)
        .transform(((0, 0, 1, -60), (1, 0, 0, 0), (0, 1, 0, 0)))
    )


def turret():
    from math import hypot

    t = P.roundover
    slope = side_slope(P.cheek_radius)
    w = P.cheek_radius + t * slope - t * hypot(1, slope)
    silhouette = M.batch_hull(
        [
            pin(0, 0, -110, 54 - t, 200, quality=96),
            box(0, -P.height + t + 0.5, -110, 2 * w, 1, 200),
        ]
    )
    core = section() ^ silhouette
    # Neck the floor around the Ø50 pan boss to clear the descending strand.
    for s in (-1, 1):
        core -= (
            pin(0, 0, -100, P.waist_radius + t, 200, quality=180)
            .rotate((-90, 0, 0))
            .translate((s * (P.waist + P.waist_radius), 0, CENTER))
        )
    blank = core.minkowski_sum(M.sphere(t, quality=24))
    for z in (LEFT - 11, RIGHT):
        blank -= pin(0, 0, z - 1, 39, 13)
        for x, y in housing():
            blank -= pin(x, y, z - 1, bench.CLEAR / 2, 13)
    pan = blank.translate((0, P.height, -CENTER)).rotate((90, 0, 0))
    return mount(pan, 35).rotate((-90, 0, 0)).translate((0, -P.height, CENTER))


def side_slope(half):
    """X per Y for the line from the foot to a tangent of the Ø108 seat."""
    from math import sqrt

    return (54 * sqrt(P.height**2 + half**2 - 54**2) - half * P.height) / (
        P.height**2 - 54**2
    )


def table_lands():
    return [(0, 0, 55), *((x, y, 14) for x in (-70, 70) for y in (-18, 18))]


def table():
    """Clamping lands remain solid. A side race leaves the underside flat."""
    body = M.batch_hull(
        [pin(x, y, -P.base_depth, r, P.base_depth) for x, y, r in table_lands()]
    )
    body -= pin(0, 0, -14, 35, 15)
    body -= box(0, 43, -12, 18, 48, 13)
    for x, y in housing():
        body -= pin(x, y, -P.base_depth - 1, bench.CLEAR / 2, P.base_depth + 2)
        body -= pin(x, y, -P.base_depth - 1, 4.5, P.base_depth - 10)
    return body


def feet():
    return [(x, y) for x, y in housing() if abs(x) > 40]


def tie_slots():
    return [(x, y) for x in (-29, -17, 17, 29) for y in (-17, 17)]


def bridge():
    """Underside on the rear of the stationary housing plate."""
    points = feet()
    plate = M.batch_hull([pin(x, y, 20, 6, 4) for x, y in points])
    for x, y in points:
        plate += pin(x, y, 0, 6, 22)
        plate -= pin(x, y, -1, bench.CLEAR / 2, 26)
    for x, y in tie_slots():
        plate -= box(x, y, 19, 6, 3, 7)
    return plate

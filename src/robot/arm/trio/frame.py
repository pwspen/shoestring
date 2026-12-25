"""Motor seats and rounded load paths. Housing plates are 11 mm thick."""

from manifold3d import Manifold as M

from robot.arm import bench

from .layout import P, box, housing, mount, pin

BACK = 1000 * (bench.MOTOR.housing[1] + bench.MOTOR.boss[1])
LEFT = P.lift_face - BACK
RIGHT = P.drive_face + BACK
CENTER = (LEFT + RIGHT) / 2


def holes(body):
    body -= pin(0, 0, -1, 39, 13)
    for x, y in housing():
        body -= pin(x, y, -1, bench.CLEAR / 2, 13)
    return body


def turret():
    floor = pin(0, 0, 0, 35, 13)
    ring = pin(0, 0, 0, 54, 11)
    # A narrow tangent at each foot flows into the housing ring.
    leg = M.batch_hull(
        [ring, pin(0, -P.height + P.cheek_radius, 0, P.cheek_radius, 11)]
    )
    leg = holes(leg)
    for z in (LEFT - 11, RIGHT):
        # Pan coordinates before rotation about X. Local Y maps to -Z.
        pad = pin(0, CENTER - z - 5.5, 0, 5.5, 13)
        ends = [pad.translate((x, 0, 0)) for x in (-25, 25)]
        floor = M.batch_hull([floor, *ends])
    floor = mount(floor, 35).rotate((-90, 0, 0)).translate((0, -P.height, CENTER))
    for z in (LEFT - 11, RIGHT):
        sign = 1 if z == RIGHT else -1
        # Round inside haunch under each motor, clear of its housing.
        toe = pin(0, z + 5.5, -P.height, 5.5, 39)
        base = pin(0, z + 5.5 - sign * 23, -P.height, 6, 12)
        rib = M.batch_hull([toe, base]).rotate((90, 0, 0))
        # Local XZ profile extruded across the foot.
        floor += leg.translate((0, 0, z))
        for x in (-19, 19):
            floor += rib.mirror((0, 1, 0)).translate((x, 0, 0))
    return floor


def table():
    """Clamping lands remain solid. A side race leaves the underside flat."""
    body = M.batch_hull(
        [
            pin(0, 0, -P.base_depth, 55, P.base_depth),
            *(
                pin(x, y, -P.base_depth, 14, P.base_depth)
                for x in (-70, 70)
                for y in (-18, 18)
            ),
        ]
    )
    body -= pin(0, 0, -14, 35, 15)
    body -= box(0, 43, -12, 18, 48, 13)
    for x, y in housing():
        body -= pin(x, y, -P.base_depth - 1, bench.CLEAR / 2, P.base_depth + 2)
        body -= pin(x, y, -P.base_depth - 1, 4.5, P.base_depth - 10)
    return body


def bridge():
    """Underside on the rear of the stationary housing plate."""
    points = [(x, y) for x, y in housing() if abs(x) > 40]
    plate = M.batch_hull([pin(x, y, 20, 6, 4) for x, y in points])
    for x, y in points:
        plate += pin(x, y, 0, 6, 22)
        plate -= pin(x, y, -1, bench.CLEAR / 2, 26)
    for x in (-29, -17, 17, 29):
        for y in (-17, 17):
            plate -= box(x, y, 19, 6, 3, 7)
    return plate

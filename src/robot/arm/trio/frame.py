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
    # Motor rear at local z=0. Two arched legs leave room for the driver.
    body = holes(pin(0, 0, 0, 55, 11)).translate((0, 0, -11))
    for s in (-1, 1):
        runners = [pin(s * 65, y, -85, 16, 11) for y in (-56, 56)]
        root = pin(s * 55, 0, -12, 9, 12)
        body += M.batch_hull(runners)
        for y in (-31, 31):
            body += M.batch_hull([root, pin(s * 64, y, -77, 11, 4)])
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

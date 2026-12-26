"""Both tube centers at Z=0. Ears on the upper link share a clocking flat."""

from manifold3d import Manifold as M

from robot.arm import bench

from .layout import AXLE, P, S, bolt_y, box, mount, pin

BACK = -AXLE.length / 2
INNER = P.hub + AXLE.spacer
SCREWS = (BACK + INNER) / 2, -(BACK + INNER) / 2
STOP_X = P.support_seat + 4
STOP_Y = (P.fore_offset - P.offset) / 2
STATIONS = (12, P.socket - 12)


def along(x, z, r, length):
    return pin(0, 0, 0, r, length).rotate((0, 90, 0)).translate((x, 0, z))


def socket(start):
    shell = along(start - 7, 0, S, P.socket + 7)
    shell += box(start + P.socket / 2, 0, -35, P.socket, 18, 35)
    shell -= along(start, 0, bench.BORE / 2, P.socket + 1)
    shell -= box(start + P.socket / 2, 0, -37, P.socket + 2, 2, 37)
    for x in STATIONS:
        shell -= bolt_y(start + x, -29, 24)
    return shell


def lift():
    # Rear web passes behind the pinion, then curves into the center plane.
    pad = pin(0, 0, P.lift_face, 28, P.web)
    knee = pin(P.seat - 19, -P.offset, P.lift_face, 18, P.web)
    throat = along(P.seat - 7, 0, S, 6).translate((0, -P.offset, 0))
    web = M.batch_hull([pad, knee]) + M.batch_hull([knee, throat])
    web = mount(web.translate((0, 0, -P.lift_face)), 60).translate((0, 0, P.lift_face))
    return web + socket(P.seat).translate((0, -P.offset, 0))


def support(stop=True):
    # Both arms pinch the same stock shaft. The inner spacers bear only
    # on the stationary races. Keep an open throat between the cheeks.
    height = -BACK - INNER
    hub = pin(0, 0, BACK, 14, height)
    knee = pin(-P.support_seat + 15, -P.offset, BACK, 14, height)
    throat = along(-P.support_seat + 1, 0, 12, 6).translate((0, -P.offset, -12))
    arm = M.batch_hull([hub, knee]) + M.batch_hull([knee, throat])
    arm += box(12, 0, BACK, 24, 18, height)
    arm -= pin(0, 0, BACK - 1, AXLE.bore, height + 2)
    arm -= box(12, 0, BACK - 1, 24, 1.6, height + 2)
    arm -= bolt_y(17, SCREWS[0], 20)
    body = arm + arm.mirror((0, 0, 1))
    body += socket(P.support_seat).rotate((0, 0, 180)).translate((0, -P.offset, 0))
    if stop:
        body += box(-STOP_X, STOP_Y - 2, -7, 12, 4, 14)
    return body


def forearm(stop=True):
    neck = M.batch_hull(
        [
            along(30, 0, 15, 2).translate((0, -23, 0)),
            along(P.fore_seat - 7, 0, S, 6).translate((0, -P.fore_offset, 0)),
        ]
    )
    body = neck + socket(P.fore_seat).rotate((-90, 0, 0)).translate(
        (0, -P.fore_offset, 0)
    )
    if stop:
        body += box(STOP_X, -STOP_Y - 2, -7, 12, 4, 14)
    return body

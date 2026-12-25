"""Both tube centers at Z=0. Ears on the upper link share a clocking flat."""

from manifold3d import Manifold as M

from robot.arm import bench

from .layout import AXLE, P, S, bolt_y, box, mount, pin

SHAFT_END = P.hub + AXLE.spacer + AXLE.collar + 0.5
BACK = SHAFT_END - AXLE.length
FRONT = -P.rim - AXLE.spacer
SCREWS = (BACK + 8, FRONT - 8)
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


def support():
    height = FRONT - BACK
    hub = pin(0, 0, BACK, 14, height)
    knee = pin(-P.support_seat + 15, -P.offset, BACK, 14, height)
    throat = along(-P.support_seat + 1, 0, S, 6).translate((0, -P.offset, 0))
    body = M.batch_hull([hub, knee]) + M.batch_hull([knee, throat])
    body += box(12, 0, BACK, 24, 18, height)
    body -= pin(0, 0, BACK - 1, AXLE.bore, height + 2)
    body -= box(12, 0, BACK - 1, 24, 1.6, height + 2)
    for z in SCREWS:
        body -= bolt_y(17, z, 20)
    return body + socket(P.support_seat).rotate((0, 0, 180)).translate(
        (0, -P.offset, 0)
    )


def forearm():
    # Turn the ears outward in-plane, leaving both cord lanes open.
    neck = M.batch_hull(
        [
            along(30, 0, 18, 2).translate((0, -23, 0)),
            along(P.fore_seat - 7, 0, S, 6).translate((0, -P.fore_offset, 0)),
        ]
    )
    return neck + socket(P.fore_seat).rotate((-90, 0, 0)).translate(
        (0, -P.fore_offset, 0)
    )

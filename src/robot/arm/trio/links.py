"""End-loaded split sockets, keyed to a common pair of ear flats."""

from manifold3d import Manifold as M

from robot.arm import bench

from .layout import AXLE, P, S, bolt_y, box, mount, pin


def along(x, z, r, length):
    return pin(0, 0, 0, r, length).rotate((0, 90, 0)).translate((x, 0, z))


def socket(start, side):
    z = side * P.offset
    shell = along(start - 7, z, S, P.socket + 7)
    # Tangent transition to a flat washer seat. Leave the slit open at the mouth.
    ear = box(start + P.socket / 2, 0, min(z, z + side * 35), P.socket, 18, 35)
    shell += ear
    shell -= along(start, z, bench.BORE / 2, P.socket + 1)
    shell -= box(start + P.socket / 2, 0, min(z, z + side * 37), P.socket + 2, 2, 37)
    for x in (start + 13, start + P.socket - 13):
        shell -= bolt_y(x, z + side * 29, 24)
    return shell


def lift():
    # Only the boss pad may project into the housing diameter.
    pad = pin(0, 0, P.lift_face, 28, 27)
    end = pin(P.seat - 19, 0, P.lift_face, 18, 27)
    web = M.batch_hull([pad, end])
    web += M.batch_hull(
        [along(P.seat - 19, -39, 12, 1), along(P.seat - 7, -P.offset, S, 6)]
    )
    web = mount(web.translate((0, 0, -P.lift_face)), 40).translate((0, 0, P.lift_face))
    return web + socket(P.seat, -1)


def support():
    # Split towards +X. A steel collar on the far side retains the bearing pair.
    hub = pin(0, 0, -70, 14, 48)
    body = M.batch_hull([hub, along(-P.seat + 1, -P.offset, S, 6)])
    body += box(12, 0, -70, 24, 18, 48)
    body -= pin(0, 0, -71, AXLE.bore, 50)
    body -= box(12, 0, -71, 24, 1.6, 50)
    for z in (-59, -33):
        body -= bolt_y(17, z, 20)
    return body + socket(P.seat, -1).rotate((0, 0, 180))


def forearm():
    # Keep the first 15 mm around the axis clear for collar access.
    foot = pin(34, 0, P.rim - 1, 15, 7)
    return M.batch_hull([foot, along(P.fore_seat - 7, P.offset, S, 6)]) + socket(
        P.fore_seat, 1
    )

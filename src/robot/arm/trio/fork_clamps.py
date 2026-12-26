"""Stationary fork drillings and transverse loading gauges in bench coordinates."""

from robot.arm import bench

from . import links
from .layout import AXLE, P, box, pin

AXLE_X = 17


def stations():
    for distance in links.STATIONS:
        yield -P.support_seat - distance, -links.PINCH


def place(tool):
    """Local +Z is the screw axis, -Y the open end of the nut slot."""
    for x, y in stations():
        yield tool.translate((x, y, 0))
    # Rotate the open end towards +X, then put the nut on the +Y side.
    across = tool.rotate((0, 0, 90)).rotate((-90, 0, 0))
    for z in links.SCREWS:
        yield across.translate((AXLE_X, 0, z))


def trim(body):
    end = P.support_seat + P.socket
    body -= links.along(-end - 1, 0, bench.BORE / 2, P.socket + 1)
    body -= links.along(-P.support_seat - 1, 0, P.fork_throat, P.fork_lip + 1)
    body -= box(-end + P.socket / 2, -30, -1, P.socket + 2, 60, 2)
    body -= pin(0, 0, -50, AXLE.bore, 100)
    body -= box(25, 0, -50, 50, 1.6, 100)
    for side in (-1, 1):
        body -= box(17, 0, links.END, 64, 100, 40).scale((1, 1, side))
    for tool in (
        pin(0, 0, -50, 2.25, 100),
        pin(0, 0, -50, 5.7, 50 - links.NUT_SEAT),
        links.nut_tool(),
    ):
        for cutter in place(tool):
            body -= cutter
    return body


def bearings():
    """Minimum coverage at the seats. The optimizer owns the connecting material."""
    tube = links.along(
        -P.support_seat - P.socket, 0, bench.BORE / 2 + 2.8, P.socket + P.fork_lip
    )
    jaw = pin(0, 0, links.FRONT, 9, P.fork_wall)
    result = tube + jaw + jaw.mirror((0, 0, 1))
    for land in place(pin(0, 0, -links.NUT_SEAT, 6, links.NUT_SEAT + links.BOSS_TOP)):
        result += land
    length, width = P.fork_land
    result += box(-P.support_seat - P.socket / 2, 0, -P.fork_flat, length, width, 1)
    return trim(result)

"""Available rotor stock from stationary hardware and departing strands in rotor coordinates."""

from functools import cached_property

import numpy as np
import shapely
from manifold3d import Manifold as M
from manifold3d import OpType
from scipy import ndimage

from . import links
from .layout import AXLE, LINE, TUBE, ZERO, P, pin


def screws():
    for z in links.SCREWS:
        yield pin(17, 0, -16, 5, 32).rotate((90, 0, 0)).translate((0, 0, z))
    for x in links.STATIONS:
        yield pin(-P.support_seat - x, -links.PINCH, -16, 5, 32)


def stationary(support):
    tube = links.along(-P.support_seat - 45, 0, TUBE, 45)
    shaft = pin(0, 0, -AXLE.length / 2, AXLE.diameter / 2, AXLE.length)
    return support + shaft + tube + M.batch_boolean(list(screws()), OpType.Add)


class Sweep:
    """Rotate polar samples with a periodic sliding maximum over the whole travel."""

    pitch = 0.5
    extent = 90
    angle_step = 0.5

    def __init__(self, d, support):
        fixed = stationary(support)
        # Positive and negative layers are mirrored into the same keep-out.
        step = self.pitch
        r = np.arange(0, self.extent + step, step)[:, None]
        bins = round(360 / self.angle_step)
        angle = np.deg2rad(np.arange(bins) * self.angle_step)[None, :]
        x, y = r * np.cos(angle), r * np.sin(angle)
        z = np.arange(0, 28, step)
        polar = np.zeros((*x.shape, len(z)), bool)
        for k, h in enumerate(z):
            for side in (-1, 1):
                layer = np.zeros_like(x, bool)
                for path in fixed.slice(side * (h + step / 2)).to_polygons():
                    layer ^= shapely.contains_xy(shapely.Polygon(path), x, y)
                polar[:, :, k] |= layer
        # At polar angle a in the rotor, test fixed geometry at a + fold.
        first, last = (
            -round(P.extension / self.angle_step),
            round(P.rotor_fold / self.angle_step),
        )
        width = last - first + 1
        swept = ndimage.maximum_filter1d(polar, width, axis=1, mode="wrap")
        swept = np.roll(swept, -(first + width // 2), axis=1)
        # At each radius the departing ray intersects one azimuth per side.
        # Rotate the free spans into rotor coordinates including their axial lead.
        radius = r[:, 0]
        use = np.where(radius >= 2 * d.r)[0]
        arc = np.arccos(2 * d.r / radius[use])
        folds = np.arange(first, last + 1) * self.angle_step
        rope_reach = 0
        for sign in (-1, 1):
            a = sign * (d.angle + arc[:, None]) - np.deg2rad(folds)
            _, height = d.edge(sign, 2, (folds - ZERO) / 360)
            rope_reach = max(rope_reach, np.abs(height).max() + LINE / 2 + P.fork_gap)
            swept[
                use[:, None],
                np.rint(np.rad2deg(a) / self.angle_step).astype(int) % bins,
                np.rint(np.abs(height) / step).astype(int),
            ] = True
        # Convert back to Cartesian space before offsetting in millimeters.
        n = len(radius) - 1
        i, j = np.mgrid[-n : n + 1, -n : n + 1]
        azimuth = (
            np.rint(np.rad2deg(np.arctan2(j, i)) / self.angle_step).astype(int) % bins
        )
        occupied = swept[
            np.minimum(np.rint(np.hypot(i, j)).astype(int), len(r) - 1), azimuth
        ]
        # A sample represents the lower boundary of a half-mm slab. Pad
        # for interpolation, and include rope radius near the running surface.
        dist = ndimage.distance_transform_edt(~occupied) * step
        self.field = dist.astype(np.float32) - P.fork_gap
        self.field[:, :, z < rope_reach] -= LINE / 2

    def clearance(self, x, y, z):
        a, b, c = np.broadcast_arrays(
            (x + self.extent) / self.pitch,
            (y + self.extent) / self.pitch,
            np.abs(z) / self.pitch,
        )
        return ndimage.map_coordinates(self.field, [a, b, c], order=1, mode="nearest")

    @cached_property
    def side(self):
        # Only the outer web needs this allowance. Keep the complete
        # running band, central bearing faces and knot access in CAD.
        def sdf(x, y, z):
            return float(
                self.field[
                    round((x + self.extent) / self.pitch),
                    round((y + self.extent) / self.pitch),
                    round(z / self.pitch),
                ]
            )

        return M.level_set(sdf, (-88, -88, 7, 88, 88, 25), 1).simplify(0.12)

    def stock(self, finish=False):
        # The radial design limit is artificial. Let the rounded transition
        # extend beyond it without relaxing the swept or axial clearances.
        return self.side ^ (
            pin(
                0,
                0,
                P.rotor_lane,
                87.8 if finish else 86,
                24 - P.rotor_lane,
                quality=180,
            )
            - pin(0, 0, 6, 14.5, 20)
        )

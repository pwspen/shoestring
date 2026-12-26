"""Available rotor stock from stationary hardware and departing strands in rotor coordinates."""

import numpy as np
import shapely
from manifold3d import Manifold as M
from manifold3d import OpType
from scipy import ndimage

from . import links
from .layout import AXLE, TUBE, ZERO, L, P, pin


def screws():
    for z in links.SCREWS:
        yield pin(17, 0, -16, 5, 32).rotate((90, 0, 0)).translate((0, 0, z))
    for x in links.STATIONS:
        yield pin(-P.support_seat - x, -links.PINCH, -16, 5, 32)


def stationary(support):
    tube = links.along(-P.support_seat - L, 0, TUBE, L)
    shaft = pin(0, 0, -AXLE.length / 2, AXLE.diameter / 2, AXLE.length)
    return support + shaft + tube + M.batch_boolean(list(screws()), OpType.Add)


class Sweep:
    """Rotate polar samples with a periodic sliding maximum over the whole travel."""

    pitch = 0.5
    angle_step = 0.5

    def __init__(self, d, support):
        width, depth, _ = P.print_volume
        bottom = -d.fore_offset - 34
        end = P.fore_seat + P.socket
        self.bounds = (
            -width / 2,
            bottom,
            7,
            end,
            bottom + depth,
            P.rotor_half_width + 1,
        )
        # The polar sweep must cover the corners as well as the faces.
        farthest = np.hypot(max(width / 2, end), max(-bottom, bottom + depth))
        self.extent = np.ceil((farthest + P.fork_gap) / 5) * 5
        fixed = stationary(support)
        # Positive and negative layers are mirrored into the same keep-out.
        step = self.pitch
        r = np.arange(0, self.extent + step, step)[:, None]
        bins = round(360 / self.angle_step)
        angle = np.deg2rad(np.arange(bins) * self.angle_step)[None, :]
        x, y = r * np.cos(angle), r * np.sin(angle)
        z = np.arange(0, P.rotor_half_width + 2, step)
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
        strands = np.zeros_like(swept)
        for sign in (-1, 1):
            a = sign * (d.angle + arc[:, None]) - np.deg2rad(folds)
            _, height = d.edge(sign, 2, (folds - ZERO) / 360)
            strands[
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
        index = np.minimum(np.rint(np.hypot(i, j)).astype(int), len(r) - 1)

        def distance(mask):
            return (
                ndimage.distance_transform_edt(~mask[index, azimuth]).astype(np.float32)
                * step
            )

        # Offset only the cable centerlines by their radius. Applying a
        # step offset to the fork at the lane edge creates a false shelf.
        self.field = (
            np.minimum(distance(swept), distance(strands) - d.cord / 2) - P.fork_gap
        )

    def clearance(self, x, y, z):
        a, b, c = np.broadcast_arrays(
            (x + self.extent) / self.pitch,
            (y + self.extent) / self.pitch,
            np.abs(z) / self.pitch,
        )
        return ndimage.map_coordinates(self.field, [a, b, c], order=1, mode="nearest")

    def stock(self):
        # Use the print envelope with the axle centered in X and the
        # clamp at the low Y end. Sample all the way to its far corners.
        def sdf(x, y, z):
            return float(
                self.field[
                    round((x + self.extent) / self.pitch),
                    round((y + self.extent) / self.pitch),
                    round(z / self.pitch),
                ]
            )

        side = M.level_set(sdf, self.bounds, 1, level=0.03).simplify(0.12)
        return side.trim_by_plane((0, 0, 1), P.rotor_lane).trim_by_plane(
            (0, 0, -1), -P.rotor_half_width
        ) - pin(0, 0, 6, 14.5, 20)

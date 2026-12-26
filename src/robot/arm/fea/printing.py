"""Estimates for fused filament parts. Z is normal to the deposited layers."""

from dataclasses import dataclass

import numpy as np
from scipy import ndimage


@dataclass(frozen=True)
class Print:
    walls: int
    width: float
    skins: int
    height: float
    infill: float
    density: float
    z_ratio: float
    shear_ratio: float
    exponent: float

    def __post_init__(self):
        if (
            not 0 < self.infill <= 1
            or min(
                self.walls,
                self.width,
                self.skins,
                self.height,
                self.density,
                self.z_ratio,
                self.shear_ratio,
                self.exponent,
            )
            <= 0
        ):
            raise ValueError("Invalid print parameters")

    def fractions(self, core):
        """Parallel strain mixture of dense shell and homogenized gyroid."""
        return 1 - core * (1 - self.infill), 1 - core * (1 - self.infill**self.exponent)

    def design_core(self, cells, density, pitch):
        """Lagged shell estimate on the design grid, including exposed internal faces."""
        indices = cells - cells.min(axis=0) + 1
        grid = np.zeros(indices.max(axis=0) + 2)
        grid[tuple(indices.T)] = density
        core = np.ones_like(density)
        for axis, depth in enumerate(
            (self.width * self.walls,) * 2 + (self.height * self.skins,)
        ):
            # Integrate the shell fraction from both faces of each coarse brick.
            for sign in (-1, 1):
                remaining = depth / pitch
                for dist in range(1, int(np.ceil(remaining)) + 1):
                    neighbor = ndimage.shift(
                        grid, np.eye(3)[axis] * sign * dist, order=0
                    )[tuple(indices.T)]
                    exposure = np.clip(1 - neighbor / np.maximum(density, 1e-6), 0, 1)
                    core *= 1 - exposure * min(1, remaining - dist + 1)
        return core


class Layers:
    """Sample one line width in XY and one layer in Z, then average into bricks."""

    def __init__(self, part, profile):
        import shapely

        self.volume = part.volume()
        self.step = np.array([profile.width, profile.width, profile.height])
        lo, hi = np.array(part.bounding_box()).reshape(2, 3)
        n = np.ceil((hi - lo) / self.step).astype(int)
        self.axes = [
            low + (np.arange(size) + 0.5) * delta
            for low, size, delta in zip(lo, n, self.step, strict=True)
        ]
        x, y = np.meshgrid(*self.axes[:2], indexing="ij")
        self.distance = np.zeros(n, dtype=np.float32)
        for i, z in enumerate(self.axes[2]):
            layer = np.zeros(x.shape, bool)
            for path in part.slice(float(z)).to_polygons():
                layer ^= shapely.contains_xy(shapely.Polygon(path), x, y)
            self.distance[:, :, i] = ndimage.distance_transform_edt(np.pad(layer, 1))[
                1:-1, 1:-1
            ]
        self.solid = self.distance > 0
        self.interior = ndimage.minimum_filter1d(
            self.solid, size=2 * profile.skins + 1, axis=2, mode="constant"
        )
        self.skins = profile.skins

    def core(self, profile):
        if (
            self.skins != profile.skins
            or profile.height != self.step[2]
            or profile.width != self.step[0]
        ):
            raise ValueError(
                "Reslice for different layer height, skin count or line width"
            )
        return self.interior & (self.distance > profile.walls)

    def estimate(self, profile):
        fraction = float(self.core(profile).sum() / self.solid.sum())
        mass, _ = profile.fractions(fraction)
        return {"core": fraction, "grams": self.volume / 1000 * profile.density * mass}

    def stiffness(self, grid, profile):
        # Sum material samples within each FE cell. Empty space outside
        # the CAD surface is handled by the brick occupancy discretization.
        axes = [np.floor(a / grid.pitch + 0.5).astype(int) for a in self.axes]
        low = np.minimum([a.min() for a in axes], grid.cells.min(axis=0))
        high = np.maximum([a.max() for a in axes], grid.cells.max(axis=0))
        dim = high - low + 1
        i, j, k = [a - l for a, l in zip(axes, low, strict=True)]
        ids = (
            (i[:, None, None] * dim[1] + j[None, :, None]) * dim[2] + k[None, None, :]
        ).astype(np.int32)

        def counts(mask):
            return np.bincount(ids[mask], minlength=dim.prod()).reshape(dim)[
                tuple((grid.cells - low).T)
            ]

        core = counts(self.core(profile)) / np.maximum(1, counts(self.solid))
        return profile.fractions(core)[1]

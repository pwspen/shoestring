"""Regular eight-node solids for density studies and independent CAD resampling."""

from itertools import product

import numpy as np
import shapely
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import splu
from scipy.spatial import cKDTree

CORNERS = np.array(list(product((0, 1), repeat=3)))


def sample(solid, pitch):
    """Cell centers on a shared lattice, including internal voids in slices."""
    low, high = np.array(solid.bounding_box()).reshape(2, 3)
    axes = [
        np.arange(a, b + 1)
        for a, b in zip(
            np.ceil(low / pitch).astype(int),
            np.floor(high / pitch).astype(int),
            strict=True,
        )
    ]
    x, y = np.meshgrid(*axes[:2])
    rows = []
    for z in axes[2]:
        mask = np.zeros(x.shape, bool)
        for path in solid.slice(float(z * pitch)).to_polygons():
            mask ^= shapely.contains_xy(shapely.Polygon(path), x * pitch, y * pitch)
        if mask.any():
            rows.append(np.column_stack((x[mask], y[mask], np.full(mask.sum(), z))))
    return np.vstack(rows)


def element(pitch, young, poisson, material=None):
    """Optional transverse isotropy, full Gauss integration. Engineering shear order xy,yz,zx."""
    mu = young / (2 * (1 + poisson))
    C = np.diag([2 * mu] * 3 + [mu] * 3)
    C[:3, :3] += 2 * mu * poisson / (1 - 2 * poisson)
    if material:
        # Preserve reciprocal lateral compliance. Reduce normal and shear
        # stiffness independently across the deposition plane.
        compliance = np.linalg.inv(C)
        compliance[2, 2] = 1 / (young * material.z_ratio)
        compliance[4, 4] = compliance[5, 5] = 1 / (mu * material.shear_ratio)
        np.linalg.cholesky(compliance)
        C = np.linalg.inv(compliance)
    signs = CORNERS * 2 - 1

    def strain(at):
        b = np.zeros((6, 24))
        for i in range(3):
            j = (i + 1) % 3
            k = (i + 2) % 3
            g = (
                signs[:, i]
                * (1 + signs[:, j] * at[j])
                * (1 + signs[:, k] * at[k])
                / (4 * pitch)
            )
            b[i, i::3] = g
            b[3 + i, j::3] = g
            b[3 + k, k::3] = g
        return b

    K = np.zeros((24, 24))
    for at in signs / np.sqrt(3):
        b = strain(at)
        K += b.T @ C @ b * pitch**3 / 8
    return K, C @ strain(np.zeros(3))


def equivalent(stress):
    """Von Mises stress of a tensor or of its alternating component."""
    xx, yy, zz, xy, yz, zx = stress.T
    return np.sqrt(
        ((xx - yy) ** 2 + (yy - zz) ** 2 + (zz - xx) ** 2) / 2
        + 3 * (xy**2 + yz**2 + zx**2)
    )


class Grid:
    def __init__(self, solid, pitch, young, poisson, material=None):
        self.pitch = pitch
        self.cells = sample(solid, pitch)
        self.points = self.cells * pitch
        xyz, indices = np.unique(
            (self.cells[:, None, :] + CORNERS).reshape(-1, 3),
            axis=0,
            return_inverse=True,
        )
        self.xyz = (xyz - 0.5) * pitch
        self.surface = np.flatnonzero(np.bincount(indices) < 8)
        self.tree = cKDTree(self.xyz[self.surface])
        self.dofs = (3 * indices[:, None] + np.arange(3)).reshape(-1, 24)
        self.K, self.stress = element(pitch, young, poisson, material)

    def patch(self, points, radius):
        """Project a distributed interface load onto nearby boundary nodes."""
        points = np.atleast_2d(points)
        dist, idx = self.tree.query(points, k=12)
        if dist[:, 0].max() > 2 * self.pitch:
            raise ValueError(f"Load misses material by {dist[:, 0].max():.2f} mm")
        w = np.maximum(0, np.maximum(radius, dist[:, :1] + 0.5 * self.pitch) - dist)
        return self.surface[idx], w / w.sum(axis=1, keepdims=True)

    def load(self):
        return np.zeros_like(self.xyz)

    def apply(self, load, points, force, radius):
        idx, w = self.patch(points, radius)
        np.add.at(
            load, idx, w[:, :, None] * np.broadcast_to(force, (len(idx), 3))[:, None, :]
        )

    def setup(self, fixture, loads):
        self.names = list(loads)
        self.loads = np.column_stack([f.ravel() for f in loads.values()])
        self.free = np.flatnonzero(~np.broadcast_to(fixture, self.xyz.shape).ravel())
        self.rows = np.repeat(self.dofs, 24, axis=1).ravel().astype(np.int32)
        self.cols = np.tile(self.dofs, (1, 24)).ravel().astype(np.int32)

    def solve(self, scale):
        n = len(self.loads)
        data = (scale[:, None] * self.K.ravel()).ravel()
        A = coo_matrix((data, (self.rows, self.cols)), shape=(n, n)).tocsc()
        free = self.free
        solve = splu(A[free][:, free], permc_spec="MMD_AT_PLUS_A", diag_pivot_thresh=0)
        u = np.zeros_like(self.loads)
        u[free] = solve.solve(self.loads[free])
        local = u[self.dofs]
        energy = ((self.K @ local) * local).sum(axis=1)
        work = (u * self.loads).sum(axis=0)
        if np.any(work <= 0) or not np.allclose(
            work, scale @ energy, rtol=1e-5, atol=1e-8
        ):
            raise ValueError("Check fixture, disconnected regions or missing load")
        return work, energy, u

    def assess(self, reversals=(), scale=None):
        if scale is None:
            scale = np.ones(len(self.cells))
        work, _, u = self.solve(scale)
        result = {}
        stresses = {}
        for i, name in enumerate(self.names):
            values = (u[:, i][self.dofs] @ self.stress.T) * scale[:, None]
            stresses[name] = values
            zz, yz, zx = values[:, [2, 4, 5]].T
            vm = equivalent(values)
            result[name] = {
                "work": float(work[i]),
                "deflection": float(
                    np.linalg.norm(u[:, i].reshape(-1, 3), axis=1).max()
                ),
                "p95": float(np.percentile(vm, 95)),
                "peak": float(vm.max()),
                "peel": float(zz.max()),
                "layer_shear": float(np.hypot(yz, zx).max()),
            }
        for a, b in reversals:
            # Subtract tensors in the same element before reducing to a scalar.
            alt = (stresses[a] - stresses[b]) / 2
            peak = float(equivalent(alt).max())
            for key in (a, b):
                result[key]["alternating"] = peak
                result[key]["z_amplitude"] = float(np.abs(alt[:, 2]).max())
                result[key]["shear_amplitude"] = float(
                    np.hypot(alt[:, 4], alt[:, 5]).max()
                )
        return result

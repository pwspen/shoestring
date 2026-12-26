"""Multi-load solid isotropic material with penalization on 3D tetrahedra."""

import ngsolve as ng
import numpy as np
from scipy.sparse import diags
from scipy.spatial import cKDTree


def weights(source, target, volume, radius):
    distances = cKDTree(target).sparse_distance_matrix(
        cKDTree(source), radius, output_type="coo_matrix"
    )
    distances.data = radius - distances.data
    kernel = distances.tocsr() @ diags(volume)
    return diags(1 / np.asarray(kernel.sum(axis=1)).ravel()) @ kernel


def optimize(
    mesh, fixed, loaded, forces, editable, fraction, radius, young, poisson, steps=32
):
    """Filter densities across the thickness. Keep prescribed regions solid.

    Minimize a fourth-power mean of per-case compliance ratios. A shared
    factorization solves every load case before the volume-constrained update.
    """
    space = ng.VectorH1(mesh, order=1, dirichlet=fixed)
    density = ng.GridFunction(ng.L2(mesh, order=0))
    u, v = space.TnT()

    def energy(a, b):
        return (
            young
            / (1 + poisson)
            * (
                ng.InnerProduct(ng.Sym(ng.Grad(a)), ng.Sym(ng.Grad(b)))
                + poisson / (1 - 2 * poisson) * ng.div(a) * ng.div(b)
            )
        )

    form = ng.BilinearForm(space, symmetric=True)
    form += density * energy(u, v) * ng.dx
    loads = []
    for force in forces:
        load = ng.LinearForm(space)
        load += ng.InnerProduct(force, v) * ng.ds(loaded, bonus_intorder=4)
        load.Assemble()
        loads.append(load)
    # L2 order zero has one coefficient per volume element.
    xyz = mesh.ngmesh.Coordinates()
    nodes = xyz[mesh.ngmesh.Elements3D().NumPy()["nodes"] - 1]
    volume = np.abs(np.linalg.det(nodes[:, 1:] - nodes[:, :1])) / 6
    xy = nodes.mean(axis=1)[:, :2]
    mask = editable(xy)
    pts, vol = xy[mask], volume[mask]
    kernel = weights(pts, pts, vol, radius)
    cost = kernel.T @ vol
    x = np.ones(len(pts))
    field = ng.GridFunction(space)
    trace = []
    for step in range(steps + 1):
        rho = kernel @ x
        power = min(3, 1 + step / 6)
        scale = density.vec.FV().NumPy()
        scale[:] = 1
        scale[mask] = 0.001 + 0.999 * rho**power
        form.Assemble()
        inverse = form.mat.Inverse(space.FreeDofs(), inverse="sparsecholesky")
        energies = []
        external = []
        for load in loads:
            field.vec.data = inverse * load.vec
            external.append(ng.InnerProduct(load.vec, field.vec))
            energies.append(
                ng.Integrate(energy(field, field), mesh, element_wise=True)
                .NumPy()
                .copy()
            )
        energies = np.array(energies)
        works = energies @ scale
        if not np.allclose(works, external, rtol=1e-6, atol=1e-10) or np.any(
            works <= 0
        ):
            raise ValueError("Density and external work do not balance")
        if step == 0:
            baseline = works
        ratio = works / baseline
        trace.append(
            {
                "step": step,
                "power": power,
                "retained": float(x @ cost / cost.sum()),
                "worst": float(ratio.max()),
            }
        )
        if step == steps:
            break
        gradient = (ratio**3 / baseline) @ energies[:, mask]
        benefit = kernel.T @ (gradient * 0.999 * power * rho ** (power - 1))
        # Optimality criteria with a move limit and a bisection multiplier.
        trial = x * np.sqrt(np.maximum(benefit / cost, 0))
        lo, hi = 0.0, trial.max() * 100
        target = max(fraction, 1 - 0.09 * (step + 1)) * cost.sum()
        for _ in range(45):
            mid = (lo + hi) / 2
            updated = np.clip(
                trial / mid, np.maximum(0.01, x - 0.15), np.minimum(1, x + 0.15)
            )
            if updated @ cost > target:
                lo = mid
            else:
                hi = mid
        x = updated
    return pts, vol, x, trace

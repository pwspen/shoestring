"""Small-strain quadratic tetrahedra. N, mm, MPa. One factorization per fixture."""

from dataclasses import dataclass

import ngsolve as ng
import numpy as np


@dataclass
class Field:
    points: np.ndarray
    triangles: np.ndarray
    displacement: np.ndarray
    stress: np.ndarray
    mass_g: float


def vertices(field):
    return np.column_stack(
        [v.vec.FV().NumPy()[: field.space.mesh.nv] for v in field.components]
    )


class Elastic:
    def __init__(self, mesh, young_mpa, poisson, fixed):
        self.mesh = mesh
        self.space = ng.VectorH1(mesh, order=2, dirichlet=fixed)
        self.u = ng.GridFunction(self.space)
        u, self.v = self.space.TnT()
        self.mu = young_mpa / (2 * (1 + poisson))
        self.lam = 2 * self.mu * poisson / (1 - 2 * poisson)
        a = ng.BilinearForm(self.space, symmetric=True)
        a += (
            2 * self.mu * ng.InnerProduct(ng.Sym(ng.Grad(u)), ng.Sym(ng.Grad(self.v)))
            + self.lam * ng.div(u) * ng.div(self.v)
        ) * ng.dx
        a.Assemble()
        self.a = a
        self.inverse = a.mat.Inverse(self.space.FreeDofs(), inverse="sparsecholesky")
        self.xyz = mesh.ngmesh.Coordinates().copy()
        self.cells = mesh.ngmesh.Elements3D().NumPy()["nodes"] - 1
        self.faces = mesh.ngmesh.Elements2D().NumPy()["nodes"] - 1
        nodes = self.xyz[self.cells]
        self.volume = np.abs(np.linalg.det(nodes[:, 1:] - nodes[:, :1])) / 6
        self.samples = mesh.MapToAllElements(ng.IntegrationRule(ng.TET, 2), ng.VOL)

    def load(self):
        return ng.LinearForm(self.space)

    def solve(self, load):
        load.Assemble()
        self.u.vec.data = self.inverse * load.vec
        # Vertex basis functions span all rigid motions in hierarchical H1.
        # The higher modes have zero coefficients for any rigid virtual work.
        residual = ng.GridFunction(self.space)
        residual.vec.data = self.a.mat * self.u.vec - load.vec
        nodal = ng.GridFunction(self.space)
        nodal.vec.data = load.vec
        forces = vertices(nodal)
        free = self.space.FreeDofs()
        projected = residual.vec.CreateVector()
        projected.data = ng.Projector(free, True) * residual.vec
        error = ng.Norm(projected) / max(ng.Norm(load.vec), 1e-12)
        if not np.isfinite(error) or error > 1e-6:
            raise ValueError(f"unbalanced free degrees of freedom: {error}")
        residual.vec.data -= projected
        reactions = vertices(residual)
        imbalance = forces + reactions
        if (
            np.linalg.norm(imbalance.sum(axis=0)) > 1e-5
            or np.linalg.norm(np.cross(self.xyz, imbalance).sum(axis=0)) > 1e-3
        ):
            raise ValueError(
                "support forces or moments do not balance the applied load"
            )
        disp = vertices(self.u)
        metrics = {
            "work_Nmm": float(ng.InnerProduct(load.vec, self.u.vec)),
            "max_vertex_mm": float(np.linalg.norm(disp, axis=1).max()),
            "free_residual": float(error),
            "load_N": forces.sum(axis=0).tolist(),
            "reaction_N": reactions.sum(axis=0).tolist(),
            "moment_Nmm": np.cross(self.xyz, forces).sum(axis=0).tolist(),
            "reaction_moment_Nmm": np.cross(self.xyz, reactions).sum(axis=0).tolist(),
        }
        return metrics, disp

    def stress(self):
        # Deviatoric part of 2 mu * strain. Hydrostatic term cancels.
        grad = ng.Grad(self.u)(self.samples).reshape(-1, 3, 3)
        dev = self.mu * (grad + grad.transpose(0, 2, 1))
        dev -= np.trace(dev, axis1=1, axis2=2)[:, None, None] * np.eye(3) / 3
        vm = np.sqrt(1.5 * (dev**2).sum(axis=(1, 2))).reshape(len(self.cells), -1)
        # Four equal-weight Gauss points per tetrahedron.
        p95 = np.quantile(
            vm.ravel(),
            0.95,
            weights=np.repeat(self.volume, vm.shape[1]),
            method="inverted_cdf",
        )
        return {"vm_p95_MPa": float(p95), "vm_peak_MPa": float(vm.max())}, vm.mean(
            axis=1
        )

    def field(self, disp, vm, mass_g):
        def accumulate(values):
            return np.bincount(self.cells.ravel(), weights=np.repeat(values, 4))

        stress = accumulate(vm * self.volume) / accumulate(self.volume)
        return Field(self.xyz, self.faces, disp, stress, mass_g)


class Port:
    """Distributed work-equivalent load and best-fit motion of a bore wall."""

    def __init__(self, mesh, index, hole, t):
        self.wall = mesh.Boundaries(f"bore{index}")
        x, y = hole.at
        a, b, c = ng.x - 1000 * x, ng.y - 1000 * y, ng.z - 500 * t
        # Rows of [I | -skew(r)] map translations and rotations to wall motion.
        self.r = ng.CF(
            (1, 0, 0, 0, c, -b, 0, 1, 0, -c, 0, a, 0, 0, 1, b, -a, 0), dims=(3, 6)
        )
        gram = ng.Integrate(self.r.trans * self.r, mesh, definedon=self.wall, order=4)
        self.inverse = np.linalg.inv(np.asarray(gram).reshape(6, 6))

    def apply(self, solver, load, wrench):
        coeff = ng.CF(tuple(self.inverse @ wrench))
        load += ng.InnerProduct(self.r * coeff, solver.v) * ng.ds(definedon=self.wall)

    def motion(self, solver):
        rhs = ng.Integrate(
            self.r.trans * solver.u, solver.mesh, definedon=self.wall, order=4
        )
        return (self.inverse @ np.asarray(rhs)).tolist()

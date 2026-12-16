"""Reference problem from hardware/shoulder.md, separate from the fork material."""

import ngsolve as ng
import numpy as np
from netgen.occ import Box, Pnt, X

from robot.arm.fea import geometry
from robot.arm.fea.elastic import Elastic


def cantilever(sizes=(9.0, 5.0, 3.0)):
    length, width, t = 73.74, 76.0, 4.763
    young, force = 70000.0, 50.0
    beam = Box(Pnt(0, 0, 0), Pnt(length, width, t))
    beam.faces.Min(X).name = "root"
    beam.faces.Max(X).name = "end"
    theory = force * length**3 / (3 * young * width * t**3 / 12)
    rows = []
    for h in sizes:
        solver = Elastic(geometry.mesh(beam, h), young, 0.33, "root")
        load = solver.load()
        load += force / (width * t) * solver.v[2] * ng.ds("end")
        metrics, _ = solver.solve(load)
        mean = metrics["work_Nmm"] / force
        rows.append(
            dict(metrics, mesh_mm=h, mean_tip_mm=mean, relative_error=mean / theory - 1)
        )
        if not (
            np.allclose(metrics["reaction_N"], [0, 0, -force], atol=1e-6)
            and np.allclose(
                metrics["reaction_moment_Nmm"],
                [-force * width / 2, force * length, 0],
                atol=1e-5,
            )
        ):
            raise ValueError("shoulder strip reaction mismatch")
    change = abs(rows[-2]["mean_tip_mm"] / mean - 1)
    if change > 0.02 or abs(mean / theory - 1) > 0.10:
        raise ValueError("shoulder strip outside convergence or beam tolerance")
    return {
        "beam_mm": theory,
        "root_MPa": 6 * force * length / (width * t**2),
        "last_change": change,
        "meshes": rows,
    }

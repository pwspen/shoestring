"""Independent ear fixtures. Coordinates along forearm, up, out of each plate."""

import math
from dataclasses import dataclass, replace
from functools import partial

import ngsolve as ng
import numpy as np

from robot.arm import catalog, hubs, parts
from robot.arm.fea import geometry
from robot.arm.fea.elastic import Elastic
from robot.arm.sheet import Sheet
from robot.arm.spec import Arm

CORE = "bore3|bore4|bore5|bore6"
FIXTURES = {"bolts": CORE, "bolts_tabs": CORE + "|tab"}


@dataclass(frozen=True)
class Case:
    name: str
    fold_deg: float | None
    torque_Nm: float
    loads: tuple[
        tuple[float, ...], ...
    ]  # axle, A and B. Forces in N and moments in N mm


def cases(arm: Arm, thickness: float):
    """Full-pair loads before the left/right split. Superposition is linear."""
    d = arm.drive
    layout = hubs.layout(arm)
    joint = arm.joints[arm.index["elbow_flex"]]
    rated, peak = parts.torque_limits(arm, joint)
    lo, hi = joint.range
    for angle, torque, label in [
        (lo, peak, "open"),
        ((lo + hi) / 2, peak, "mid"),
        (hi, peak, "folded"),
        ((lo + hi) / 2, rated, "rated"),
    ]:
        fold = math.radians(angle)
        arms = d.arms(fold)[::2]
        norm = sum(r * r for r in arms)
        rods = []
        for lever, plane in zip(arms, layout.fork_planes, strict=True):
            tension = torque * lever / norm
            u, v = -tension * math.cos(fold), -tension * math.sin(fold)
            # Keep ball planes aligned with the crank when testing thinner ears.
            offset = (plane - layout.fork_inner - thickness / 2) * 1000
            rods.append((u, v, 0.0, -offset * v, offset * u, 0.0))
        axle = (-sum(r[0] for r in rods), -sum(r[1] for r in rods), 0.0, 0.0, 0.0, 0.0)
        yield Case(label, angle, torque, (axle, *rods))
    zero = (0.0,) * 6
    yield Case(
        "side",
        None,
        0.0,
        ((0.0, 0.0, arm.fork_study.side_force, 0.0, 0.0, 0.0), zero, zero),
    )


def ears(arm: Arm, stock: str, cuts=()):
    """Finish axle seats to size for analysis. DXFs retain their ream allowance."""
    layout = hubs.layout(arm)
    c = catalog.load()
    for tapped in (False, True):
        ear = hubs.fork_sheet(arm, layout, tapped=tapped)
        if len(ear.holes) != 7:
            raise ValueError(
                "study requires the two-pin, four-core-bolt fork without stop holes"
            )
        yield replace(
            ear,
            stock=stock,
            thickness=c.sheets[stock].thickness,
            holes=(
                replace(ear.holes[0], diameter=c.bearings["688"].outer),
                *ear.holes[1:],
                *cuts,
            ),
        )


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


def analyze(arm: Arm, ear: Sheet, h: float, fixtures=FIXTURES, record=None):
    cfg = arm.fork_study
    mesh = geometry.mesh(geometry.solid(ear), h)
    ports = [Port(mesh, i, hole, ear.thickness) for i, hole in enumerate(ear.holes[:3])]
    results = {}
    for fixture in fixtures:
        solver = Elastic(mesh, cfg.young / 1e6, cfg.poisson, FIXTURES[fixture])
        readings = {}
        for case in cases(arm, ear.thickness):
            load = solver.load()
            for port, wrench in zip(ports, case.loads, strict=True):
                port.apply(solver, load, wrench)
            metrics, disp = solver.solve(load)
            stress, vm = solver.stress()
            metrics.update(stress, axle_motion=ports[0].motion(solver))
            readings[case.name] = metrics
            if record:
                record(fixture, case.name, solver.field(disp, vm, ear.mass * 1000))
        results[fixture] = readings
    return {
        "name": ear.name,
        "mass_g": ear.mass * 1000,
        "tets": mesh.ne,
        "volume_error": abs(
            float(solver.volume.sum()) / (ear.area * ear.thickness * 1e9) - 1
        ),
        "fixtures": results,
    }


def alignment(first, second, share, span, side=False):
    """Fit a common shaft through displaced bore centres, then compare normals."""
    a = np.array(first) * share
    b = np.array(second) * (1 - share) * (-1 if side else 1)
    gap = a[:2] - b[:2]
    slope = gap / span
    # Rotation cross unit normal, flipping the second ear's outward axis.
    skew = max(
        math.hypot(a[4] - slope[0], -a[3] - slope[1]),
        math.hypot(-b[4] - slope[0], b[3] - slope[1]),
    )
    return {
        "share": share,
        "offset_mm": math.hypot(*gap),
        "span_change_mm": float(a[2] + b[2]),
        "skew_mrad": 1000 * skew,
    }


def evaluate(arm: Arm, stock: str, cuts, h: float, fixtures=FIXTURES, record=None):
    plates = tuple(ears(arm, stock, cuts))
    results = []
    for plate in plates:
        callback = None
        if record:
            callback = partial(record, plate.name)
        results.append(analyze(arm, plate, h, fixtures, callback))
    span = 1000 * (arm.arm.core_sleeve + plates[0].thickness)
    heavy = arm.fork_study.heavy_share
    if not 0.5 <= heavy <= 1:
        raise ValueError("expected 50–100% heavy ear share")
    pairs = {}
    for fixture in fixtures:
        for case in cases(arm, plates[0].thickness):
            a, b = [r["fixtures"][fixture][case.name] for r in results]
            splits = []
            for share in (0.5, heavy, 1 - heavy):
                row = alignment(
                    a["axle_motion"], b["axle_motion"], share, span, case.name == "side"
                )
                for key in ("max_vertex_mm", "vm_peak_MPa", "vm_p95_MPa"):
                    row[key] = max(share * a[key], (1 - share) * b[key])
                row["work_Nmm"] = (
                    share**2 * a["work_Nmm"] + (1 - share) ** 2 * b["work_Nmm"]
                )
                splits.append(row)
            pairs[f"{fixture}/{case.name}"] = splits
    return {
        "stock": stock,
        "thickness_mm": 1000 * plates[0].thickness,
        "mass_g": sum(r["mass_g"] for r in results),
        "mesh_mm": h,
        "unit_share": results,
        "pairs": pairs,
    }

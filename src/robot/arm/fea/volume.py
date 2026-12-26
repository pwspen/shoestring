"""Part-independent 3D topology study on two CAD regions and interface loads."""

import json
from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict, dataclass, replace
from pathlib import Path

import numpy as np
from manifold3d import Manifold
from scipy import ndimage

from .brick import Grid, sample
from .density import weights
from .members import Reconstruction
from .printing import Layers, Print


def project(y, beta):
    """Smooth Heaviside projection and its chain-rule derivative."""
    if not beta:
        return y, np.ones_like(y)
    t = np.tanh(beta * (y - 0.5))
    norm = 2 * np.tanh(0.5 * beta)
    return 0.5 + t / norm, beta * (1 - t * t) / norm


@dataclass
class Study:
    required: Manifold
    allowed: Manifold
    boundary: Callable[[Grid], tuple[np.ndarray, dict[str, np.ndarray]]]
    young: float
    poisson: float
    targets: tuple[float, ...]
    pitch: float = 4.2
    radius: float = 8.5
    steps: int = 12
    priorities: tuple[tuple[str, float], ...] = ()
    prune_cells: int = 0
    member_radius: float = 0
    mirror_z: bool = False
    blend: Callable | None = None
    refine_surface: bool = False
    design_void: Manifold | None = None
    design_boundary: Callable | None = None
    fit_interfaces: Callable | None = None
    reversals: tuple[tuple[str, str], ...] = ()
    score: Callable | None = None
    restore: Manifold | None = None
    seed: Manifold | None = None
    connect: Callable | None = None

    material: Print | None = None
    design_material: Print | None = None
    fit_print: Callable | None = None
    sharpening: tuple[float, ...] = ()
    trials: tuple[tuple[int, float], ...] = ()

    def mesh(self, solid, h):
        grid = Grid(solid, h, self.young, self.poisson, self.material)
        grid.setup(*self.boundary(grid))
        return grid

    def optimize(self, folder: Path):
        if self.member_radius and (self.member_radius < 0 or not self.sharpening):
            raise ValueError(
                "Member feedback requires a positive radius and sharpening schedule"
            )
        folder.mkdir(parents=True, exist_ok=True)
        material = self.design_material or self.material
        design_study = (
            replace(self, boundary=self.design_boundary)
            if self.design_boundary
            else self
        )
        stock = self.allowed
        if self.design_void is not None:
            # Exclude design cells only. Never punch this shape through the result.
            stock = stock - self.design_void
        g = design_study.mesh(self.required + stock, self.pitch)
        fixed = set(map(tuple, sample(self.required, self.pitch)))
        mask = np.array([tuple(c) not in fixed for c in g.cells])
        if self.mirror_z:
            # Pair only mutually editable cells. Unpaired contact features stay solid.
            design = set(map(tuple, g.cells[mask]))
            mask &= np.array([(x, y, -z) in design for x, y, z in g.cells])
            index = {tuple(c): i for i, c in enumerate(g.cells[mask])}
            partner = np.array([index[x, y, -z] for x, y, z in g.cells[mask]])
        pts = g.points[mask]
        kernel = weights(pts, pts, np.ones(len(pts)), self.radius)

        feedback = (
            Reconstruction(self, g.cells, ~mask, self.pitch)
            if self.member_radius
            else None
        )
        x = np.ones(len(pts))
        if self.seed is not None:
            # Warm start without fixing the old outline or excluding new branches.
            initial = set(map(tuple, sample(self.seed, self.pitch)))
            x = np.array([0.8 if tuple(c) in initial else 0.15 for c in g.cells[mask]])
        trace = []
        priority = np.array(
            [dict(self.priorities).get(name.split()[0], 1.0) for name in g.names]
        )
        for stage, target in enumerate(self.targets):
            # Branch each projection run from the relaxed solution. Saturated
            # cells would otherwise lock the topology for lighter targets.
            schedule = (0.0,) * self.steps + self.sharpening
            for step, beta in enumerate((*schedule, schedule[-1])):
                if step == self.steps:
                    relaxed = x.copy()
                power = min(3, 1 + len(trace) / 4)
                rho, slope = project(kernel @ x, beta)
                physical = rho
                metrics = {}
                mix = 0
                if feedback and beta:
                    design = np.ones(len(mask))
                    design[mask] = rho
                    built, severed = feedback.occupancy(design)
                    mix = min(1.0, beta / 8)
                    physical = (1 - mix) * rho + mix * built[mask]
                    metrics = {
                        "severed": severed,
                        "built": float(built[mask].mean()),
                        "feedback": mix,
                    }
                scale = np.ones(len(mask))
                scale[mask] = 0.001 + 0.999 * physical**power
                mass = stiff = np.ones(len(mask))
                if material:
                    occupied = np.ones(len(mask))
                    occupied[mask] = physical
                    core = material.design_core(g.cells, occupied, self.pitch)
                    mass, stiff = material.fractions(core)
                    scale *= stiff
                work, energy, _ = g.solve(scale)
                if not trace:
                    reference = work
                ratio = work / reference
                trace.append(
                    {
                        **metrics,
                        "target": target,
                        "step": step,
                        "retained": float(rho.mean()),
                        "power": power,
                        "beta": beta,
                        "gray": float(np.mean((rho > 0.1) & (rho < 0.9))),
                        "worst": float(ratio.max()),
                    }
                )
                if step == len(schedule):
                    break
                cost = kernel.T @ (mass[mask] * slope)
                gradient = (
                    (energy[mask] @ (priority * ratio**3 / reference))
                    * stiff[mask]
                    * 0.999
                    * power
                    * physical ** (power - 1)
                )
                if mix:
                    all_gradient = np.zeros(len(mask))
                    all_gradient[mask] = gradient
                    gradient = (1 - mix) * gradient + mix * feedback.sensitivity(
                        all_gradient
                    )[mask]
                benefit = kernel.T @ (gradient * slope)
                if self.mirror_z:
                    # Shared variable, so add the two chain-rule contributions.
                    benefit = (benefit + benefit[partner]) / 2
                    cost = (cost + cost[partner]) / 2
                trial = x * np.sqrt(
                    np.maximum(benefit / np.maximum(cost, 1e-14), 1e-16)
                )
                lo, hi = 0.0, trial.max() * 100
                goal = max(target, rho.mean() - 0.1) * len(x)
                move = 0.18 if not beta else 0.085
                next_beta = schedule[min(step + 1, len(schedule) - 1)]
                for _ in range(48):
                    mid = (lo + hi) / 2
                    new = np.clip(
                        trial / mid, np.maximum(0.01, x - move), np.minimum(1, x + move)
                    )
                    if project(kernel @ new, next_beta)[0].sum() > goal:
                        lo = mid
                    else:
                        hi = mid
                x = new
            if abs(rho.mean() - target) > 1e-4:
                raise ValueError("Unreachable volume target")
            x = relaxed
            values = np.ones(len(mask))
            values[mask] = rho
            np.savez_compressed(
                folder / f"stage-{stage}.npz",
                cells=g.cells,
                values=values,
                editable=mask,
                pitch=self.pitch,
            )
            (folder / "iterations.json").write_text(json.dumps(trace, indent=2))
            print("3D density", trace[-1], flush=True)

    def reconstruct(self, folder, stage, row=None):
        """Extract a smooth level set and reapply the exact CAD masks."""
        with np.load(folder / f"stage-{stage}.npz") as data:
            cells, values = data["cells"], data["values"]
            pitch = float(data["pitch"])
            fixed = ~data["editable"]
        if self.connect:
            values = self.connect(cells, values, pitch)
        reconstruction = Reconstruction(self, cells, fixed, pitch)
        low = reconstruction.low
        field, _ = reconstruction.surface(values)
        if self.refine_surface:
            # The mesher searches off-grid for each zero crossing. Rounding
            # those samples produces a repeating ridge even on flat faces.
            field = np.pad(field, ((0, 1),) * 3, constant_values=-1)
        extent = (np.array(field.shape) - 1) // 2

        def sdf(x, y, z):
            if (
                x < 0
                or y < 0
                or z < 0
                or x > extent[0]
                or y > extent[1]
                or z > extent[2]
            ):
                return -1.0
            if self.refine_surface:
                x, y, z = 2 * x, 2 * y, 2 * z
                i, j, k = int(x), int(y), int(z)
                u, v, w = x - i, y - j, z - k

                def plane(a):
                    return (1 - v) * (
                        (1 - w) * field[a, j, k] + w * field[a, j, k + 1]
                    ) + v * ((1 - w) * field[a, j + 1, k] + w * field[a, j + 1, k + 1])

                return float((1 - u) * plane(i) + u * plane(i + 1))
            return float(field[round(x * 2), round(y * 2), round(z * 2)])

        body = (
            Manifold.level_set(
                sdf,
                (0.0, 0.0, 0.0, *extent),
                1.0,
                tolerance=0.005 if self.refine_surface else -1,
            )
            .scale(pitch / 3)
            .translate(low * pitch)
        )
        body = body.simplify(0.055)
        if self.mirror_z:
            half = body.trim_by_plane((0, 0, 1), 0)
            body = half + half.mirror((0, 0, 1))
        # Required regions may be coverage constraints only. Do not
        # union their shapes onto a surface that must grow around them.
        exact = self.required if self.restore is None else self.restore
        final = (body ^ self.allowed) + exact
        pieces = final.decompose()
        main = max(pieces, key=lambda p: p.volume())
        if (self.required - main).volume() > 0.001:
            raise ValueError("Required material missing or disconnected")
        if self.fit_interfaces:
            return self.fit_interfaces(main, {} if row is None else row)
        return main

    def compare(self, folder, reference, pitches, validate):
        """Evaluate the manufactured solid, never the penalized density mesh."""
        records = []
        best = None
        winner = None
        for stage, target in enumerate((None, *self.targets), -1):
            row = {"target": target}
            records.append(row)
            try:
                part = reference if stage < 0 else self.reconstruct(folder, stage, row)
                row["volume"] = part.volume()
                layers = None
                if self.material:
                    layers = Layers(part, self.material)
                    row.update(layers.estimate(self.material))
                row["meshes"] = {}
                if stage >= 0:
                    row["print"] = print_screen(part)
                if stage >= 0 and self.fit_print:
                    self.fit_print(self, part, row, layers, pitches, records[0])
                else:
                    for h in sorted(pitches, reverse=True):
                        grid = self.mesh(part, h)
                        scale = (
                            layers.stiffness(grid, self.material) if layers else None
                        )
                        row["meshes"][str(h)] = grid.assess(self.reversals, scale)
                if stage >= 0:
                    row["reject"] = validate(part, row, records[0])
                    row["score"] = (
                        self.score(row, records[0]) if self.score else row["volume"]
                    )
                    if (
                        not row["reject"]
                        and self.trials
                        and self.material
                        and not self.fit_print
                    ):
                        row["trials"] = self.assess_prints(
                            grid, layers, row["meshes"][str(grid.pitch)]
                        )
                    if not row["reject"] and (
                        best is None or row["score"] < records[best]["score"]
                    ):
                        best = stage + 1
                        winner = part
            except ValueError as error:
                if stage < 0:
                    raise
                row["reject"] = str(error)
            print(target, row.get("volume"), row.get("reject"), flush=True)
            (folder / "comparison.json").write_text(json.dumps(records, indent=2))
        if best is None:
            raise ValueError("No passing topology. See comparison.json")
        return winner, {
            "profile": records[best].get(
                "profile", asdict(self.material) if self.material else None
            ),
            "trials": records[best].pop("trials", []),
            "selected": best,
            "records": records,
            "iterations": json.loads((folder / "iterations.json").read_text()),
        }

    def assess_prints(self, grid, layers, baseline):
        """Evaluate wall and infill variants against one fixed geometry."""

        def assess_print(setting):
            walls, infill = setting
            profile = replace(self.material, walls=walls, infill=infill)
            if profile == self.material:
                cases = baseline
            else:
                cases = grid.assess(self.reversals, layers.stiffness(grid, profile))
            row = dict(
                walls=walls,
                infill=infill,
                pitch=grid.pitch,
                cases=cases,
                **layers.estimate(profile),
            )
            print("Print trial", walls, infill, row["grams"], flush=True)
            return row

        # All profiles share read-only slices, loads and connectivity.
        # Bound concurrent sparse factorizations to limit peak memory.
        with ThreadPoolExecutor(max_workers=2) as pool:
            return list(pool.map(assess_print, self.trials))


def print_screen(part, pitch=0.7, radius=1.4):
    """Connectivity of thick load paths and tool access at a finite resolution."""
    cells = sample(part, pitch)
    cells = cells - cells.min(axis=0) + 5
    body = np.zeros(cells.max(axis=0) + 6, bool)
    body[tuple(cells.T)] = True

    def components(region):
        labels, _ = ndimage.label(region)
        volumes = np.bincount(labels.ravel())[1:]
        return float((volumes.sum() - volumes.max(initial=0)) * pitch**3)

    inside = ndimage.distance_transform_edt(body) * pitch
    air = ndimage.distance_transform_edt(~body) * pitch
    return {
        "pitch": pitch,
        "radius": radius,
        "isolated_core": components(inside > radius),
        "trapped": components(~body),
        "inaccessible": components(air > radius),
    }


def main():
    """A recipe supplies geometry, loads, acceptance tests and assembly export."""
    import argparse
    import importlib

    parser = argparse.ArgumentParser()
    parser.add_argument("recipe", nargs="?", default="trio.rotor")
    args = parser.parse_args()
    module = importlib.import_module("robot.arm." + args.recipe)
    folder = Path("build") / args.recipe
    study, reference, pitches, validate, export = module.recipe()
    study.optimize(folder)
    winner, analysis = study.compare(folder, reference, pitches, validate)
    (folder / "result.json").write_text(json.dumps(analysis, indent=2))
    export(winner, analysis)


if __name__ == "__main__":
    main()

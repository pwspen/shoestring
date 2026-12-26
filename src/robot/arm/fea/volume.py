"""Part-independent 3D topology study on two CAD regions and interface loads."""

import json
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from manifold3d import Manifold
from scipy import ndimage

from .brick import Grid, sample
from .density import weights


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
    mirror_z: bool = False
    blend: Callable | None = None
    reversals: tuple[tuple[str, str], ...] = ()
    score: Callable | None = None
    restore: Manifold | None = None

    def mesh(self, solid, h):
        grid = Grid(solid, h, self.young, self.poisson)
        grid.setup(*self.boundary(grid))
        return grid

    def optimize(self, folder: Path):
        folder.mkdir(parents=True, exist_ok=True)
        g = self.mesh(self.required + self.allowed, self.pitch)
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
        cost = np.asarray(kernel.sum(axis=0)).ravel()
        x = np.ones(len(pts))
        trace = []
        priority = np.array(
            [dict(self.priorities).get(name.split()[0], 1.0) for name in g.names]
        )
        for stage, target in enumerate(self.targets):
            for step in range(self.steps + 1):
                power = min(3, 1 + len(trace) / 4)
                rho = kernel @ x
                scale = np.ones(len(mask))
                scale[mask] = 0.001 + 0.999 * rho**power
                work, energy, _ = g.solve(scale)
                if not trace:
                    reference = work
                ratio = work / reference
                trace.append(
                    {
                        "target": target,
                        "step": step,
                        "retained": float(rho.mean()),
                        "power": power,
                        "worst": float(ratio.max()),
                    }
                )
                if step == self.steps:
                    break
                benefit = kernel.T @ (
                    (energy[mask] @ (priority * ratio**3 / reference))
                    * 0.999
                    * power
                    * rho ** (power - 1)
                )
                if self.mirror_z:
                    # Shared variable, so add the two chain-rule contributions.
                    benefit = (benefit + benefit[partner]) / 2
                trial = x * np.sqrt(np.maximum(benefit / cost, 0))
                lo, hi = 0.0, trial.max() * 100
                goal = max(target, rho.mean() - 0.1) * len(x)
                for _ in range(40):
                    mid = (lo + hi) / 2
                    new = np.clip(
                        trial / mid, np.maximum(0.01, x - 0.18), np.minimum(1, x + 0.18)
                    )
                    if new @ cost > goal:
                        lo = mid
                    else:
                        hi = mid
                x = new
            if abs(rho.mean() - target) > 1e-4:
                raise ValueError("Unreachable volume target")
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

    def reconstruct(self, folder, stage):
        """Extract a smooth level set and reapply the exact CAD masks."""
        with np.load(folder / f"stage-{stage}.npz") as data:
            cells, values = data["cells"], data["values"]
            pitch = float(data["pitch"])
            fixed = ~data["editable"]
        low = cells.min(axis=0) - 3
        ids = cells - low
        rho = np.zeros(ids.max(axis=0) + 4)
        rho[tuple(ids.T)] = values
        if self.mirror_z:
            if low[2] * 2 + rho.shape[2] - 1 != 0:
                raise ValueError("Mirror plane must bisect the design grid")
            rho = np.maximum(rho, rho[:, :, ::-1])
        # Cubic interpolation followed by a small 3D length filter.
        field = ndimage.gaussian_filter(rho, 0.52)
        sub = 6
        field = ndimage.zoom(
            field, ((np.array(field.shape) - 1) * sub + 1) / field.shape, order=3
        )
        # Preserve volume through thresholding, including non-design material.
        level = np.partition(field.ravel(), -round(values.sum() * sub**3))[
            -round(values.sum() * sub**3)
        ]
        # Remove sub-resolution ligaments and enclosed voids before surface extraction.
        solid = ndimage.binary_opening(field > level, iterations=3)
        solid = ndimage.binary_fill_holes(ndimage.binary_closing(solid, iterations=3))
        if self.prune_cells:
            # Trim short free ends attached only to a mandatory surface.
            # Leave long members and all protected contact geometry intact.
            keep = np.zeros_like(rho)
            keep[tuple(ids[fixed].T)] = 1
            keep = (
                ndimage.zoom(keep, field.shape / np.array(keep.shape), order=1) > 0.25
            )
            if self.mirror_z:
                keep |= keep[:, :, ::-1]
            labels, _ = ndimage.label(solid & ~keep)
            counts = np.bincount(labels.ravel())
            for i, bounds in enumerate(ndimage.find_objects(labels), 1):
                span = max(s.stop - s.start for s in bounds)
                if counts[i] < self.prune_cells * sub**3 and span < 7 * sub:
                    solid[bounds][labels[bounds] == i] = False
        field = ndimage.gaussian_filter(solid.astype(float), 2.3)
        level = 0.43
        if self.blend:
            # Convert the smoothed occupancy to a local distance in mm
            # before blending into fixed interface geometry.
            field = self.blend(
                (field - level) * np.sqrt(2 * np.pi) * 2.3 * pitch / sub,
                low * pitch,
                pitch / sub,
            )
            level = 0.0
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
            return float(field[round(x * 2), round(y * 2), round(z * 2)] - level)

        body = (
            Manifold.level_set(sdf, (0.0, 0.0, 0.0, *extent), 1.0)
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
                part = reference if stage < 0 else self.reconstruct(folder, stage)
                row["volume"] = part.volume()
                row["meshes"] = {
                    str(h): self.mesh(part, h).assess(self.reversals) for h in pitches
                }
                if stage >= 0:
                    row["print"] = print_screen(part)
                    row["reject"] = validate(part, row, records[0])
                    row["score"] = (
                        self.score(row, records[0]) if self.score else row["volume"]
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
            "selected": best,
            "records": records,
            "iterations": json.loads((folder / "iterations.json").read_text()),
        }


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

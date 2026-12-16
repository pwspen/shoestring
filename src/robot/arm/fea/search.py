"""Generate round, through-cut alternatives and screen them against both fixtures."""

import math

import numpy as np
from scipy.optimize import minimize
from scipy.spatial import ConvexHull
from scipy.spatial.distance import pdist
from scipy.stats import qmc

from robot.arm.fea.fork import ears
from robot.arm.mesh import contours
from robot.arm.sheet import Hole


class Domain:
    """The standard ear is convex with small rounded corners and rectangular slots."""

    def __init__(self, arm):
        p, other = ears(arm, arm.arm.sheet)
        self.web = 1000 * arm.fork_study.web
        self.minimum = 1000 * arm.fork_study.min_radius
        if self.web <= 0 or self.minimum <= 0:
            raise ValueError("web and radius must be positive")
        # Chords of a convex profile conservatively bound its fillets.
        outline = contours(p)[0]
        hull = ConvexHull(np.asarray(outline) * 1000)
        if (
            len(hull.vertices) != len(outline)
            or p.outline != other.outline
            or p.corners != other.corners
            or p.windows != other.windows
            or any(h.at != k.at for h, k in zip(p.holes, other.holes, strict=True))
        ):
            raise ValueError("search requires matching convex fork profiles")
        self.edges = hull.equations
        self.centres = np.array([h.at for h in p.holes]) * 1000
        self.radii = np.array(
            [
                max(h.diameter, k.diameter) * 500
                for h, k in zip(p.holes, other.holes, strict=True)
            ]
        )
        self.slots = np.array([w.bounds for w in p.windows]) * 1000
        self.bounds = np.array(p.bounds) * 1000

    def room(self, xy):
        """Maximum radius at each centre, before checking neighbouring cuts."""
        edge = -(xy @ self.edges[:, :2].T + self.edges[:, 2]).max(axis=1)
        holes = (np.linalg.norm(xy[:, None] - self.centres, axis=2) - self.radii).min(
            axis=1
        )
        closest = np.clip(xy[:, None], self.slots[:, 0], self.slots[:, 1])
        tabs = np.linalg.norm(xy[:, None] - closest, axis=2).min(axis=1)
        return np.minimum.reduce([edge, holes, tabs]) - self.web

    def margins(self, flat):
        xy = flat.reshape(-1, 3)[:, :2]
        r = flat[2::3]
        i, j = np.triu_indices(len(r), 1)
        return np.r_[self.room(xy) - r, pdist(xy) - r[i] - r[j] - self.web]

    def candidates(self, count):
        """Deterministic multi-start packing with different window counts and sizes.

        SLSQP finds locally large holes near dispersed seeds. Keep smaller
        variants so the FE comparison can trade mass for lower compliance.
        """
        rng = np.random.default_rng(24)
        seeds = qmc.Sobol(2, seed=12).random_base2(11)
        seeds = qmc.scale(seeds, *self.bounds)
        seeds = seeds[self.room(seeds) > self.minimum + 0.1]
        if not len(seeds):
            raise ValueError("no free area for trial windows")
        found = {}
        for step in range(10 * count):
            n = 1 + step % 3
            choices = seeds
            start = []
            for _ in range(n):
                if not len(choices):
                    break
                p = choices[rng.integers(len(choices))]
                start.extend([*p, self.minimum])
                choices = choices[
                    np.linalg.norm(choices - p, axis=1) > 2 * self.minimum + self.web
                ]
            result = minimize(
                lambda v: -sum(v[2::3]),
                start,
                bounds=[
                    (*self.bounds[:, 0],),
                    (*self.bounds[:, 1],),
                    (self.minimum, None),
                ]
                * (len(start) // 3),
                constraints={"type": "ineq", "fun": self.margins},
                method="SLSQP",
            )
            if not result.success:
                continue
            vals = result.x.reshape(-1, 3)
            vals[:, 2] = np.maximum(
                self.minimum, vals[:, 2] * (1 - 0.15 * ((step // 3) % 5)) - 0.1
            )
            vals = np.round(vals, 2)
            if min(self.margins(vals.ravel())) < 0:
                continue
            key = tuple(sorted(map(tuple, vals.tolist())))
            found[key] = tuple(
                Hole((x / 1000, y / 1000), r / 500, "plain", "trial window")
                for x, y, r in key
            )
            if len(found) == count:
                break
        if not found:
            raise ValueError("no feasible cuts found")
        return list(found.values())

    def resize(self, screen, layouts, limits, count):
        """Resize near misses assuming the response penalty scales with area.

        Solve this estimate again before considering a design for refinement.
        Shrinking preserves the webs, including between adjacent windows.
        """
        options = []
        for result, cuts in zip(screen, layouts, strict=True):
            penalty = max(
                (result["ratios"][k] - 1) / (limit - 1) for k, limit in limits.items()
            )
            if penalty <= 1:
                continue
            factor = math.sqrt(0.93 / penalty)
            smaller = tuple(
                Hole(
                    h.at,
                    max(self.minimum, round(500 * h.diameter * factor, 2)) / 500,
                    h.kind,
                    h.note,
                )
                for h in cuts
            )
            options.append((penalty, smaller))
        return [
            cuts
            for _, cuts in sorted(options, key=lambda o: o[0])
            if cuts not in layouts
        ][:count]


def length_mm(p):
    length = math.pi * sum(h.diameter for h in p.holes)
    for section in (p, *p.windows):
        for s in section.segments():
            if s[0] == "line":
                length += math.dist(s[1], s[2])
            elif s[0] == "arc":
                length += s[2] * ((s[4] - s[3]) % math.tau)
            else:
                length += math.tau * s[2]
    return length * 1000


def envelope(result):
    return {
        metric: max(row[metric] for rows in result["pairs"].values() for row in rows)
        for metric in (
            "max_vertex_mm",
            "vm_p95_MPa",
            "vm_peak_MPa",
            "offset_mm",
            "skew_mrad",
        )
    }


def ratios(trial, base):
    """Check stiffness case by case. Compare peak alignment and stress envelopes."""
    a, b = envelope(trial), envelope(base)
    costs = {k: a[k] / b[k] for k in a if k != "vm_peak_MPa"}
    costs["work_Nmm"] = max(
        row["work_Nmm"] / ref["work_Nmm"]
        for key, rows in trial["pairs"].items()
        for row, ref in zip(rows, base["pairs"][key], strict=True)
    )
    return costs

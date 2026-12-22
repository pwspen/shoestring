"""Rank external wrist guides on the common variable-preload disk screen."""

import csv
import json
import math
from dataclasses import asdict, dataclass, replace
from functools import lru_cache
from itertools import product
from pathlib import Path

import numpy as np
from manifold3d import Manifold

from robot.arm import bowden, fairlead, routing, spec, tripod, wide_wrist
from robot.arm.bank.detail import strand
from robot.arm.split import check, pulley


@dataclass(frozen=True)
class Trial:
    plate: float
    upper: float
    lower: float
    height: float
    pitch: float
    x: float
    z: float
    lower_offset: float
    swivel: bool

    def install(self, arm):
        """Study axes in mm, installed geometry in m."""
        top = (self.plate / 1000, self.x / 1000, self.z / 1000)
        lower = (top[0], -self.lower_offset / 1000, -self.lower_offset / 1000)
        s = replace(
            arm.split,
            top=top,
            lower=lower,
            sheave=self.pitch / 1000,
            throat=(self.upper / 1000, self.lower / 1000, self.height / 1000),
        )
        return replace(
            arm, split=s, wide_wrist=replace(arm.wide_wrist, top=top, lower=lower)
        )


def grid():
    for station, upper, lower, height, r, (x, z), offset, sw in product(
        (-46, -48, -50),
        (24, 25),
        (44, 46, 48, 50),
        (-2, -5, -8),
        (6, 6.5, 7, 8, 9, 10),
        ((-10.5, 14.5), (-11, 14), (-12, 14), (-14, 15), (-16, 16), (-19, 16)),
        (9, 11),
        (False, True),
    ):
        yield Trial(station, upper, lower, height, r, x, z, offset, sw)


class Screen:
    """Reuse the moving assembly and housing meshes across the entire grid."""

    def __init__(self, arm, steps):
        self.arm = arm
        self.wheel = lru_cache(None)(self.wheel)
        self.mouth = lru_cache(None)(self.mouth)
        bodies, hinges = tripod.assembly(arm)
        pivot = pulley.X * arm.links["forearm"].length
        fixed = [
            (k, m.translate(-pivot))
            for k, m in check.shapes(bodies["forearm"])
            if k.startswith(
                ("wrist_hub", "wrist_reader", "wrist_yoke", "wrist_joint", "wrist_d_")
            )
        ]
        moving = {
            k: check.shapes(
                [
                    s
                    for s in bodies[k]
                    if s.name.startswith(("wrist", "anchor", "cardan", "mount"))
                ]
            )
            for k in ("carrier", "hand")
        }
        self.poses = list(wide_wrist.poses(arm.wide_wrist, steps))
        self.obstacles = []
        self.frames = []
        for p, d in self.poses:
            f = check.frames(arm, hinges, pitch=math.degrees(p), side=math.degrees(d))
            pt, r = f["forearm"]
            obs = []
            for k, parts in moving.items():
                v, q = f[k]
                obs.extend(
                    check.transform(parts, (r.inv().apply(v - pt) - pivot, r.inv() * q))
                )
            obs.extend(
                (f"housing{i}", strand(u, arm.tripod.housing_od / 2))
                for i, u in enumerate(bowden.loop(arm, p, d, jointed=True).paths(49))
            )
            self.frames.append(fixed + obs)
            self.obstacles.extend(obs)
        self.obstacles.extend(fixed)
        self.boxes = np.array([m.bounding_box() for _, m in self.obstacles])

    def clash(self, shape):
        gap = self.arm.tripod.clearance
        box = shape.bounding_box()
        mask = np.maximum(self.boxes[:, :3] - box[3:], box[:3] - self.boxes[:, 3:])
        for i in np.flatnonzero((mask < gap).all(axis=1)):
            name, m = self.obstacles[i]
            if shape.min_gap(m, gap) < gap:
                return name
        return ""

    def wheel(self, x, z, r, lo, hi, swivel, y):
        s = self.arm.split
        rim = r + s.wheel_lip
        if swivel:
            # The free gimbal can put a rim corner anywhere on this sphere.
            return self.clash(
                Manifold.sphere(
                    math.hypot(rim, s.wheel_width / 2), quality=48
                ).translate((x, y, z))
            )
        wheel = Manifold.cylinder(hi - lo, rim, quality=64).rotate((-90, 0, 0))
        return self.clash(wheel.translate((x, lo, z)))

    def mouth(self, x, y, z):
        t, w = self.arm.tripod, self.arm.wide_wrist
        r = t.cord_bend - self.arm.tendon.line / 2
        theta = math.radians(w.flare)
        lip = t.line_bore / 2 + r * (1 - math.cos(theta)) + w.shell
        shell = Manifold.cylinder(t.web + r * math.sin(theta), lip, quality=48)
        return self.clash(shell.rotate((0, 90, 0)).translate((x - t.web, y, z)))

    def evaluate(self, trial, *, cords=False):
        arm = trial.install(self.arm)
        s, t = arm.split, arm.tripod
        walls = pulley.bounds(arm)
        for (x, bx, bz), (y, z), (lo, hi) in zip(
            (s.top, s.lower, s.lower), routing.outlets(arm)[:3], walls, strict=True
        ):
            blocker = self.mouth(x, y, z) or self.wheel(
                bx, bz, s.sheave, lo, hi, trial.swivel, y if trial.swivel else 0
            )
            if blocker:
                return {"reject": blocker}
        try:
            paths = [
                pulley.route(arm, *pose, swivel=trial.swivel) for pose in self.poses
            ]
            score = min(wide_wrist.capacity(arm, path)[1] for path in paths)
        except (spec.SpecError, np.linalg.LinAlgError):
            return {"reject": "tangent or singularity"}
        stroke = max(np.ptp([path.length for path in paths], axis=0))
        fleet = max(
            np.max(abs((path.enter * path.axis).sum(axis=1)) * (path.wrap > 0))
            for path in paths
        )
        reason = ""
        # Clear the full circular seat even on the side away from its slot.
        angle = max(
            np.arccos(np.clip(path.v @ bowden.rotation(*pose)[:, 0], -1, 1)).max()
            for path, pose in zip(paths, self.poses, strict=True)
        )
        seat = (
            t.key_seat / 2 * math.cos(angle)
            - (t.plate + fairlead.rise(t)) * math.sin(angle)
            - arm.tendon.line / 2
        )
        if seat < t.clearance:
            reason = "anchor"
        elif score < t.test_torque:
            reason = "disk"
        elif stroke + s.takeup_reserve > arm.bank.pull:
            reason = "travel"
        elif max(max(path.turn) for path in paths) > math.radians(arm.wide_wrist.flare):
            reason = "flare"
        elif (
            not trial.swivel
            and min(pulley.margin(arm, path) for path in paths) < t.clearance
        ):
            reason = "axle"
        if cords and not reason:
            for path, obs in zip(paths, self.frames, strict=True):
                for line in path.paths(t.cord_bend):
                    wire = strand(check.unique(line), arm.tendon.line / 2)
                    distance, _, other = check.gap([("cord", wire)], obs, t.clearance)
                    if distance < t.clearance:
                        return {"reject": "cord to " + other}
        return {
            "reject": reason,
            "disk": score,
            "fleet": math.degrees(math.asin(min(fleet, 1))),
            "stroke": stroke * 1000,
        }


def select(rows, dense, swivel):
    """The coarse set is a subset, so its minimum bounds the dense score above."""
    candidates = sorted(
        (r for r in rows if not r["reject"] and r["swivel"] == swivel),
        key=lambda r: -r["disk"],
    )
    best = None
    for row in candidates:
        if best and row["disk"] <= best["dense_disk"]:
            break
        trial = Trial(**{k: row[k] for k in Trial.__annotations__})
        result = dense.evaluate(trial, cords=True)
        row["dense_reject"] = result["reject"]
        if not result["reject"]:
            row["dense_disk"] = result["disk"]
            if not best or result["disk"] > best["dense_disk"]:
                best = row
    if best:
        best["winner"] = True
    return best


def run(folder):
    folder.mkdir(exist_ok=True, parents=True)
    arm = spec.load(split=True)
    screen = Screen(arm, 4)
    rows = [asdict(t) | screen.evaluate(t) for t in grid()]
    dense = Screen(arm, 20)
    series = []
    curves = []
    for sw in (False, True):
        winner = select(rows, dense, sw)
        print(winner, flush=True)
        if winner:
            trial = Trial(**{k: winner[k] for k in Trial.__annotations__})
            model = trial.install(arm)
            limits = {}
            for p, d in dense.poses:
                path = pulley.route(model, p, d, swivel=sw)
                score = wide_wrist.capacity(model, path)[1]
                limits[p] = min(score, limits.get(p, math.inf))
            curves.append(
                {
                    "name": "Ideal swivel" if sw else "Sliding wheel",
                    "x": np.degrees(list(limits)).round(5).tolist(),
                    "y": list(limits.values()),
                }
            )
        feasible = [row for row in rows if not row["reject"] and row["swivel"] == sw]
        series.append(
            {
                "name": "Ideal swivel" if sw else "Sliding wheel",
                "x": [row["lower"] for row in feasible],
                "y": [row["disk"] for row in feasible],
            }
        )
    with (folder / "wrist.csv").open("w", newline="") as f:
        out = csv.DictWriter(
            f,
            fieldnames=[
                *Trial.__annotations__,
                "reject",
                "disk",
                "fleet",
                "stroke",
                "dense_reject",
                "dense_disk",
                "winner",
            ],
        )
        out.writeheader()
        out.writerows(rows)
    plot = {
        "title": "External wrist • 37-pose screen before final clearance checks",
        "kind": "points",
        "x": {"label": "Lower throat lateral offset (mm)"},
        "y": {"label": "Minimum torque disk (N m)"},
        "series": series,
    }
    (folder / "wrist-grid.plot.json").write_text(
        json.dumps(plot, allow_nan=False) + "\n"
    )
    plot = {
        "title": "Wrist capacity at the weakest sampled deviation · ideal rolling",
        "kind": "line",
        "x": {"label": "Pitch (degrees)"},
        "y": {"label": "Torque disk (N m)"},
        "series": curves,
    }
    (folder / "wrist.plot.json").write_text(json.dumps(plot, allow_nan=False) + "\n")


if __name__ == "__main__":
    run(Path("build/split"))

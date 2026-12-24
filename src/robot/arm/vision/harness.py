"""Geometric slack budget. Each captured section keeps its own sampled length."""

import numpy as np
from scipy.optimize import brentq

from robot.arm.bank.detail import strand
from robot.arm.routing import unit
from robot.arm.vision.model import point
from robot.arm.vision.mounts import X, Y, Z, bar


def length(path):
    return np.linalg.norm(np.diff(path, axis=0), axis=1).sum()


def bow(a, b, direction, budget):
    """A single smooth outward bow. Solve for its amplitude at fixed polyline length."""
    chord = b - a
    n = unit(chord)
    out = unit(direction - n * (direction @ n))
    u = np.linspace(0, 1, 33)[:, None]
    straight = a + chord * u
    wave = np.sin(np.pi * u) * out
    scale = brentq(lambda h: length(straight + h * wave) - budget, 0, budget)
    return straight + wave * scale


class Harness:
    names = ("upper UVC", "lower UVC", "depth")

    def __init__(self, study, cams, poses):
        self.study = study
        self.straight = 2.5 * study.v.rib  # includes half a sleeve from the plug face
        self.cams = cams
        self.ties = np.array(study.v.wrist_tie) * np.array(
            [[1, 1, 1], [1, 1, -1], [1, -1, 0]]
        )
        spans = np.array([self.spans(study.frames(p)) for p in poses])
        self.low = spans.min(axis=0)
        self.high = spans.max(axis=0)
        self.budget = self.high + study.v.loop_extra

    def anchors(self, f, i):
        v = self.study.v
        origin = point(f["hand" if i < 2 else "forearm"], self.cams[i].exit)
        guide = point(f["forearm"], self.ties[i])
        offset = (1, -1, 0)[i] * v.rib * 2 * (Y + Z * 0.25)
        pivot = point(
            f["elbow_hub"], np.array(v.elbow_tie) * [1, 1 if i < 2 else -1, 1] + offset
        )
        upper = f["elbow_hub"][0] + f["upper_arm"][1].apply(
            np.array(v.upper_tie) * [1, 1 if i < 2 else -1, 1] + offset * Y
        )
        if i < 2:
            origin += f["hand"][1].apply(self.cams[i].lead) * (
                self.straight - v.rib / 2
            )
        return np.array([origin, guide, pivot, upper])

    def spans(self, f):
        return np.array(
            [
                np.linalg.norm(np.diff(self.anchors(f, i), axis=0), axis=1)
                for i in range(3)
            ]
        )

    def geometry(self, f):
        v = self.study.v
        runs = []
        for i, name in enumerate(self.names):
            knots = self.anchors(f, i)
            for j, label in enumerate(("wrist", "roll", "elbow")):
                direction = (
                    f["forearm"][1].apply(v.bows[i]) if j == 0 else (-Y if i < 2 else Y)
                )
                path = bow(knots[j], knots[j + 1], direction, self.budget[i, j])
                if j == 0 and i < 2:
                    path = np.vstack(
                        (
                            point(
                                f["hand"],
                                self.cams[i].exit - v.rib / 2 * self.cams[i].lead,
                            ),
                            path,
                        )
                    )
                runs.append((name + " " + label, strand(path, v.lead_od / 2)))
            for j, knot in enumerate(knots[1:]):
                runs.append(
                    (f"{name} tie{j}", bar(knot - X * v.web, knot + X * v.web, v.rib))
                )
        return runs

    def support(self):
        """Tie comb outside the moving wrist fairleads."""
        a, b, _ = self.ties
        root = np.mean(self.study.heads, axis=0) + 2 * self.study.v.rib * Z
        width = self.study.v.rib
        v_offset = a[2] * Z
        return [
            ("tie rail", bar(a, b, width)),
            ("tie stay", bar(root, a, width)),
            ("USB stay", bar(root, self.ties[2] + v_offset, width)),
            ("USB drop", bar(self.ties[2] + v_offset, self.ties[2], width)),
        ]

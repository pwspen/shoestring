"""Rerun diagnostics for the calibrated projection and actual simulated claw."""

import math
import time

import numpy as np
import rerun as rr

from robot.overlays import ArmOverlays, Trail
from robot.robots.arm import TWIN_BASE
from robot.robots.cartesian import BOUNDS, HULLS, lowest
from robot.robots.robot import point
from robot.robots.workspace import Workspace
from robot.stream import STATIC_EVERY, due, label

ROOT = "/model/workspace"
REQUEST = (255, 172, 50)
ACTUAL = (40, 218, 202)


def outline(inner: float, outer: float, right: float, left: float) -> np.ndarray:
    """Top-down envelope of calibrated radius and sweep, projected onto z=0."""
    angle = np.linspace(right, left, 97)
    arc = np.column_stack((np.cos(angle), np.sin(angle), np.zeros_like(angle)))
    return np.vstack((outer * arc, inner * arc[::-1], outer * arc[0]))


class WorkspaceView:
    def __init__(self, mapper: Workspace, labels: list[str], overlays: ArmOverlays):
        self.mapper = mapper
        self.arm = overlays
        names = [label(name) for name in labels]
        self.hand = [names.index(name) for name in HULLS]
        self.trails = (Trail(), Trail())
        self.visible = False
        self.twin: bool | None = None
        self.drawn = self.sent = -math.inf
        m = mapper.mapping
        p = m.profile
        self.follower = outline(m.inner, m.outer, *BOUNDS[0])
        self.leader = (
            outline(p.folded.reach, p.extended.reach, p.right.pan, p.left.pan)
            + TWIN_BASE
            + mapper.handle.kin.axis
        )

    def achieved(self, bodies: np.ndarray) -> np.ndarray:
        """Same XY midpoint and lowest Z as the IK objective, including deflection."""
        arm = self.arm
        other = np.mean([point(bodies[i], offset) for i, offset in arm.others], axis=0)
        pos = (arm.tip_at(bodies) + other) / 2
        pos[2] = lowest(bodies[self.hand])
        return pos

    def frame(self, t: float, bodies: np.ndarray, twin: bool) -> float:
        actual = self.achieved(bodies)
        desired = self.mapper.requested
        error = float(1000 * np.linalg.norm(actual - desired))
        for trail, pos in zip(self.trails, (desired, actual), strict=True):
            trail.seconds = self.arm.trail.seconds
            trail.add(t, pos)
        now = time.perf_counter()
        if not due(self.drawn, now):
            return error
        self.drawn = now
        if now - self.sent >= STATIC_EVERY or twin != self.twin:
            self.sent = now
            self.twin = twin
            lines = [self.follower, self.leader] if twin else [self.follower]
            rr.log(
                f"{ROOT}/range",
                rr.LineStrips3D(lines, colors=[(135, 158, 190)], radii=0.002),
                static=True,
            )
        limits = ", ".join(self.mapper.limits)
        caption = f"requested · {error:.0f} mm error"
        if limits:
            caption += "\n" + limits
        rr.log(
            f"{ROOT}/tracking",
            rr.Points3D(
                [desired, actual],
                colors=[REQUEST, ACTUAL],
                radii=[0.009, 0.013],
                labels=[caption, "actual"],
                show_labels=True,
            ),
        )
        rr.log(
            f"{ROOT}/error",
            rr.LineStrips3D([[desired, actual]], colors=[REQUEST], radii=0.002),
        )
        if self.arm.tip_trail:
            for trail, name, color in zip(
                self.trails, ("requested", "actual"), (REQUEST, ACTUAL), strict=True
            ):
                steps, fade = trail.segments(t)
                if steps:
                    rr.log(
                        f"{ROOT}/trails/{name}",
                        rr.LineStrips3D(
                            steps,
                            radii=0.003,
                            colors=[(*color, round(255 * f)) for f in fade],
                        ),
                    )
        elif self.visible:
            rr.log(f"{ROOT}/trails", rr.Clear.recursive())
        self.visible = self.arm.tip_trail
        return error

"""Reach and fingertip motion for live and simulated robots. See viewer.md."""

import math
import time
from collections import deque
from collections.abc import Iterator, Sequence
from itertools import pairwise
from typing import NamedTuple

import numpy as np
import rerun as rr

from robot.control.settings import MAX_FADE, Settings
from robot.robots.robot import Fingertips, point
from robot.stream import due


def reach(axis: np.ndarray, points: np.ndarray) -> tuple[np.ndarray, float]:
    """A line at the height of `axis` from it toward whichever of `points` is
    farthest from it across the ground, as long as that distance; and it."""
    out = points[:, :2] - axis[:2]
    far = np.linalg.norm(out, axis=1)
    i = int(np.argmax(far))
    end = np.array(axis, dtype=float)
    end[:2] += out[i]
    return np.array([axis, end], dtype=float), float(far[i])


class TipSample(NamedTuple):
    time: float
    point: np.ndarray
    speed: float  # m/s over the step ending here


class Trail:
    """Keep enough samples to reveal earlier motion when the fade increases."""

    def __init__(self, seconds: float = 1.0) -> None:
        self.seconds = seconds
        self.points: deque[TipSample] = deque()

    def add(self, t: float, p: np.ndarray) -> None:
        """Replace repeated samples and measure each step just once."""
        while self.points and t <= self.points[-1].time:
            self.points.pop()
        speed = 0.0
        if self.points:
            last = self.points[-1]
            speed = float(np.linalg.norm(p - last.point)) / (t - last.time)
        self.points.append(TipSample(t, p, speed))
        # Keep the start of the oldest visible step.
        while len(self.points) > 1 and self.points[1].time <= t - MAX_FADE:
            self.points.popleft()

    def _recent(self, t: float) -> Iterator[tuple[TipSample, TipSample]]:
        """Visible steps, newest first, selected by their end time."""
        for b, a in pairwise(reversed(self.points)):
            if b.time <= t - self.seconds:
                break
            yield a, b

    def segments(self, t: float) -> tuple[list[np.ndarray], list[float]]:
        """Each visible step as its own strip with opacity from 0 to 1."""
        steps, fade = [], []
        for a, b in reversed(list(self._recent(t))):
            steps.append(np.array([a.point, b.point]))
            fade.append(1 - (t - b.time) / self.seconds)
        return steps, fade

    @property
    def speed(self) -> float:
        return self.points[-1].speed if self.points else 0.0

    def fastest(self, t: float) -> float:
        return max((b.speed for _, b in self._recent(t)), default=0.0)


LIME = (50, 205, 50)  # the reach lines and their lengths
BLUE = (60, 140, 255)  # trail and base readouts
DROP = 0.05  # m under its pan axis where an arm's reach is shown
TIP_DROP = 0.3  # m under it where its tip speed is, below the reach on screen


def show_reach(path: str, axis: np.ndarray, extent: np.ndarray) -> None:
    """A lime line at base level from `axis` out as far as `extent` reaches,
    and its length, fixed under the axis."""
    line, length = reach(axis, extent)
    rr.log(path, rr.LineStrips3D([line], radii=0.005, colors=[LIME]))
    rr.log(
        f"{path}/length",
        rr.Points3D(
            [axis - (0.0, 0.0, DROP)],
            radii=[0.005],
            colors=[LIME],
            labels=[f"reach\n{length:.2f}m"],
        ),
    )


def show_readout(
    path: str,
    axis: np.ndarray,
    trail: Trail | None,
    t: float,
    clearance: float | None = None,
    *,
    label: str = "tip",
) -> None:
    """Show clearance independently of the optional speed readout."""
    lines = []
    if trail:
        lines.extend(
            [label, f"{trail.speed:.2f} m/s", f"max {trail.fastest(t):.2f} m/s"]
        )
    if clearance is not None:
        lines.append(f"clearance {clearance * 1000:.0f} mm")
    rr.log(
        path,
        rr.Points3D(
            [axis - (0.0, 0.0, TIP_DROP)],
            radii=[0.005],
            colors=[BLUE],
            labels=["\n".join(lines)],
        ),
    )


class Indicators:
    """Draw an arm's measurements and clear any that just turned off."""

    def __init__(self, root: str, *, handle: bool = False) -> None:
        self.root = root
        self.handle = handle
        self.trail = Trail()
        self.reach_line = self.tip_trail = False
        self._visible: set[str] = set()

    def configure(self, settings: Settings) -> None:
        self.reach_line = settings.reach_line
        self.tip_trail = settings.tip_trail
        self.trail.seconds = settings.fade_time

    def draw(
        self,
        t: float,
        axis: np.ndarray,
        extent: np.ndarray | None,
        clearance: float | None = None,
    ) -> None:
        visible: set[str] = set()
        if extent is not None:
            visible.add("reach")
            show_reach(f"{self.root}/reach", axis, extent)
        if self.tip_trail and not self.handle:
            steps, fade = self.trail.segments(t)
            if steps:
                visible.add("trail")
                colours = [(*BLUE, round(255 * f)) for f in fade]
                rr.log(
                    f"{self.root}/trail",
                    rr.LineStrips3D(steps, radii=0.004, colors=colours),
                )
        if self.tip_trail or clearance is not None:
            visible.add("speed")
            show_readout(
                f"{self.root}/speed",
                axis,
                self.trail if self.tip_trail else None,
                t,
                clearance,
                label="handle" if self.handle else "tip",
            )
        # Rerun retains the last sample, including the child distance label.
        for name in self._visible - visible:
            rr.log(f"{self.root}/{name}", rr.Clear.recursive())
        self._visible = visible


class ArmOverlays(Indicators):
    """Measure the primary arm from the same body transforms the viewer draws."""

    def __init__(
        self, tips: Fingertips, labels: Sequence[str], root: str = "/model/overlays"
    ) -> None:
        super().__init__(root)
        names = [label.split("/")[-1] for label in labels]
        self.axis = np.array(tips.axis)
        self.tip = names.index(tips.tip)
        self.offset = np.array(tips.tip_at)
        self.other = None
        if tips.other_tip:
            self.other = names.index(tips.other_tip[0])
            self.other_offset = np.array(tips.other_tip[1])
        self._drawn = -math.inf

    def tip_at(self, body_q: np.ndarray) -> np.ndarray:
        return point(body_q[self.tip], self.offset)

    def update(self, t: float, body_q: np.ndarray) -> np.ndarray:
        tip = self.tip_at(body_q)
        self.trail.add(t, tip)
        return tip

    def draw_arm(
        self, t: float, body_q: np.ndarray, clearance: float | None = None
    ) -> None:
        extent = None
        if self.reach_line:
            tips = [self.tip_at(body_q)]
            if self.other is not None:
                tips.append(point(body_q[self.other], self.other_offset))
            extent = np.concatenate([body_q[:, :3], tips])
        self.draw(t, self.axis, extent, clearance)

    def frame(self, t: float, body_q: np.ndarray) -> dict[str, float]:
        """Without playground scoring, sample every read and draw at stream rate."""
        self.update(t, body_q)
        now = time.perf_counter()
        if due(self._drawn, now):
            self._drawn = now
            self.draw_arm(t, body_q)
        return {"tip/speed": self.trail.speed, "tip/fastest": self.trail.fastest(t)}

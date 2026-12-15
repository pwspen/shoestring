"""The playground's games, plain numbers in and out: a fading trail behind
the fingertip, how fast it went, targets to touch with it, and how far out an
arm reaches. See play.md."""

import math
from collections import deque
from collections.abc import Callable, Iterator
from itertools import pairwise
from typing import NamedTuple

import numpy as np

from robot.control.settings import MAX_FADE

RADIUS = 0.04  # m from a target's centre that counts as touching it
HOLD = 1.0  # s to stay there when holding

Sample = Callable[[np.ndarray | None], np.ndarray]  # the last target → the next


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


class Targets:
    """Touch each target with the fingertip; with `hold`, stay within
    `RADIUS` for that long. Each one done brings the next from `sample`."""

    def __init__(self, sample: Sample, hold: float = 0.0) -> None:
        self.sample, self.hold = sample, hold
        self.at = sample(None)
        self.done = 0
        self.seconds = math.nan  # how long the last one took
        self.since: float | None = None  # when the current one appeared
        self.inside: float | None = None  # when the fingertip reached it

    def update(self, t: float, tip: np.ndarray) -> str | None:
        """A note when the current target is done, else None."""
        if self.since is None:
            self.since = t
        if np.linalg.norm(tip - self.at) > RADIUS:
            self.inside = None
            return None
        if self.inside is None:
            self.inside = t
        if t - self.inside < self.hold:
            return None
        self.done += 1
        self.seconds = t - self.since
        self.at, self.since, self.inside = self.sample(self.at), t, None
        return f"Target {self.done} in {self.seconds:.1f} s"

    def progress(self, t: float) -> float:
        """How much of the hold is done, 0–1; touching counts whole."""
        if self.inside is None:
            return 0.0
        return 1.0 if not self.hold else min(1.0, (t - self.inside) / self.hold)

"""The playground's games, plain numbers in and out: a fading trail behind
the fingertip, how fast it went, targets to touch with it, and how far out an
arm reaches. See play.md."""

import math
from collections import deque
from collections.abc import Callable
from itertools import pairwise

import numpy as np

TRAIL = 6.0  # s of fingertip path drawn
RECENT = 3.0  # s the top speed is taken over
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


class Trail:
    """Where the fingertip was over the last `seconds`, oldest first."""

    def __init__(self, seconds: float = TRAIL) -> None:
        self.seconds = seconds
        self.points: deque[tuple[float, np.ndarray]] = deque()

    def add(self, t: float, p: np.ndarray) -> None:
        """A point at `t`; a second one at the same time replaces the first,
        so no step takes no time."""
        if self.points and t <= self.points[-1][0]:
            self.points.pop()
        self.points.append((t, p))
        while self.points[0][0] < t - self.seconds:
            self.points.popleft()

    def segments(self, t: float) -> tuple[list[np.ndarray], list[float]]:
        """Each step of the path as its own strip, and how faded it is (0–1)."""
        steps, fade = [], []
        for (_, a), (when, b) in pairwise(self.points):
            steps.append(np.array([a, b]))
            fade.append(max(0.0, 1 - (t - when) / self.seconds))
        return steps, fade

    def speeds(self) -> list[float]:
        """The fingertip's speed over each step, m/s, oldest first."""
        return [
            float(np.linalg.norm(b - a)) / (tb - ta)
            for (ta, a), (tb, b) in pairwise(self.points)
        ]

    @property
    def speed(self) -> float:
        """Over the last step, 0 before there is one."""
        return (self.speeds() or [0.0])[-1]

    def fastest(self, t: float, seconds: float = RECENT) -> float:
        """The top speed over the steps that ended in the last `seconds`."""
        ends = [when for when, _ in self.points][1:]
        recent = [v for when, v in zip(ends, self.speeds()) if when >= t - seconds]
        return max(recent, default=0.0)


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

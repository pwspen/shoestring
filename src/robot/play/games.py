"""The playground's games, plain numbers in and out: a fading trail behind
the fingertip and targets to touch with it. See play.md."""

import math
from collections import deque
from collections.abc import Callable

import numpy as np

TRAIL = 6.0  # s of fingertip path drawn
RADIUS = 0.04  # m from a target's centre that counts as touching it
HOLD = 1.0  # s to stay there when holding

Sample = Callable[[np.ndarray | None], np.ndarray]  # the last target → the next


class Trail:
    """Where the fingertip was over the last `seconds`, oldest first."""

    def __init__(self, seconds: float = TRAIL) -> None:
        self.seconds = seconds
        self.points: deque[tuple[float, np.ndarray]] = deque()

    def add(self, t: float, p: np.ndarray) -> None:
        self.points.append((t, p))
        while self.points[0][0] < t - self.seconds:
            self.points.popleft()

    def segments(self, t: float) -> tuple[list[np.ndarray], list[float]]:
        """Each step of the path as its own strip, and how faded it is (0–1)."""
        steps, fade = [], []
        for (_, a), (when, b) in zip(self.points, list(self.points)[1:]):
            steps.append(np.array([a, b]))
            fade.append(max(0.0, 1 - (t - when) / self.seconds))
        return steps, fade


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

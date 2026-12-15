"""Targets to touch or hold with the fingertip. See play.md."""

import math
from collections.abc import Callable

import numpy as np

RADIUS = 0.04  # m from a target's centre that counts as touching it
HOLD = 1.0  # s to stay there when holding

Sample = Callable[[np.ndarray | None], np.ndarray]  # the last target → the next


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

"""Time-stamped, calibrated SO-101 angles before any follower mapping."""

import json
from bisect import bisect_right
from math import isfinite
from pathlib import Path
from typing import TextIO

from robot.robots import desk, so101

KEYS = (*so101.LIKE_ARM, "gripper")


class Recorder:
    def __init__(self, stream: TextIO, calibration: Path):
        self.stream = stream
        self.last = -1.0
        print(
            json.dumps(
                {
                    "model": so101.URDF,
                    "servo": desk.fingerprint(calibration),
                    "joints": KEYS,
                }
            ),
            file=stream,
        )

    def add(self, t: float, pose: dict[str, float]) -> None:
        if t > self.last:
            print(
                json.dumps([t, *(pose[key] for key in KEYS)], allow_nan=False),
                file=self.stream,
            )
            self.last = t


class Replay:
    def __init__(self, path: Path, calibration: Path | None):
        self.times: list[float] = []
        self.samples: list[list[float]] = []
        try:
            with path.open() as stream:
                header = json.loads(stream.readline())
                if header["model"] != so101.URDF or header["joints"] != list(KEYS):
                    raise ValueError("unexpected leader model or joints")
                if calibration and header["servo"] != desk.fingerprint(calibration):
                    raise ValueError("servo calibration mismatch, check --leader-id")
                for line in stream:
                    row = json.loads(line)
                    if (
                        not isinstance(row, list)
                        or len(row) != len(KEYS) + 1
                        or not all(isfinite(v) for v in row)
                    ):
                        raise ValueError("invalid sample")
                    t, *values = row
                    if self.times and t <= self.times[-1]:
                        raise ValueError("sample times must increase")
                    self.times.append(t)
                    self.samples.append(values)
            if not self.times:
                raise ValueError("empty recording")
        except (OSError, KeyError, TypeError, ValueError, OverflowError) as error:
            raise SystemExit(f"Cannot replay {path} ({error}).") from error

    def pose(self, t: float) -> dict[str, float]:
        """Resample at the simulator's clock rate. Hold the last pose at EOF."""
        t += self.times[0]
        i = bisect_right(self.times, t)
        if i == 0 or i == len(self.times):
            return dict(zip(KEYS, self.samples[i - 1 if i else 0], strict=True))
        u = (t - self.times[i - 1]) / (self.times[i] - self.times[i - 1])
        return {
            key: a + u * (b - a)
            for key, a, b in zip(
                KEYS, self.samples[i - 1], self.samples[i], strict=True
            )
        }

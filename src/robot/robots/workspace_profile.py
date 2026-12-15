"""Measure a leader in its bend plane. Distances are metres, angles radians."""

import json
from collections.abc import Callable
from dataclasses import asdict, dataclass
from math import cos, radians, sin
from pathlib import Path

import numpy as np

from robot.robots import desk, so101


@dataclass(frozen=True)
class Sample:
    reach: float
    height: float
    pan: float
    lift: float
    elbow: float
    bend: float
    roll: float


class Handle:
    """SO-101 adapter. The trigger and the lateral handle offset don't set reach."""

    def __init__(self, plane: desk.Plane):
        self.plane = plane
        self.kin = desk.kinematics()

    def measure(self, pose: dict[str, float]) -> Sample:
        handle, surface = self.kin.grip(pose)
        pan, lift, elbow, bend, roll = (
            so101.aligned(name, pose[name]) for name in so101.LIKE_ARM
        )
        reach = float(handle[0] * cos(pan) + handle[1] * sin(pan))
        return Sample(
            max(0.0, reach), self.plane.clearance(surface), pan, lift, elbow, bend, roll
        )


@dataclass(frozen=True)
class Profile:
    folded: Sample
    working: Sample
    extended: Sample
    high: Sample
    left: Sample
    right: Sample

    def __post_init__(self) -> None:
        for sample in vars(self).values():
            if not all(
                isinstance(x, (float, int)) and np.isfinite(x)
                for x in vars(sample).values()
            ):
                raise ValueError("invalid reference")
        near, mid, far = self.folded, self.working, self.extended
        if near.reach < 0 or min(mid.reach - near.reach, far.reach - mid.reach) < 0.04:
            raise ValueError(
                "Spread the forward reaches at least 4 cm apart, keeping the handle in front."
            )
        if near.elbow < mid.elbow + radians(20) or mid.elbow < far.elbow + radians(20):
            raise ValueError(
                "Bend the elbow progressively from extended to working to folded (at least 20° per step)."
            )
        if far.height <= 0.02:
            raise ValueError(
                "Reach forward with the handle horizontal and above the desk."
            )
        if mid.height < 0.05 or self.high.height < mid.height + 0.06:
            raise ValueError(
                "Hold the working pose at least 5 cm above the desk and the high pose at least 6 cm higher."
            )
        if not self.right.pan + radians(25) < mid.pan < self.left.pan - radians(25):
            raise ValueError("Sweep at least 25° each way from the working pose.")


def path_for(calibration: Path) -> Path:
    return Path.home() / ".config" / "robot" / "workspaces" / calibration.name


def load(calibration: Path) -> Profile:
    path = path_for(calibration)
    try:
        data = json.loads(path.read_text())
        if data["desk"] != desk.fingerprint(desk.desk_path(calibration)):
            raise ValueError("desk calibration changed")
        return Profile(
            **{name: Sample(**ref) for name, ref in data["references"].items()}
        )
    except (OSError, KeyError, ValueError, TypeError, AttributeError) as error:
        raise SystemExit(
            f"Cannot use workspace {path} ({error}). Run 'uv run main calibrate-workspace' with the same leader options."
        ) from error


def calibrate(calibration: Path, read: Callable[[], dict[str, float]]) -> None:
    handle = Handle(desk.load(calibration))
    print(
        "Face forward for the first four poses. Hold still and press Enter. Ctrl+C cancels."
    )
    samples = []
    for i, prompt in enumerate(
        (
            "Fully tuck the elbow, handle in front of the base",
            "Comfortable working pose, partway out and 5–15 cm above the desk",
            "Reach straight forward as far as comfortable, handle horizontal",
            "Raise the handle to your highest comfortable position",
            "From working pose, sweep as far left as comfortable",
            "From working pose, sweep as far right as comfortable",
        ),
        1,
    ):
        input(f"{i}/6  {prompt} > ")
        sample = handle.measure(read())
        print(
            f"Reach {sample.reach * 1000:.0f} mm, clearance {sample.height * 1000:.0f} mm, pan {np.degrees(sample.pan):.1f}°, elbow {np.degrees(sample.elbow):.1f}°"
        )
        samples.append(sample)
    try:
        profile = Profile(*samples)
    except ValueError as error:
        raise SystemExit(f"Workspace calibration not saved. {error}") from error
    path = path_for(calibration)
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_suffix(".tmp")
    temp.write_text(
        json.dumps(
            {
                "desk": desk.fingerprint(desk.desk_path(calibration)),
                "references": asdict(profile),
            },
            indent=2,
        )
    )
    temp.replace(path)
    print(f"Workspace saved to {path}.")

"""SO-101 desk calibration in metres relative to the pan axis at base level."""

import hashlib
import json
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from robot.robots import so101

MIN_UP = np.cos(np.radians(15))


@dataclass(frozen=True)
class Plane:
    normal: np.ndarray  # upward unit vector
    offset: float

    def clearance(self, surface: np.ndarray) -> float:
        return float(np.min(surface @ self.normal) - self.offset)


def fit(touches: list[np.ndarray]) -> Plane:
    """Refit the supporting plane as the lowest vertex changes with the tilt."""
    if len(touches) < 3:
        raise ValueError("Need at least three desk touches.")
    normal = np.array([0.0, 0.0, 1.0])
    for _ in range(6):
        points = np.array([s[np.argmin(s @ normal)] for s in touches])
        centre = points.mean(axis=0)
        _, spread, axes = np.linalg.svd(points - centre, full_matrices=False)
        if spread[1] < 0.025 * np.sqrt(len(points)):
            raise ValueError(
                "Spread touches farther apart both across and along the desk."
            )
        normal = axes[-1] * np.sign(axes[-1, 2])
        if normal[2] < MIN_UP:
            raise ValueError("Desk tilt exceeds 15 degrees. Check servo calibration.")
    plane = Plane(normal, float(centre @ normal))
    errors = np.array([plane.clearance(s) for s in touches])
    worst = int(np.argmax(abs(errors)))
    if abs(errors[worst]) > 0.008 or np.mean(errors**2) > 0.004**2:
        raise ValueError(
            f"Inconsistent touches. Touch {worst + 1} missed by {errors[worst] * 1000:+.1f} mm. Check servo calibration and repeat."
        )
    return plane


def desk_path(calibration: Path) -> Path:
    return Path.home() / ".config" / "robot" / "desks" / calibration.name


def fingerprint(calibration: Path) -> str:
    return hashlib.sha256(calibration.read_bytes()).hexdigest()


def load(calibration: Path) -> Plane:
    path = desk_path(calibration)
    try:
        data = json.loads(path.read_text())
        if not isinstance(data, dict) or data.get("model") != so101.URDF:
            raise ValueError("leader geometry changed")
        if data["servo"] != fingerprint(calibration):
            raise ValueError("servo calibration changed")
        normal = np.asarray(data["normal"], dtype=float)
        offset = float(data["offset"])
        if (
            normal.shape != (3,)
            or not np.isclose(np.linalg.norm(normal), 1)
            or normal[2] < MIN_UP
            or not np.isfinite(offset)
        ):
            raise ValueError("invalid plane")
        return Plane(normal, offset)
    except (OSError, KeyError, ValueError, TypeError) as error:
        raise SystemExit(
            f"Cannot use desk calibration {path} ({error}). Run 'uv run main calibrate-desk' with the same leader options."
        ) from error


def kinematics() -> so101.Kinematics:
    try:
        return so101.Kinematics()
    except OSError as error:
        raise SystemExit(
            f"Desk mapping needs the SO-101 model. Check the download and retry ({error})."
        ) from error


def calibrate(calibration: Path, read: Callable[[], dict[str, float]]) -> None:
    kin = kinematics()
    print(
        "Rest the fixed SO-101 handle lightly on the desk. Keep the trigger and your fingers clear.\n"
        "Spread touches across the workspace. Hold still and press Enter at each one. Ctrl+C cancels."
    )
    touches = []
    for tilt in ("handle angled down", "handle pointing straight down"):
        for reach in ("near", "far"):
            for side in ("left", "centre", "right"):
                input(f"{len(touches) + 1}/12  {tilt}, {reach} {side} > ")
                _, surface = kin.grip(read())
                touches.append(surface)
    try:
        plane = fit(touches)
    except ValueError as error:
        raise SystemExit(f"Desk calibration not saved. {error}") from error
    errors = np.array([plane.clearance(s) for s in touches]) * 1000
    path = desk_path(calibration)
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_suffix(".tmp")
    temp.write_text(
        json.dumps(
            {
                "model": so101.URDF,
                "servo": fingerprint(calibration),
                "normal": plane.normal.tolist(),
                "offset": plane.offset,
            }
        )
    )
    temp.replace(path)
    print(
        f"Desk saved to {path}. Touch errors RMS {np.sqrt(np.mean(errors**2)):.1f} mm, worst {max(abs(errors)):.1f} mm."
    )

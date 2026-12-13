"""A servo-like fake bus for the control tests, so they need neither hardware
nor physics: the elbow hits an obstacle at OBSTACLE degrees and the gripper
closes on an object at GRASP % open, so their load climbs until the limiter
holds them back. Not a test module; discovery only takes `*_test.py`."""

from typing import Any

JOINTS = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
]
OBSTACLE = 20.0  # elbow_flex can't go past this, in degrees
TORQUE_LIMIT = {"gripper": 50.0}  # %, as lerobot sets it
GRASP = 15.0  # the gripper can't close past this, in % open
STIFFNESS = 8.0  # % load per degree of goal - position, like the servo's P loop
FOLLOW = 0.3  # fraction of the remaining distance moved per cycle


class ServoBus:
    def __init__(self) -> None:
        self.motors = {name: i + 1 for i, name in enumerate(JOINTS)}
        self._position = {f"{name}.pos": 0.0 for name in JOINTS}
        self._load = {name: 0.0 for name in JOINTS}

    def sync_read(self, data_name: str, *, normalize: bool = True) -> dict[str, Any]:
        values: dict[str, Any] = {}
        for name in JOINTS:
            load = int(10 * self._load[name])
            limit = int(10 * TORQUE_LIMIT.get(name, 100.0))
            values[name] = {
                "Present_Load": load,
                "Torque_Limit": limit,
                "Max_Torque_Limit": limit,
                "Status": 32 if abs(load) >= limit else 0,  # saturated
            }.get(data_name, 0)
        return values

    def read(self) -> tuple[dict[str, float], dict[str, float]]:
        """Follower positions and a leader standing still, keyed `<joint>.pos`."""
        return dict(self._position), {f"{name}.pos": 0.0 for name in JOINTS}

    def send(self, goal: dict[str, float]) -> dict[str, float]:
        """Move toward `goal`, with load from the remaining error, like the servo."""
        for name in JOINTS:
            key = f"{name}.pos"
            position = self._position[key]
            position += FOLLOW * (goal[key] - position)
            if name == "elbow_flex":
                position = min(position, OBSTACLE)
            elif name == "gripper":
                position = max(position, GRASP)
            self._position[key] = position
            # The P loop pushes with the error left after moving; clipped like a servo.
            load = STIFFNESS * (goal[key] - position)
            limit = TORQUE_LIMIT.get(name, 100.0)
            self._load[name] = max(-limit, min(limit, load))
        return goal

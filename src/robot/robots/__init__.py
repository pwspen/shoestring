"""The robots `--robot` can name. `load` imports one on demand, since each pulls
in its own heavy dependencies (lerobot, newton)."""

from robot.robots.robot import Actuator, Joint, Robot

NAMES = ("so100", "arm", "tripod")

__all__ = ["NAMES", "Actuator", "Joint", "Robot", "load"]


def load(name: str) -> Robot:
    if name == "so100":
        from robot.robots import so100

        return so100.ROBOT
    if name == "tripod":
        from robot.robots import tripod

        return tripod.ROBOT
    if name == "arm":
        from robot.robots import arm

        return arm.ROBOT
    raise ValueError(f"unknown robot {name!r}, one of {', '.join(NAMES)}")

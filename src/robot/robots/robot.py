"""What a robot is to the rest of the package.

Live and simulated runs share one description: the joints in the units the
control loop and dashboard speak (lerobot's degrees from the middle of each
joint's calibrated range, the gripper in % open), the actuator behind each, a
Newton model of the bodies, and, where the hardware exists, how to connect to
it. `robot.sim.SimBus` drives the model with the actuators; `robot.viewer.Pose`
draws it from the angles a live arm reports.
"""

from __future__ import annotations

import argparse
import math
from bisect import bisect_left
from collections.abc import Callable
from contextlib import AbstractContextManager
from dataclasses import dataclass
from typing import TYPE_CHECKING, Protocol

import numpy as np

from robot.control.telemetry import Bus

if TYPE_CHECKING:
    import newton

    from robot.sim import SimBus

DEG = 180 / math.pi  # units per radian for a joint reported in degrees


@dataclass(frozen=True)
class Actuator:
    """What drives a joint, in joint space: motor figures times the ratio."""

    peak: float  # N·m it can reach; a servo's stall torque
    continuous: float  # N·m it sustains; the Torque_Limit the dashboard shows
    speed: float  # rad/s with no load
    # N·m/rad from the horn to the joint: a servo's own position loop, or a
    # series spring behind it. None is a torque motor whose driver runs the
    # position loop (sim.KP, sim.KD).
    stiffness: float | None = None
    ratio: float = 1.0  # actuator turns per joint turn, for horn-side figures
    counts: float = 4096 / math.tau  # encoder steps per joint radian
    coupled: str | None = None  # this joint's tendon also wraps that joint's axis
    plot_load: bool = True  # include this motor in the viewer load plot
    torque_curve: tuple[tuple[float, float], ...] = ()  # joint rad/s, N·m

    def drive_limit(self, speed: float) -> float:
        """Available driving torque at this absolute speed. Braking uses peak."""
        if speed >= self.speed:
            return 0.0
        if not self.torque_curve:
            return self.peak * (1 - speed / self.speed)
        i = bisect_left(self.torque_curve, (speed,), lo=1)
        x0, y0 = self.torque_curve[i - 1]
        x1, y1 = self.torque_curve[i]
        return y0 + (y1 - y0) * (speed - x0) / (x1 - x0)


@dataclass(frozen=True)
class Joint:
    name: str  # as lerobot, the limiter and the dashboard know it
    actuator: Actuator
    range: tuple[float, float]  # in units; what the fake leader sweeps within
    gain: float = DEG  # units per radian of the model's joint angle
    zero: float = 0.0  # the model's angle at 0 units

    def to_units(self, angle: float) -> float:
        """A plain float, since snapshots are sent as JSON."""
        return float(self.gain * (angle - self.zero))

    def to_angle(self, value: float) -> float:
        return self.zero + value / self.gain

    @property
    def centre(self) -> float:
        return sum(self.range) / 2


@dataclass(frozen=True)
class Play:
    """Where the sim's playground (robot.play) goes for this robot, in m."""

    collide: tuple[str, ...]  # bodies that hit the props; the rest pass through
    floor: float  # z of the floor; the base stands on a pedestal down to it
    table: tuple[float, float, float]  # centre of the table's top surface


@dataclass(frozen=True)
class Fingertips:
    """Fingertip landmarks in local body frames and the pan axis at base level."""

    tip: str  # the body the fingertip is on
    tip_at: tuple[float, float, float]  # the fingertip in that body's frame
    # Each additional tip counts toward reach only, never game scoring.
    other_tips: tuple[tuple[str, tuple[float, float, float]], ...] = ()
    axis: tuple[float, float, float] = (0.0, 0.0, 0.0)


Read = Callable[[], tuple[dict[str, float], dict[str, float]]]
Send = Callable[[dict[str, float]], dict[str, float]]
Loop = tuple[Bus, Read, Send]  # what the control loop needs: bus, read, send
Live = Callable[[argparse.Namespace], AbstractContextManager[Loop]]
# Adds to a model's builder before it's finalized, e.g. the sim's playground.
Extra = Callable[["newton.ModelBuilder"], None]


class Model(Protocol):
    def __call__(
        self,
        payload: float,  # kg at the hand
        closed: bool,  # closed kinematic loops kept
        device: str,  # warp device
        extra: Extra | None = None,
    ) -> newton.Model: ...


@dataclass(frozen=True)
class Robot:
    name: str
    joints: tuple[Joint, ...]
    model: Model
    fingertips: Fingertips
    live: Live | None = None  # connects the hardware; None while it has no driver
    sim: type[SimBus] | None = None  # a SimBus subclass adding the robot's own forces
    # Runs in the terminal before the loop is put under the supervisor, where
    # nothing may prompt: e.g. finding the arms' ports, with setup on first use.
    prepare: Callable[[], object] | None = None
    solver: str = "featherstone"
    grip_joints: tuple[str, ...] = ()  # motors subject to the grip load limit
    play: Play | None = None  # where `sim --play` puts its props; None has none
    # Coupled stops that independent joint ranges cannot represent.
    limit_targets: Callable[[dict[str, float]], dict[str, float]] = dict

    @property
    def index(self) -> dict[str, int]:
        return {joint.name: i for i, joint in enumerate(self.joints)}


def point(xform: np.ndarray, local: np.ndarray) -> np.ndarray:
    """A point on a body in world coordinates; warp's quaternions are xyzw."""
    p, u, w = xform[:3], xform[3:6], xform[6]
    t = 2 * np.cross(u, local)
    return p + local + w * t + np.cross(u, t)

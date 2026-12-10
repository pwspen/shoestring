"""The arm of hardware/arm.md as numbers, in one place for the simulator, the
tools and any part generators. SI units: metres, kilograms, newtons, radians;
joint ranges are in degrees. Values marked (est) are estimates from the design
notes, not measured or datasheet figures.
"""

import math
from dataclasses import dataclass

INCH, FOOT = 0.0254, 0.3048
G = 9.81


@dataclass(frozen=True)
class Tube:
    outer: float
    wall: float
    length: float
    density: float

    @property
    def mass(self) -> float:
        inner = self.outer - 2 * self.wall
        return math.pi / 4 * (self.outer**2 - inner**2) * self.length * self.density


TUBE = Tube(outer=1.5 * INCH, wall=0.035 * INCH, length=1.5 * FOOT, density=2700)
BRACKET = 0.0264  # tube end to pivot axis inside each sandwich bracket (est)
LINK = TUBE.length + 2 * BRACKET  # 0.51 m axis to axis, both sections
HAND = 0.15  # wrist pitch axis to the fingertips
SHOULDER_HEIGHT = 0.12  # base plate to the lift axis (est)
POST = 0.10  # gravity-balance spring attach radius a and post height b (est)


@dataclass(frozen=True)
class Motor:
    peak: float  # N·m at the output; the servo's stall torque
    continuous: float  # N·m it can hold without overheating
    speed: float  # rad/s, no load (est)


GIM8108 = Motor(peak=22.0, continuous=7.5, speed=20.0)
STS3215 = Motor(peak=2.9, continuous=1.0, speed=6.0)  # 12 V, 1:345
SERIES_STIFFNESS = 6.0  # N·m/rad at the servo horn: stall at ≈ 30° deflection (est)


@dataclass(frozen=True)
class Body:
    """A lump of mass `at` metres along its link from the link's own joint."""

    mass: float
    at: float


@dataclass(frozen=True)
class Link:
    name: str
    end: tuple[float, float, float]  # where the next joint sits, in the link frame
    bodies: tuple[Body, ...]

    @property
    def length(self) -> float:
        return math.hypot(*self.end)

    @property
    def mass(self) -> float:
        return sum(body.mass for body in self.bodies)

    @property
    def com(self) -> float:
        return sum(body.mass * body.at for body in self.bodies) / self.mass


@dataclass(frozen=True)
class Joint:
    name: str  # as the dashboard and limiter know it
    axis: tuple[float, float, float]  # in the parent link's frame
    range: tuple[float, float]  # degrees (the gripper's is shown as 0–100 % open)
    motor: Motor
    ratio: float = 1.0  # actuator turns per joint turn
    series: bool = False  # STS joint behind a series spring, driven by a tendon
    coupled: str | None = None  # this joint's tendon also wraps that joint's axis

    @property
    def centre(self) -> float:
        return math.radians(sum(self.range) / 2)


# Each joint and the link it moves, base to fingertips. Lift and pitch are
# positive upward; the elbow positive folds the forearm toward the ground when
# the upper arm is horizontal, as in tools/gravity_balance.py. All masses (est).
CHAIN: tuple[tuple[Joint, Link], ...] = (
    (
        Joint("shoulder_pan", (0, 0, 1), (-170, 170), GIM8108),
        Link("turret", (0, 0, SHOULDER_HEIGHT), (Body(1.6, 0.06),)),  # 3 GIMs, hub
    ),
    (
        Joint("shoulder_lift", (0, -1, 0), (-60, 120), GIM8108),
        Link(
            "upper_arm",
            (LINK, 0, 0),
            (Body(TUBE.mass, LINK / 2), Body(0.08, 0.0), Body(0.17, LINK)),  # fork
        ),
    ),
    (
        Joint("elbow_flex", (0, 1, 0), (15, 135), GIM8108),
        Link("elbow_hub", (0, 0, 0), (Body(0.10, 0.0),)),  # roll servo, drum ring
    ),
    (
        Joint("forearm_roll", (1, 0, 0), (-90, 90), STS3215, ratio=2, series=True),
        Link(
            "forearm",
            (LINK, 0, 0),
            (Body(TUBE.mass, LINK / 2), Body(0.24, 0.05), Body(0.07, LINK)),  # yoke
        ),
    ),
    (
        Joint("wrist_flex", (0, -1, 0), (-82, 82), STS3215, ratio=2, series=True),
        Link("carrier", (0, 0, 0), (Body(0.05, 0.0),)),
    ),
    (
        Joint(
            "wrist_roll",
            (1, 0, 0),
            (-165, 165),
            STS3215,
            series=True,
            coupled="wrist_flex",
        ),
        Link("hand", (HAND - 0.05, 0, 0), (Body(0.10, HAND / 2),)),
    ),
    (
        Joint("gripper", (0, 0, 1), (0, 60), STS3215, ratio=2, series=True),
        Link("jaw", (0.05, 0, 0), (Body(0.01, 0.025),)),
    ),
)
JOINTS = {joint.name: i for i, (joint, _) in enumerate(CHAIN)}
JAW_OPEN = math.radians(CHAIN[-1][0].range[1])  # jaw angle at 100 % open
REACH = 2 * LINK + HAND


def balance() -> tuple[float, float]:
    """Peak torque k·a·b of the shoulder and elbow springs, N·m.

    The shoulder spring carries the upper arm plus everything beyond the elbow
    as a point mass there; the elbow spring, on the crank the rod keeps parallel
    to the forearm, carries the forearm chain about the elbow (exact at straight
    wrist pitch).
    """
    links = [link for _, link in CHAIN]
    upper, distal = links[1], links[2:]
    shoulder = G * (upper.mass * upper.com + sum(l.mass for l in distal) * LINK)
    elbow, along = 0.0, 0.0
    for link in distal:
        elbow += G * link.mass * (along + link.com)
        along += link.length
    return shoulder, elbow


SHOULDER_SPRING, ELBOW_SPRING = balance()

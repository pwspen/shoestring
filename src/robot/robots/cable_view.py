"""Illustrative six-line routing in the forearm and hand body frames."""

import numpy as np
import rerun as rr

from robot.arm import bowden, routing
from robot.arm.spec import Arm

GOLD = (255, 190, 75)  # Match the bank's exposed strands.
PURPLE = (205, 112, 245)
WRIST = "/model/bodies/forearm/cables"
SAMPLES = 13


class CableView:
    def __init__(self, arm: Arm, dof: dict[str, int]):
        self.flex = dof["wrist_flex"]
        self.deviation = dof["wrist_deviation"]
        self.previous = None
        origin = np.array([arm.links["forearm"].length, 0, 0])
        radius = arm.tendon.line / 2
        self.arm = arm
        if arm.split.enabled:
            from robot.arm.split.wrist import feeds as external

            feeds = [path + origin for path in external(arm)]
        else:
            fan = routing.fan(arm)
            feeds = [
                np.vstack(([-arm.bank.setback, *path[0, 1:]], path + origin))
                for path in fan
            ]
        faces, contacts, axes = bowden.hand_tangents(arm)
        tails = np.stack((faces - arm.tripod.socket * axes, contacts), axis=1)
        self.feeds = rr.LineStrips3D(feeds, colors=[GOLD], radii=radius)
        self.tails = rr.LineStrips3D(tails, colors=[GOLD], radii=radius)
        self.style = rr.LineStrips3D.from_fields(
            colors=[GOLD] * 3 + [PURPLE] * 3,
            radii=[radius] * 3 + [arm.tripod.housing_od / 2] * 3,
        )

        if arm.split.enabled:
            return

        # Sample the resting housing loops once. Extend through the ferrules
        # to meet the fixed strands on both sides.
        housing = bowden.loop(arm, 0, 0, jointed=True).paths(SAMPLES)
        housing[:, 0] = [path[-1] for path in fan[3:]]
        wrist = []
        for path in routing.wrist_lines(arm, 0, 0):
            # Keep both the ball and its stopper after the fixed guide bends.
            indices = np.linspace(0, len(path) - 3, SAMPLES - 2, dtype=int)
            wrist.append(np.vstack((path[indices], path[-2:])))
        rest = np.concatenate((wrist, housing))
        # Split each point into fixed and rotating contributions. Tendons
        # span straight from the last guide to the ball. Sheaths flex smoothly.
        u = np.linspace(0, 1, SAMPLES)
        weights = np.tile(u * u * (3 - 2 * u), (6, 1))
        weights[:3, :-2] = 0
        weights[:3, -2:] = 1
        self.moving = rest * weights[:, :, None]
        self.fixed = origin + rest - self.moving

    def draw(self, state, refresh: bool) -> None:
        if refresh:
            rr.log("/model/bodies/forearm/tendons", self.feeds, static=True)
            rr.log("/model/bodies/hand/tendons", self.tails, static=True)
            rr.log(WRIST, self.style, static=True)
        q = state.joint_q.numpy()
        angles = float(q[self.flex]), float(q[self.deviation])
        if not refresh and angles == self.previous:
            return
        self.previous = angles
        if self.arm.split.enabled:
            origin = np.array([self.arm.links["forearm"].length, 0, 0])
            lines = routing.wrist_lines(self.arm, *angles)
            housing = bowden.loop(self.arm, *angles, jointed=True).paths(SAMPLES)
            points = [(origin + p).astype(np.float32) for p in (*lines, *housing)]
            rr.log(WRIST, rr.LineStrips3D.from_fields(strips=points))
            return
        points = self.fixed + self.moving @ bowden.rotation(*angles).T
        rr.log(WRIST, rr.LineStrips3D.from_fields(strips=points.astype(np.float32)))

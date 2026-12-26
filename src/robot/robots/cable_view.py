"""Illustrative six-line routing in the forearm and hand body frames."""

import numpy as np
import rerun as rr
from scipy.spatial.transform import Rotation

from robot.arm import bowden, routing
from robot.arm.spec import Arm

PURPLE = (205, 112, 245)
WRIST = "/model/bodies/forearm/cables"
SAMPLES = 13


class CableView:
    def __init__(self, arm: Arm, dof: dict[str, int]):
        self.previous_fold = None
        self.arm = arm
        self.elbow = dof["elbow_flex"]
        self.flex = dof["wrist_flex"]
        self.deviation = dof["wrist_deviation"]
        self.previous = None
        origin = np.array([arm.links["forearm"].length, 0, 0])
        radius = arm.tendon.line / 2
        lime = tuple(bytes.fromhex(arm.materials["tendon"].color.lstrip("#")))
        self.bank = dof.get("bank_roll")
        self.roll = dof["forearm_roll"] if arm.split.enabled else None
        if arm.split.enabled:
            from robot.arm.split.wrist import feeds as external
            from robot.arm.split.wrist import leads

            fan = external(arm)
            feeds = list(leads(arm))
            if arm.integrated:
                for line in feeds:
                    line[:3, 0] += arm.trio.bank_shift / 1000
            self.spans = feeds
            self.color = lime
            self.radius = radius
        else:
            fan = routing.fan(arm)
            feeds = [
                np.vstack(([-arm.bank.setback, *path[0, 1:]], path + origin))
                for path in fan
            ]
        faces, contacts, axes = bowden.hand_tangents(arm)
        tails = np.stack(
            (faces - arm.tripod.socket * axes, faces if arm.integrated else contacts),
            axis=1,
        )
        self.feeds = rr.LineStrips3D(feeds, colors=[lime], radii=radius)
        self.tails = rr.LineStrips3D(tails, colors=[lime], radii=radius)
        self.style = rr.LineStrips3D.from_fields(
            colors=[lime] * 3 + [PURPLE] * 3,
            radii=[radius] * 3 + [arm.tripod.housing_od / 2] * 3,
        )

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
            if self.roll is None:
                rr.log("/model/bodies/forearm/tendons", self.feeds, static=True)
            rr.log("/model/bodies/hand/tendons", self.tails, static=True)
            rr.log(WRIST, self.style, static=True)
        q = state.joint_q.numpy()
        if self.arm.integrated and (refresh or self.previous_fold != q[self.elbow]):
            self.previous_fold = float(q[self.elbow])
            self.draw_drive(self.previous_fold, refresh)
        angles = float(q[self.flex]), float(q[self.deviation])
        roll = (
            0
            if self.roll is None
            else float(q[self.roll]) - (0 if self.bank is None else float(q[self.bank]))
        )
        if not refresh and (*angles, roll) == self.previous:
            return
        if self.roll is not None and (
            refresh or self.previous is None or self.previous[-1] != roll
        ):
            undo = Rotation.from_rotvec([-roll, 0, 0])
            lines = [np.vstack((undo.apply(path[:3]), path[3:])) for path in self.spans]
            rr.log(
                "/model/bodies/forearm/tendons",
                rr.LineStrips3D(lines, colors=[self.color], radii=self.radius),
            )
        if not refresh and self.previous is not None and self.previous[:2] == angles:
            self.previous = (*angles, roll)
            return
        self.previous = (*angles, roll)
        points = self.fixed + self.moving @ bowden.rotation(*angles).T
        rr.log(WRIST, rr.LineStrips3D.from_fields(strips=points.astype(np.float32)))

    def draw_drive(self, fold, refresh):
        from robot.arm import integrated

        root = "/model/bodies/upper_arm/"
        if refresh:
            data = integrated.archive()
            rr.log(
                root + "pinion",
                rr.Mesh3D(
                    vertex_positions=data["pinion"] @ integrated.LINK.T,
                    triangle_indices=data["pinion_faces"],
                    albedo_factor=[*data["pinion_color"], 255],
                ),
                static=True,
            )
        rr.log(
            root + "pinion",
            rr.Transform3D(
                quaternion=rr.Quaternion(
                    xyzw=Rotation.from_rotvec([0, 2 * fold, 0]).as_quat()
                )
            ),
        )
        rr.log(
            root + "elbow_cord",
            rr.LineStrips3D(
                [integrated.route(self.arm, np.degrees(fold))],
                colors=[[255, 202, 66]],
                radii=self.arm.trio.rotor_cord / 2000,
            ),
        )

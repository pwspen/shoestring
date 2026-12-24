"""Reuse Split's solids and commands. Points and meshes in metres, pose angles in degrees."""

from dataclasses import dataclass
from functools import cached_property

import numpy as np

from robot.arm import bowden, grasp, mesh, routing, tripod, wide_wrist
from robot.arm.bank.detail import strand
from robot.arm.split import check, layout, pulley, takeoff, wrist
from robot.arm.vision import mounts
from robot.arm.vision.mounts import X


@dataclass(frozen=True)
class Pose:
    pitch: float = 0
    side: float = 0
    roll: float = 0
    lift: float = 0
    fold: float = 0
    opening: float = 0  # fraction from pinch to fully open
    spread: bool = False

    def label(self):
        if self.fold:
            return f"lift {self.lift:g} fold {self.fold:g}°"
        return f"pitch {self.pitch:g} side {self.side:.1f} roll {self.roll:g}° open {self.opening:g}"


def guided(arm, lift, command):
    fold, blend = layout.guide(arm, lift, command)
    return Pose(lift=lift, fold=fold, pitch=arm.split.pitch * blend, opening=1 - blend)


def samples(arm):
    yield Pose()
    yield Pose(opening=1, spread=True)
    for pitch, side in wide_wrist.poses(arm.wide_wrist, 8):
        yield Pose(*np.degrees([pitch, side]), opening=0.5)
    roll = arm.joints[arm.index["forearm_roll"]].range
    for angle in np.linspace(*roll, 9):
        yield Pose(roll=angle, opening=0.5)
    s = arm.split
    for lift in (*s.guided_lifts, s.lift):
        for fold in (0, 45, 90, *np.linspace(s.guide[0], s.command[1], 10), s.guide[1]):
            yield guided(arm, lift, fold)


def point(frame, p):
    at, r = frame
    return at + r.apply(p)


class Study:
    def __init__(self, arm):
        self.arm = arm
        self.v = arm.vision
        self.bodies, self.hinges = tripod.assembly(arm)
        self.drive = grasp.Drive(arm)
        self.digits = [h for h in self.hinges if h.name in grasp.AXES]
        self.hand = ["hand", *(h.child for h in self.digits)]
        thumb = self.fingers(Pose())["thumb"]
        self.pinch = point(thumb, grasp.tip(arm.fingers))
        self.heads = [
            np.array(p.at) - p.size[1] / 2 * X
            for p in self.bodies["forearm"]
            if p.name.startswith("wrist_station0_") and p.name.endswith("_head")
        ]
        self.leads = list(wrist.leads(arm))
        self.follower = {
            "reference_follower",
            "reference_flange",
            *(p.name for p in takeoff.trims(arm)),
        }

    @cached_property
    def solids(self):
        result = {}
        for link, group in self.bodies.items():
            parts = []
            for p in group:
                if p.name.startswith("external_"):
                    continue
                shape = mesh._solid(p)
                # Sandwich new tabs under these heads, extending the screw grip.
                if p.name.startswith(("mount0_", "mount1_", "wrist_station0_")):
                    if p.name.endswith("_head"):
                        shape = shape.translate(self.v.web * X)
                    elif p.name.endswith("_shank"):
                        shape = shape.batch_hull(
                            [shape, shape.translate(self.v.web * X)]
                        )
                parts.append((p.name, shape))
            result[link] = parts
        return result

    def fingers(self, pose):
        angle = pose.opening * self.drive.open
        q = self.drive.pose(angle, angle, self.drive.spread if pose.spread else 0)
        return grasp.transforms(self.digits, q)

    def frames(self, pose):
        f = check.frames(
            self.arm,
            self.hinges,
            pose.lift,
            pose.fold,
            pose.pitch,
            pose.side,
            pose.roll,
        )
        for link, (at, r) in self.fingers(pose).items():
            f[link] = (point(f["hand"], at), f["hand"][1] * r)
        return f

    def placed(self, pose, frames, links):
        shift = pulley.translations(self.arm, *np.radians([pose.pitch, pose.side]))
        shapes = []
        for link in links:
            group = self.solids[link]
            if link == "upper_arm" and pose.fold:
                group = [
                    (k, m.rotate([0, pose.fold, 0]) if k in self.follower else m)
                    for k, m in group
                ]
            if link == "forearm":
                group = [
                    (k, m.translate(shift[k]) if k in shift else m) for k, m in group
                ]
            shapes.extend(check.transform(group, frames[link]))
        return shapes

    def routes(self, pose, frames):
        """Hold bank at zero to stress relative roll; guide and hand follow actual joints."""
        p, d = np.radians([pose.pitch, pose.side])
        arm = self.arm
        paths = []
        for path in self.leads:
            paths.append(
                np.vstack(
                    (
                        point(frames["bank"], path[:3]),
                        point(frames["forearm"], path[3:]),
                    )
                )
            )
        origin = arm.links["forearm"].length * X
        loops = bowden.loop(arm, p, d, jointed=True).paths(33)
        for path in [*routing.wrist_lines(arm, p, d), *loops]:
            paths.append(point(frames["forearm"], path + origin))
        return [
            (
                f"line{i + 1}",
                strand(
                    check.unique(path),
                    (arm.tendon.line if i < 9 else arm.tripod.housing_od) / 2,
                ),
            )
            for i, path in enumerate(paths)
        ]

    def pair(self, distance):
        return [mounts.uvc(self.arm, self.pinch, s, distance) for s in (1, -1)]

    def depth(self, station):
        return mounts.depth(self.arm, self.pinch, station, self.heads)

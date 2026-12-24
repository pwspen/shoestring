"""SO-101 beside the simulated arm. Forward kinematics only, from the leader's
measured pose or the simulated arm's angles when no leader is connected.
See play.md.
"""

# Newton types its arrays Optional; the calls here follow its examples.
# pyright: reportOptionalMemberAccess=false, reportArgumentType=false

import math
import threading
import time
from collections.abc import Callable

import newton
import numpy as np
import rerun as rr

from robot.control.settings import Settings
from robot.overlays import Indicators
from robot.robots import so101
from robot.robots.leader import LeaderTargets
from robot.robots.robot import Robot, point
from robot.stream import STATIC_EVERY, due, label, rgba

ROOT = "/model/so101"
PEDESTAL = 0.12  # m, square


class Twin(so101.Kinematics):
    def __init__(
        self, at: tuple[float, float, float], *, pan_limit: float = math.inf
    ) -> None:
        """Raises OSError if the SO-101's model can't be downloaded."""
        super().__init__()
        self.at = at
        self.pan_limit = pan_limit
        self.bodies = [f"{ROOT}/{label(name)}" for name in self.model.body_label]
        self.physical = [
            i for i, name in enumerate(self.bodies) if not name.endswith("_frame_link")
        ]

    def from_arm(self, angles: dict[str, float], open_: float) -> dict[str, float]:
        """Without a leader, copy the simulated arm as far as the SO-101 can."""
        angles = angles | {"wrist_roll": angles["forearm_roll"]}
        pose = {
            name: sign * angles[name] + offset
            for name, (sign, offset) in so101.LIKE_ARM.items()
        }
        pose["gripper"] = so101.TRIGGER_OPEN * open_ / 100
        # A closely spaced pair may have less room to pan toward one another.
        pose["shoulder_pan"] = min(pose["shoulder_pan"], self.pan_limit)
        for name, (_, low, high) in self.joints.items():
            pose[name] = min(max(pose[name], low), high)
        return pose

    def from_sim(self, robot: Robot, q: np.ndarray) -> dict[str, float]:
        """Map simulated hinge radians and normalized thumb travel to the twin."""
        angles = {j.name: q[i] for i, j in enumerate(robot.joints)}
        thumb = robot.joints[robot.index["thumb"]]
        lo, hi = thumb.range
        opening = (thumb.to_units(angles["thumb"]) - lo) / (hi - lo)
        return self.from_arm(angles, 100 * opening)

    def send(self, *, clear: bool = False) -> None:
        """Where it stands, and its meshes; static, so sent again now and then."""
        if not clear:
            rr.log(ROOT, rr.Transform3D(translation=self.at), static=True)
        m = self.model
        bodies, places = m.shape_body.numpy(), m.shape_transform.numpy()
        scales, colours = m.shape_scale.numpy(), m.shape_color.numpy()
        for i, mesh in enumerate(m.shape_source):
            if not isinstance(mesh, newton.Mesh):
                continue
            path = f"{self.bodies[bodies[i]]}/part{i}"
            if clear:
                # A temporal Clear alone leaves static meshes behind.
                rr.log(path, rr.Mesh3D.cleared(), static=True)
                continue
            vertices = np.asarray(mesh.vertices, dtype=np.float32)
            faces = np.asarray(mesh.indices, dtype=np.int32).reshape(-1, 3)
            place = places[i]
            rr.log(
                path,
                rr.Mesh3D(
                    vertex_positions=vertices,
                    triangle_indices=faces,
                    vertex_normals=mesh.normals,
                    albedo_factor=rgba(colours[i], 1.0),
                ),
                rr.Transform3D(
                    translation=place[:3],
                    quaternion=rr.Quaternion(xyzw=place[3:7]),
                    scale=scales[i],
                ),
                static=True,
            )

    def extent(self, body_q: np.ndarray) -> np.ndarray:
        """Joint locations and the physical handle and trigger, excluding dummy frames."""
        return np.concatenate(
            [
                body_q[self.physical, :3],
                point(body_q[self.wrist], so101.surface(self.wrist)),
                point(body_q[self.trigger], so101.surface(self.trigger)),
            ]
        )

    def draw(self, angles: dict[str, float]) -> np.ndarray:
        """Pose it; its bodies' poses in its own frame."""
        body_q = self.pose(angles)
        for path, xform in zip(self.bodies, body_q):
            rr.log(
                path,
                rr.Transform3D(
                    translation=xform[:3], quaternion=rr.Quaternion(xyzw=xform[3:7])
                ),
            )
        return body_q


class TwinView:
    """One viewer overlay for both plain and playground arm simulations."""

    def __init__(
        self,
        robot: Robot,
        at: tuple[float, float, float],
        floor: float | None,
        targets: Callable[[float], dict[str, float]],
        *,
        pan_limit: float = math.inf,
    ) -> None:
        self.robot, self.at, self.floor = robot, at, floor
        self.pan_limit = pan_limit
        self.leader = targets if isinstance(targets, LeaderTargets) else None
        self.enabled = floor is not None
        self.handle = Indicators(ROOT, handle=True)
        self.twin: Twin | None = None
        self.download: threading.Thread | None = None
        self._failed = False
        self._sent = self._drawn = -math.inf

    def configure(self, settings: Settings) -> None:
        self.handle.configure(settings)
        if settings.leader_arm is not None:
            self.enabled = settings.leader_arm

    def _fetch(self) -> None:
        # Only network and disk work here. Newton stays on the simulation thread.
        try:
            so101.fetch()
        except OSError as error:
            self._failed = True
            print(f"No SO-101 to show for scale: {error}")

    def _send(self, *, clear: bool = False) -> None:
        assert self.twin
        self.twin.send(clear=clear)
        if self.floor is not None:
            height = self.at[2] - self.floor
            pedestal = (
                rr.Boxes3D.cleared()
                if clear
                else rr.Boxes3D(
                    centers=[[0, 0, -height / 2]],
                    sizes=[[PEDESTAL, PEDESTAL, height]],
                    colors=[[89, 89, 102]],
                    fill_mode=rr.components.FillMode.Solid,
                )
            )
            rr.log(f"{ROOT}/pedestal", pedestal, static=True)

    def prepare(self) -> None:
        """Start the download on demand, without stalling a read."""
        self.download = threading.Thread(target=self._fetch, daemon=True)
        self.download.start()

    def frame(self, t: float, q: np.ndarray) -> None:
        if not self.enabled:
            if self._sent != -math.inf:
                self._send(clear=True)
                rr.log(ROOT, rr.Clear.recursive())
                self._sent = self._drawn = -math.inf
                self.handle = Indicators(ROOT, handle=True)
            if self._failed:
                self.download = None  # retry on the next enable
                self._failed = False
            return
        if self.twin is None:
            if self.download is None:
                self.prepare()
                return
            if self.download.is_alive() or self._failed:
                return
            try:
                self.twin = Twin(self.at, pan_limit=self.pan_limit)
            except OSError as error:
                self._failed = True
                print(f"Cannot load the SO-101 model: {error}")
                return
        now = time.perf_counter()
        if not due(self._drawn, now):
            return
        self._drawn = now
        if now - self._sent >= STATIC_EVERY:
            self._send()
            self._sent = now
        twin = self.twin
        if self.leader:
            pose = self.leader.pose
        else:
            pose = twin.from_sim(self.robot, q)
        posed = twin.draw(pose)
        self.handle.trail.add(t, posed[twin.handle, :3].copy())
        cartesian = self.leader.cartesian if self.leader else None
        self.handle.draw(
            t,
            twin.axis,
            twin.extent(posed) if self.handle.reach_line else None,
            cartesian.clearance if cartesian else None,
        )

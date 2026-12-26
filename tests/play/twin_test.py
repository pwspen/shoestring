# pyright: reportOptionalMemberAccess=false, reportArgumentType=false
import math
import unittest
from unittest import mock

import newton
import numpy as np
import rerun as rr
from scipy.spatial.transform import Rotation

from robot.control.settings import Settings
from robot.play.playground import Playground
from robot.play.twin import ROOT, Twin, TwinView
from robot.robots import arm, leader, so101


def turn(xyzw: np.ndarray, v: np.ndarray) -> np.ndarray:
    u, w = xyzw[:3], xyzw[3]
    t = 2 * np.cross(u, v)
    return v + w * t + np.cross(u, t)


def unit(v: np.ndarray) -> np.ndarray:
    return v / np.linalg.norm(v)


def degrees(a: np.ndarray, b: np.ndarray) -> float:
    """The angle between two directions."""
    return math.degrees(math.acos(max(-1.0, min(1.0, float(unit(a) @ unit(b))))))


class DownloadTest(unittest.TestCase):
    def test_offline_retry_only_when_reenabled(self):
        view = TwinView(arm.ROBOT, arm.TWIN_BASE, None, lambda t: {})
        q = np.zeros(len(arm.ROBOT.joints))
        with (
            mock.patch.object(so101, "fetch", side_effect=OSError("offline")) as fetch,
            mock.patch("builtins.print"),
        ):
            view.configure(Settings(60, 95, None, leader_arm=True))
            view.frame(0, q)
            view.download.join()
            view.frame(1, q)
            fetch.assert_called_once()
            view.configure(Settings(60, 95, None, leader_arm=False))
            view.frame(2, q)
            view.configure(Settings(60, 95, None, leader_arm=True))
            view.frame(3, q)
            view.download.join()
            self.assertEqual(fetch.call_count, 2)


class TwinTest(unittest.TestCase):
    def setUp(self) -> None:
        try:
            self.twin = Twin((0.0, 0.0, 0.0))
        except OSError as error:
            self.skipTest(f"no SO-101 model: {error}")
        self.arm = arm.model(0.0, False, "cpu")
        self.arm_state = self.arm.state()

    def arm_pose(self, angles: dict[str, float]) -> list[np.ndarray]:
        """The arm's upper arm, forearm and hand directions and its jaw's
        hinge axis, from its bodies' frames."""
        q = self.arm_state.joint_q.numpy()
        for i, joint in enumerate(arm.ROBOT.joints):
            q[i] = angles[joint.name]
        self.arm_state.joint_q.assign(q)
        s = self.arm_state
        newton.eval_fk(self.arm, s.joint_q, s.joint_qd, s)
        body_q = s.body_q.numpy()
        names = [label.split("/")[-1] for label in self.arm.body_label]
        x, z = np.array([1.0, 0, 0]), np.array([0, 0, 1.0])
        frame = {name: body_q[names.index(name), 3:] for name in names}
        return [
            turn(frame["upper_arm"], x),
            turn(frame["forearm"], x),
            turn(frame["hand"], x),
            turn(frame["hand"], z),
        ]

    def twin_pose(self, body_q: np.ndarray) -> list[np.ndarray]:
        """The same from the SO-101: joint to joint along its bent links, the
        hand along its roll axis, the jaw's hinge axis; turned like the arm."""
        m = self.twin.model
        names = [label.split("/")[-1] for label in m.joint_label]
        child, x_c = m.joint_child.numpy(), m.joint_X_c.numpy()
        axes, dofs = m.joint_axis.numpy(), m.joint_qd_start.numpy()

        def anchor(name: str) -> np.ndarray:
            j = names.index(name)
            xform = body_q[child[j]]
            return xform[:3] + turn(xform[3:], x_c[j][:3])

        def axis(name: str) -> np.ndarray:
            j = names.index(name)
            return turn(body_q[child[j]][3:], turn(x_c[j][3:], axes[dofs[j]]))

        return [
            anchor("elbow_flex") - anchor("shoulder_lift"),
            anchor("wrist_flex") - anchor("elbow_flex"),
            -axis("wrist_roll"),  # the URDF's roll axis points back up the arm
            axis("gripper"),
        ]

    def test_bent_and_rolled_hand_matches_the_leader(self):
        for flex, roll in [(35, 40), (-25, 25), (20, -35)]:
            pose = dict.fromkeys((*so101.LIKE_ARM, "gripper"), 0.0)
            pose["wrist_roll"] = so101.LIKE_ARM["wrist_roll"][1] - math.radians(roll)
            pose["wrist_flex"] = -so101.LOWER - math.radians(flex)
            goals = leader.arm_targets(arm.ROBOT, pose, orientation=True)
            angles = {
                j.name: j.to_angle(goals[j.name + ".pos"]) for j in arm.ROBOT.joints
            }
            actual = self.arm_pose(angles)
            expected = self.twin_pose(self.twin.pose(pose))
            if arm.ARM.integrated:
                # Compare the reachable orientation with forearm roll parked.
                self.assertEqual(angles["forearm_roll"], 0)
                undo = Rotation.from_rotvec(-leader.wrist.solve(pose)[0] * actual[1])
                expected[2:] = undo.apply(expected[2:])
            for axis in (2, 3):  # hand direction and hinge axis
                self.assertLess(degrees(actual[axis], expected[axis]), 0.1)

    def test_holds_the_arms_shape(self) -> None:
        random = np.random.default_rng(0)
        checked = 0
        while checked < 20:
            angles = {
                j.name: j.to_angle(random.uniform(*j.range)) for j in arm.ROBOT.joints
            }
            angles["forearm_roll"] = angles["wrist_deviation"] = 0.0
            angles["wrist_roll"] = 0.0
            raw = {
                name: sign * angles[name] + offset
                for name, (sign, offset) in so101.LIKE_ARM.items()
            }
            if any(
                not low <= raw[name] <= high
                for name, (_, low, high) in self.twin.joints.items()
                if name in raw
            ):
                continue  # past the SO-101's limits: it stops short instead
            fold = angles["shoulder_lift"] - angles["elbow_flex"]
            if angles["elbow_flex"] > math.radians(arm.ARM.stops.hand_guide[0]):
                continue  # the arm guides the hand down on deep folds
            if fold < math.radians(arm.CUSHIONS[3].commands[0]):
                continue  # past the crank stop: the arm stops folding instead
            pose = self.twin.from_arm(angles, 50.0)
            goals = leader.arm_targets(arm.ROBOT, pose)
            for joint in arm.ROBOT.joints:
                if joint.name in so101.LIKE_ARM:
                    self.assertAlmostEqual(
                        joint.to_angle(goals[f"{joint.name}.pos"]), angles[joint.name]
                    )
            body_q = self.twin.pose(pose)
            for name, a, b in zip(
                ("upper arm", "forearm", "hand", "jaw hinge"),
                self.arm_pose(angles),
                self.twin_pose(body_q),
            ):
                self.assertLess(degrees(a, b), 0.5, f"{name} at {angles}")
            checked += 1

    def test_stops_at_its_own_limits(self) -> None:
        angles = {j.name: j.to_angle(j.centre) for j in arm.ROBOT.joints}
        angles["shoulder_lift"] = math.radians(-60)  # below where the SO-101 goes
        self.twin.pose(self.twin.from_arm(angles, 100.0))
        q = self.twin.state.joint_q.numpy()
        at, _, high = self.twin.joints["shoulder_lift"]
        self.assertAlmostEqual(float(q[at]), float(high), places=5)
        at, _, _ = self.twin.joints["gripper"]
        open_ = so101.TRIGGER_OPEN
        self.assertAlmostEqual(float(q[at]), open_, places=5)

    def test_logs_its_meshes_once_and_a_pose_per_body(self) -> None:
        angles = {j.name: j.to_angle(j.centre) for j in arm.ROBOT.joints}
        with mock.patch("robot.play.twin.rr.log") as log:
            self.twin.send()
            sent = [call for call in log.call_args_list if call.kwargs.get("static")]
            self.twin.draw(self.twin.from_arm(angles, 50.0))
        m = self.twin.model
        self.assertEqual(sent[0].args[0], ROOT)
        self.assertEqual(len(sent), 1 + m.shape_count)  # placed, then its meshes
        posed = log.call_args_list[len(sent) :]
        self.assertEqual(len(posed), m.body_count)
        self.assertTrue(all(call.args[0].startswith(ROOT + "/") for call in posed))

    def test_live_visibility_and_resends_with_and_without_play(self) -> None:
        for play in (None, Playground(arm.ROBOT)):
            with self.subTest(play=bool(play)):
                self.check_visibility(play)

    def check_visibility(self, play: Playground | None) -> None:
        bus = arm.ArmSim(arm.ROBOT, solver="kinematic", viewer=mock.Mock(), play=play)
        goal = {f"{j.name}.pos": j.centre for j in arm.ROBOT.joints}
        bus.send(
            goal
            | {
                "shoulder_pan.pos": 30,
                "shoulder_lift.pos": 0,
                "elbow_flex.pos": 15,
                "wrist_flex.pos": 15,
            }
        )

        def draw(enabled: bool, now: float, **changes):
            bus.configure_overlays(
                Settings(60, 95, None, leader_arm=enabled, **changes)
            )
            with (
                mock.patch("robot.play.twin.time.perf_counter", return_value=now),
                mock.patch("robot.play.twin.rr.log") as log,
            ):
                bus.read()
            return {c.args[0]: c.args[1] for c in log.call_args_list}

        if not play:
            draw(False, 0)
            self.assertIsNone(bus.leader_view.download)
        draw(True, 1)
        bus.leader_view.download.join()
        shown = draw(True, 2, tip_trail=True, reach_line=True)
        base = shown[ROOT]
        self.assertEqual(base.translation.as_arrow_array().to_pylist(), [[0, -0.25, 0]])
        self.assertIsNone(base.quaternion)
        self.assertEqual(f"{ROOT}/pedestal" in shown, bool(play))
        readout = f"{ROOT}/readout"
        distance, speed = shown[readout].labels.as_arrow_array().to_pylist()
        self.assertTrue(speed.startswith("handle\n"))
        line = shown[f"{ROOT}/reach"].strips.as_arrow_array().to_pylist()[0]
        length = np.linalg.norm(np.subtract(line[1], line[0]))
        self.assertTrue(0.3 < length < 0.5)
        self.assertEqual(line[1][:2], line[2][:2])
        self.assertEqual(
            distance, f"reach {length:.2f}m\nheight {line[2][2] - line[0][2]:.2f}m"
        )
        meshes = {p for p in shown if p.startswith(ROOT) and "/part" in p}
        self.assertEqual(len(meshes), self.twin.model.shape_count)
        reach = draw(True, 3, reach_line=True)
        self.assertEqual(reach[readout].labels.as_arrow_array().to_pylist(), [distance])
        off = draw(True, 4)
        self.assertIsInstance(off[f"{ROOT}/reach"], rr.Clear)
        self.assertIsInstance(off[readout], rr.Clear)
        self.assertTrue(meshes <= draw(True, 15, reach_line=True).keys())
        hidden = draw(False, 16, reach_line=True)
        self.assertIsInstance(hidden[ROOT], rr.Clear)
        primary = "/model/play" if play else "/model/overlays"
        self.assertIn(f"{primary}/reach", hidden)
        for path in meshes:
            self.assertEqual(len(hidden[path].vertex_positions.as_arrow_array()), 0)
        if play:
            self.assertEqual(
                len(hidden[f"{ROOT}/pedestal"].half_sizes.as_arrow_array()), 0
            )
        self.assertFalse(any(p.startswith(ROOT) for p in draw(False, 30)))
        again = draw(True, 31, reach_line=True)
        self.assertIn(f"{ROOT}/reach", again)
        for path in meshes:
            self.assertGreater(len(again[path].vertex_positions.as_arrow_array()), 0)

    def test_trigger_moves_independently_of_handle_and_desk_contact(self) -> None:
        twin = self.twin
        pose = dict.fromkeys(twin.joints, 0.0)
        handle, surface = twin.grip(pose)
        bodies = twin.pose(pose).copy()
        frame = twin.bodies.index(f"{ROOT}/handle_frame_link")
        np.testing.assert_allclose(handle, bodies[frame, :3] - twin.axis)
        self.assertAlmostEqual(twin.joints["gripper"][2], math.pi / 4, places=6)
        pose["gripper"] = so101.TRIGGER_OPEN
        opened, contact = twin.grip(pose)
        np.testing.assert_allclose(opened, handle)
        np.testing.assert_allclose(contact, surface)
        trigger = twin.bodies.index(f"{ROOT}/trigger_link")
        self.assertFalse(np.allclose(bodies[trigger], twin.pose(pose)[trigger]))


if __name__ == "__main__":
    unittest.main()

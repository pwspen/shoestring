# pyright: reportOptionalMemberAccess=false
import unittest
from unittest import mock

import numpy as np
import rerun as rr

from robot.control.settings import Settings
from robot.overlays import BLUE, TIP_DROP
from robot.play.games import RADIUS
from robot.play.playground import SPACING, Playground
from robot.robots import arm
from robot.robots.arm import ArmSim

CENTRE = {f"{j.name}.pos": j.centre for j in arm.ROBOT.joints}
# The forearm low over the table, sweeping through a tower as it pans.
LOW = dict(
    CENTRE,
    **{"shoulder_lift.pos": 10.0, "elbow_flex.pos": 60.0, "wrist_flex.pos": 30.0},
)


def bus(solver: str, seed: int = 1) -> ArmSim:
    play = Playground(arm.ROBOT, seed=seed)
    return ArmSim(arm.ROBOT, targets=lambda t: CENTRE, solver=solver, play=play)


def run(sim: ArmSim, goal: dict[str, float], seconds: float) -> None:
    sim.send(goal)
    for _ in range(int(seconds / sim.dt)):
        sim.step()
    assert sim.play
    sim.play.update(sim.time, sim.state.body_q.numpy(), sim.state.joint_q.numpy())


class PlaygroundTest(unittest.TestCase):
    def test_refuses_a_robot_without_one(self) -> None:
        from robot.robots import so100

        with self.assertRaises(ValueError):
            Playground(so100.ROBOT)

    def test_targets_are_clear_spaced_and_in_reach(self) -> None:
        sim = bus("kinematic")
        play = sim.play
        assert play and play.targets
        last = play.targets.at
        for _ in range(10):
            at = play.sample(last)
            self.assertTrue(play.scene.clear(at), at)
            self.assertGreaterEqual(np.linalg.norm(at - last), SPACING)
            self.assertLess(
                np.linalg.norm(at - [0, 0, arm.ARM.arm.shoulder_height]), 1.3
            )
            last = at

    def test_touching_a_target_scores_it(self) -> None:
        sim = bus("kinematic")
        play = sim.play
        assert play and play.targets
        body_q, q = sim.state.body_q.numpy(), sim.state.joint_q.numpy()
        play.update(0.0, body_q, q)
        self.assertEqual(play.scalars()["play/targets"], 0)
        # Bring the target to the fingertip rather than the arm to the target.
        play.targets.at = play.tip_at(body_q) + [RADIUS / 2, 0, 0]
        play.update(1.5, body_q, q)
        self.assertEqual(play.scalars()["play/targets"], 1)
        self.assertEqual(play.scalars()["play/seconds"], 1.5)
        self.assertEqual(play.notes, ["Target 1 in 1.5 s"])

    def test_live_overlays_and_fade(self) -> None:
        sim = bus("kinematic")
        play = sim.play
        assert play
        body_q, q = sim.state.body_q.numpy(), sim.state.joint_q.numpy()
        for t, x in [(0, 0), (0.25, 0.5), (0.75, 0.75)]:
            moved = body_q.copy()
            moved[play.tip, 0] += x
            play.update(t, moved, q)

        def draw(**changes):
            play.configure(Settings(60, 95, None, **changes))
            with (
                mock.patch("robot.play.playground.due", return_value=True),
                mock.patch("robot.play.playground.rr.log") as log,
            ):
                play.draw()
            return {c.args[0]: c.args[1] for c in log.call_args_list}

        hidden = draw()
        self.assertFalse(
            any(p.endswith(("/trail", "/speed", "/reach")) for p in hidden)
        )
        self.assertAlmostEqual(play.scalars()["play/fastest"], 2.0, places=4)
        shown = draw(tip_trail=True)
        self.assertNotIn("/model/play/reach", shown)
        colors = shown["/model/play/trail"].colors.as_arrow_array().to_pylist()
        self.assertEqual(
            colors, [int.from_bytes(bytes((*BLUE, a))) for a in (128, 255)]
        )
        shorter = draw(tip_trail=True, fade_time=0.5)
        self.assertAlmostEqual(play.scalars()["play/fastest"], 0.5, places=4)
        self.assertEqual(len(shorter["/model/play/trail"].strips.as_arrow_array()), 1)
        self.assertEqual(
            shorter["/model/play/speed"].labels.as_arrow_array().to_pylist(),
            ["tip\n0.50 m/s\nmax 0.50 m/s"],
        )
        reach = draw(reach_line=True)
        self.assertIsInstance(reach["/model/play/trail"], rr.Clear)
        self.assertIsInstance(reach["/model/play/speed"], rr.Clear)
        self.assertIn("/model/play/reach/length", reach)
        play.clearance = 0.024
        cleared = draw()
        self.assertIsInstance(cleared["/model/play/reach"], rr.Clear)
        self.assertEqual(
            cleared["/model/play/speed"].labels.as_arrow_array().to_pylist(),
            ["clearance 24 mm"],
        )
        if play.twin:
            self.assertIsInstance(reach["/model/so101/speed"], rr.Clear)
            self.assertIsInstance(cleared["/model/so101/reach"], rr.Clear)

    def test_shows_the_fingertips_speed_under_the_base(self) -> None:
        sim = bus("kinematic")
        play = sim.play
        assert play
        body_q, q = sim.state.body_q.numpy(), sim.state.joint_q.numpy()
        play.update(0.0, body_q, q)
        play.configure(Settings(60, 95, None, tip_trail=True))
        moved = body_q.copy()
        moved[play.tip, 0] += 0.2  # 0.2 m in 0.1 s
        play.update(0.1, moved, q)
        self.assertAlmostEqual(play.scalars()["play/speed"], 2.0, places=4)
        self.assertAlmostEqual(play.scalars()["play/fastest"], 2.0, places=4)
        with mock.patch("robot.play.playground.rr.log") as log:
            play.draw()
        speed = next(
            c.args[1] for c in log.call_args_list if c.args[0] == "/model/play/speed"
        )
        self.assertEqual(
            speed.labels.as_arrow_array().to_pylist(),
            ["tip\n2.00 m/s\nmax 2.00 m/s"],
        )
        # Still, under the base below the reach, wherever the tip goes.
        at = speed.positions.as_arrow_array().to_pylist()
        np.testing.assert_allclose(at, [[0.0, 0.0, -TIP_DROP]])

    def test_draws_into_the_frame(self) -> None:
        sim = bus("kinematic")
        play = sim.play
        assert play
        play.configure(Settings(60, 95, None, tip_trail=True, reach_line=True))
        play.notes = ["hello"]
        body_q, q = sim.state.body_q.numpy(), sim.state.joint_q.numpy()
        play.update(0.0, body_q, q)
        play.update(0.1, body_q, q)
        with (
            mock.patch("robot.play.playground.rr.log") as log,
            mock.patch("robot.play.playground.time.perf_counter", return_value=1.0),
        ):
            play.draw()
            play.draw()  # too soon: only the notes would go
        paths = [call.args[0] for call in log.call_args_list]
        self.assertEqual(
            [path for path in paths if not path.startswith("/model/so101")],
            [
                "events",
                "/model/play/reach",
                "/model/play/reach/length",
                "/model/play/trail",
                "/model/play/speed",
                "/model/play/target",
            ],
        )
        self.assertEqual(play.notes, [])
        if play.twin:  # placed, its meshes, a pose per body, its reach and speed
            twin = play.twin.model
            drawn = [path for path in paths if path.startswith("/model/so101")]
            self.assertEqual(drawn[0], "/model/so101")
            self.assertEqual(len(drawn), 1 + twin.shape_count + twin.body_count + 3)
            self.assertEqual(
                drawn[-3:],
                [
                    "/model/so101/reach",
                    "/model/so101/reach/length",
                    "/model/so101/speed",
                ],
            )

    def test_each_arm_shows_how_far_it_reaches(self) -> None:
        sim = bus("kinematic")
        play = sim.play
        assert play
        play.configure(Settings(60, 95, None, reach_line=True))
        # Both stretched straight out level, the big arm turned 30 degrees.
        out = dict(
            CENTRE,
            **{
                "shoulder_pan.pos": 30.0,
                "shoulder_lift.pos": 0.0,
                "elbow_flex.pos": 15.0,  # as straight as it goes
                "wrist_flex.pos": 15.0,
            },
        )

        def draw(opening: float):
            sim.send(out | {"gripper.pos": opening})
            sim.read()
            with (
                mock.patch("robot.play.playground.due", return_value=True),
                mock.patch("robot.play.playground.rr.log") as log,
            ):
                play.draw()
            return {c.args[0]: c.args[1] for c in log.call_args_list}

        def shown(path: str) -> tuple[np.ndarray, float]:
            strip = logged[path].strips.as_arrow_array().to_pylist()[0]
            text = logged[f"{path}/length"].labels.as_arrow_array().to_pylist()[0]
            return np.array(strip), float(text.split("\n")[-1].removesuffix("m"))

        logged = draw(0.0)
        line, length = shown("/model/play/reach")
        tip = play.tip_at(sim.state.body_q.numpy())
        self.assertAlmostEqual(length, float(np.hypot(*tip[:2])), places=2)
        self.assertGreater(length, 1.0)
        np.testing.assert_allclose(line[:, 2], 0.0)  # level with the base
        heading = np.degrees(np.arctan2(line[1, 1], line[1, 0]))
        self.assertAlmostEqual(heading, 30.0, delta=1.0)
        # Both tips swing off the centreline and retract slightly.
        logged = draw(100.0)
        opened, _ = shown("/model/play/reach")
        self.assertLess(np.linalg.norm(opened[1]), np.linalg.norm(line[1]))
        self.assertAlmostEqual(
            np.linalg.norm(opened[1]),
            np.linalg.norm(play.tip_at(play.body_q)[:2]),
            places=5,
        )
        if play.twin:
            _, small = shown("/model/so101/reach")
            self.assertTrue(0.3 < small < 0.5, small)  # an SO-101's reach

    def test_props_stay_put_without_dynamics(self) -> None:
        sim = bus("kinematic")
        before = sim.state.body_q.numpy()
        sim.send(LOW)
        sim.read()
        after = sim.state.body_q.numpy()
        np.testing.assert_allclose(
            after[sim.play.scene.blocks], before[sim.play.scene.blocks]
        )
        self.assertIsNone(sim.pipeline)

    def test_sweeping_through_a_tower_knocks_it_off_the_table(self) -> None:
        # LOX, the arm's default, with Kamino's hard contacts.
        sim = bus("lox")
        run(sim, dict(LOW, **{"shoulder_pan.pos": -5.0}), 1.0)
        play = sim.play
        assert play
        self.assertEqual(play.knocked, 0)  # between the towers
        run(sim, dict(LOW, **{"shoulder_pan.pos": 45.0}), 1.5)
        self.assertGreater(play.knocked, 0)
        self.assertIn("blocks off the table", play.notes[-1])
        self.assertFalse(np.isnan(sim.state.body_q.numpy()).any())


if __name__ == "__main__":
    unittest.main()

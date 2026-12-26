# pyright: reportOptionalMemberAccess=false
import unittest
from unittest import mock

import numpy as np
import rerun as rr

from robot.control.settings import Settings
from robot.overlays import BLUE, LIME
from robot.play.games import RADIUS
from robot.play.playground import SPACING, Playground
from robot.robots import arm
from robot.robots.arm import ArmSim
from robot.robots.robot import point

CENTRE = {f"{j.name}.pos": j.centre for j in arm.ROBOT.joints}
# With the raised pan base, sweep the wrist through the upper two blocks.
# Lift minus fold keeps the forearm pitched down at 56°.
LOW = dict(
    CENTRE,
    **{"shoulder_lift.pos": -5.0, "elbow_flex.pos": 51.0, "wrist_flex.pos": 30.0},
)


def bus(solver: str, seed: int = 1) -> ArmSim:
    play = Playground(arm.ROBOT, seed=seed)
    return ArmSim(arm.ROBOT, targets=lambda t: CENTRE, solver=solver, play=play)


def run(sim: ArmSim, goal: dict[str, float], seconds: float) -> None:
    sim.send(goal)
    for _ in range(int(seconds / sim.dt)):
        sim.step()
    assert sim.play
    sim.play.update(sim.time, sim.state.body_q.numpy())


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
        body_q = sim.state.body_q.numpy()
        play.update(0.0, body_q)
        self.assertEqual(play.scalars()["play/targets"], 0)
        # Bring the target to the fingertip rather than the arm to the target.
        play.targets.at = play.tip_at(body_q) + [RADIUS / 2, 0, 0]
        play.update(1.5, body_q)
        self.assertEqual(play.scalars()["play/targets"], 1)
        self.assertEqual(play.scalars()["play/seconds"], 1.5)
        self.assertEqual(play.notes, ["Target 1 in 1.5 s"])

    def test_live_overlays_and_fade(self) -> None:
        sim = bus("kinematic")
        play = sim.play
        assert play
        body_q = sim.state.body_q.numpy()
        for t, x in [(0, 0), (0.25, 0.5), (0.75, 0.75)]:
            moved = body_q.copy()
            moved[play.tip, 0] += x
            play.update(t, moved)

        def draw(**changes):
            sim.configure_overlays(Settings(60, 95, None, **changes))
            with (
                mock.patch("robot.play.playground.due", return_value=True),
                mock.patch("robot.play.playground.rr.log") as log,
            ):
                play.draw()
            return {c.args[0]: c.args[1] for c in log.call_args_list}

        hidden = draw()
        self.assertFalse(
            any(p.endswith(("/trail", "/readout", "/reach")) for p in hidden)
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
            shorter["/model/play/readout"].labels.as_arrow_array().to_pylist(),
            ["tip\n0.50 m/s\nmax 0.50 m/s"],
        )
        reach = draw(reach_line=True)
        self.assertIsInstance(reach["/model/play/trail"], rr.Clear)
        path = "/model/play/readout"
        distance = reach[path].labels.as_arrow_array().to_pylist()[0]
        self.assertRegex(distance, r"^reach \d+\.\d{2}m\nheight -?\d+\.\d{2}m$")
        play.clearance = 0.024
        both = draw(reach_line=True, tip_trail=True, fade_time=0.5)
        self.assertEqual(
            both[path].labels.as_arrow_array().to_pylist(),
            [distance, "tip\n0.50 m/s\nmax 0.50 m/s\nclearance 24 mm"],
        )
        cleared = draw()
        self.assertIsInstance(cleared["/model/play/reach"], rr.Clear)
        self.assertEqual(
            cleared[path].labels.as_arrow_array().to_pylist(),
            ["clearance 24 mm"],
        )
        green, blue = [int.from_bytes(bytes((*rgb, 255))) for rgb in (LIME, BLUE)]
        for frame, colors in (
            (shorter, [blue]),
            (reach, [green]),
            (both, [green, blue]),
            (cleared, [blue]),
        ):
            self.assertEqual(frame[path].colors.as_arrow_array().to_pylist(), colors)
        np.testing.assert_allclose(
            both[path].positions.as_arrow_array().to_pylist(),
            [[0, 0, -0.05], [0, 0, -0.17]],
        )
        for frame in (shorter, reach, cleared):
            np.testing.assert_allclose(
                frame[path].positions.as_arrow_array().to_pylist(), [[0, 0, -0.05]]
            )
        play.clearance = None
        self.assertIsInstance(draw()[path], rr.Clear)

    def test_shows_the_fingertips_speed_under_the_base(self) -> None:
        sim = bus("kinematic")
        play = sim.play
        assert play
        body_q = sim.state.body_q.numpy()
        play.update(0.0, body_q)
        sim.configure_overlays(Settings(60, 95, None, tip_trail=True))
        moved = body_q.copy()
        moved[play.tip, 0] += 0.2  # 0.2 m in 0.1 s
        play.update(0.1, moved)
        self.assertAlmostEqual(play.scalars()["play/speed"], 2.0, places=4)
        self.assertAlmostEqual(play.scalars()["play/fastest"], 2.0, places=4)
        with mock.patch("robot.play.playground.rr.log") as log:
            play.draw()
        speed = next(
            c.args[1] for c in log.call_args_list if c.args[0] == "/model/play/readout"
        )
        self.assertEqual(
            speed.labels.as_arrow_array().to_pylist(),
            ["tip\n2.00 m/s\nmax 2.00 m/s"],
        )
        # Still, just under the base, wherever the tip goes.
        at = speed.positions.as_arrow_array().to_pylist()
        np.testing.assert_allclose(at, [[0.0, 0.0, -0.05]])

    def test_draws_into_the_frame(self) -> None:
        sim = bus("kinematic")
        play = sim.play
        assert play
        sim.configure_overlays(Settings(60, 95, None, tip_trail=True, reach_line=True))
        play.notes = ["hello"]
        body_q = sim.state.body_q.numpy()
        play.update(0.0, body_q)
        play.update(0.1, body_q)
        with (
            mock.patch("robot.play.playground.rr.log") as log,
            mock.patch("robot.play.playground.time.perf_counter", return_value=1.0),
        ):
            play.draw()
            play.draw()  # too soon: only the notes would go
        paths = [call.args[0] for call in log.call_args_list]
        self.assertEqual(
            paths,
            [
                "events",
                "/model/play/reach",
                "/model/play/trail",
                "/model/play/readout",
                "/model/play/target",
            ],
        )
        self.assertEqual(play.notes, [])

    def test_arm_shows_how_far_it_reaches(self) -> None:
        sim = bus("kinematic")
        play = sim.play
        assert play
        sim.configure_overlays(Settings(60, 95, None, reach_line=True))
        # Arm stretched straight out level, the big arm turned 30 degrees.
        out = dict(
            CENTRE,
            **{
                "shoulder_pan.pos": 30.0,
                "shoulder_lift.pos": 0.0,
                "elbow_flex.pos": 17.0,
                "wrist_flex.pos": 15.0,
            },
        )

        def draw(opening: float):
            sim.send(out | {"thumb.pos": opening, "pair.pos": 50})
            sim.read()
            with (
                mock.patch("robot.play.playground.due", return_value=True),
                mock.patch("robot.play.playground.rr.log") as log,
            ):
                play.draw()
            return {c.args[0]: c.args[1] for c in log.call_args_list}

        def shown() -> tuple[np.ndarray, float]:
            strip = logged["/model/play/reach"].strips.as_arrow_array().to_pylist()[0]
            text = logged["/model/play/readout"].labels.as_arrow_array().to_pylist()[0]
            return np.array(strip), float(text.split()[1].removesuffix("m"))

        logged = draw(np.degrees(arm.ARM.ribbed.pinch) if arm.ARM.integrated else 0.0)
        line, length = shown()
        tip = play.tip_at(sim.state.body_q.numpy())
        self.assertAlmostEqual(length, float(np.hypot(*tip[:2])), places=2)
        self.assertGreater(length, 0.9 * arm.ARM.reach)
        np.testing.assert_allclose(line[:2, 2], 0.0)  # level with the base
        np.testing.assert_allclose(line[2], tip, atol=1e-6)
        heading = np.degrees(np.arctan2(line[1, 1], line[1, 0]))
        self.assertAlmostEqual(heading, 30.0, delta=1.0)
        # The tips swing off the centreline and retract slightly.
        logged = draw(50.0)
        opened, _ = shown()
        self.assertLess(np.linalg.norm(opened[1]), np.linalg.norm(line[1]))
        self.assertAlmostEqual(
            np.linalg.norm(opened[1]),
            max(
                np.linalg.norm(p[:2])
                for p in [
                    play.tip_at(play.body_q),
                    *(point(play.body_q[i], at) for i, at in play.overlays.others),
                ]
            ),
            places=5,
        )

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

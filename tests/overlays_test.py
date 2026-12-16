import unittest

import numpy as np

from robot.overlays import Trail, reach

ORIGIN = np.zeros(3)


class TrailTest(unittest.TestCase):
    def test_keeps_the_last_seconds_fading_with_age(self) -> None:
        trail = Trail(seconds=1.0)
        for i in range(30):  # every 1/8 s, exact in binary
            trail.add(i / 8, np.array([i / 8, 0.0, 0.0]))
        steps, fade = trail.segments(29 / 8)
        self.assertEqual(len(steps), 8)
        np.testing.assert_allclose(steps[-1], [[28 / 8, 0, 0], [29 / 8, 0, 0]])
        self.assertEqual(fade, sorted(fade))  # the newest is the brightest
        self.assertAlmostEqual(fade[-1], 1.0)

    def test_keeps_only_the_longest_fade_and_its_start_point(self) -> None:
        trail = Trail(seconds=10.0)
        for t in range(30):
            trail.add(t, np.array([t, 0.0, 0.0]))
        self.assertEqual(len(trail.points), 11)
        self.assertEqual(len(trail.segments(29)[0]), 10)

    def test_speed_over_each_step_and_the_top_one_lately(self) -> None:
        trail = Trail(seconds=6.0)
        trail.add(0.0, ORIGIN)
        trail.add(0.5, np.array([1.0, 0.0, 0.0]))  # 2 m/s, then slower
        for i in range(1, 9):
            trail.add(0.5 + i / 2, np.array([1.0, i / 4, 0.0]))
        self.assertEqual(trail.speed, 0.5)
        self.assertEqual(trail.fastest(4.5), 2.0)
        trail.seconds = 4.0  # first step has faded completely
        self.assertEqual(trail.fastest(4.5), 0.5)
        self.assertEqual(len(trail.segments(4.5)[0]), 8)
        trail.seconds = 4.5
        self.assertEqual(trail.fastest(4.5), 2.0)
        self.assertEqual(len(trail.segments(4.5)[0]), 9)

    def test_a_point_at_the_same_time_replaces_the_last(self) -> None:
        trail = Trail()
        self.assertEqual((trail.speed, trail.fastest(0.0)), (0.0, 0.0))
        trail.add(0.0, ORIGIN)
        trail.add(0.5, np.array([0.5, 0.0, 0.0]))
        trail.add(0.5, np.array([1.0, 0.0, 0.0]))  # no step takes no time
        self.assertEqual(len(trail.points), 2)
        self.assertEqual(trail.speed, 2.0)

    def test_one_point_draws_nothing(self) -> None:
        trail = Trail()
        trail.add(0.0, ORIGIN)
        self.assertEqual(trail.segments(0.0), ([], []))


class ReachTest(unittest.TestCase):
    def test_runs_level_toward_the_farthest_point_across_the_ground(self) -> None:
        axis = np.array([1.0, 2.0, 0.5])
        points = np.array([[1.0, 2.5, 3.0], [-1.0, 2.0, -0.4], [1.3, 2.4, 0.0]])
        line, length, height = reach(axis, points)
        self.assertAlmostEqual(length, 2.0)  # the second: high or low doesn't count
        self.assertAlmostEqual(height, -0.9)
        np.testing.assert_allclose(line, [axis, [-1.0, 2.0, 0.5], points[1]])

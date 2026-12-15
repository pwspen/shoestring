import math
import unittest

import numpy as np

from robot.play.games import HOLD, RADIUS, Targets

ORIGIN = np.zeros(3)


def row(*targets: tuple[float, float, float]):
    """A sample that hands out `targets` in turn and records what it was given."""
    given: list[np.ndarray | None] = []
    queue = [np.array(t) for t in targets]

    def sample(last: np.ndarray | None) -> np.ndarray:
        given.append(last)
        return queue.pop(0)

    return sample, given


class TargetsTest(unittest.TestCase):
    def test_touching_brings_the_next(self) -> None:
        sample, given = row((0.5, 0, 0), (0, 0.5, 0))
        targets = Targets(sample)
        self.assertIsNone(targets.update(1.0, ORIGIN))  # far away
        self.assertEqual(targets.progress(1.0), 0.0)
        note = targets.update(3.5, np.array([0.5 - RADIUS / 2, 0, 0]))
        self.assertEqual(note, "Target 1 in 2.5 s")
        self.assertEqual((targets.done, targets.seconds), (1, 2.5))
        np.testing.assert_allclose(targets.at, (0, 0.5, 0))
        self.assertIsNone(given[0])
        last = given[1]
        assert last is not None
        np.testing.assert_allclose(last, (0.5, 0, 0))  # kept away from the last

    def test_holding_takes_staying_there(self) -> None:
        sample, _ = row((0.5, 0, 0), (0, 0.5, 0))
        targets = Targets(sample, hold=HOLD)
        self.assertTrue(math.isnan(targets.seconds))
        there = np.array([0.5, 0, 0])
        self.assertIsNone(targets.update(0.0, there))
        self.assertAlmostEqual(targets.progress(HOLD / 2), 0.5)
        self.assertIsNone(targets.update(HOLD / 2, ORIGIN))  # left: start over
        self.assertEqual(targets.progress(HOLD / 2), 0.0)
        self.assertIsNone(targets.update(1.0, there))
        self.assertIsNone(targets.update(1.0 + HOLD * 0.9, there))
        done = targets.update(1.0 + HOLD, there)
        self.assertEqual(done, f"Target 1 in {1.0 + HOLD:.1f} s")


if __name__ == "__main__":
    unittest.main()

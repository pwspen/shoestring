import contextlib
import io
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

from robot import main
from robot.robots import desk, leader, so101
from tests.robots.leader_test import calibration


def touches() -> list[np.ndarray]:
    # A sloping desk with a second corner that's lower in z but clears it.
    return [
        np.array(
            [[x, y, 0.05 * x - 0.03 * y], [x - 0.05, y, 0.05 * x - 0.03 * y - 0.001]]
        )
        for x in (0.2, 0.35)
        for y in (-0.15, 0.0, 0.15)
    ]


class DeskTest(unittest.TestCase):
    def test_fit_tracks_contact_on_a_tilted_plane(self):
        samples = touches()
        plane = desk.fit(samples)
        expected = np.array([-0.05, 0.03, 1.0])
        np.testing.assert_allclose(plane.normal, expected / np.linalg.norm(expected))
        for surface in samples:
            self.assertAlmostEqual(plane.clearance(surface + 0.01 * plane.normal), 0.01)

    def test_refuses_poor_coverage_and_mistouches(self):
        with self.assertRaisesRegex(ValueError, "Spread"):
            desk.fit(touches()[:3] * 4)
        samples = touches() * 2
        samples[4] = samples[4] + (0.0, 0.0, 0.03)
        with self.assertRaisesRegex(ValueError, "Inconsistent"):
            desk.fit(samples)

    def test_calibration_and_sim_share_the_leader_id_and_servo_file(self):
        with (
            tempfile.TemporaryDirectory() as tmp,
            mock.patch.object(Path, "home", return_value=Path(tmp)),
            mock.patch.object(leader, "SO101Leader") as create,
            mock.patch.object(so101, "Kinematics") as kin,
            mock.patch("builtins.input") as enter,
            contextlib.redirect_stdout(io.StringIO()),
        ):
            dev = create.return_value
            dev.calibration = calibration()
            path = Path(tmp) / "bench.json"
            path.write_text("original")
            dev.calibration_fpath = path
            dev.bus.sync_read.return_value = dict.fromkeys(dev.calibration, 2047)
            kin.return_value.grip.side_effect = [(None, s) for s in touches() * 2]
            with self.assertRaisesRegex(SystemExit, "calibrate-desk"):
                desk.load(path)
            old = desk.desk_path(path)
            old.parent.mkdir(parents=True)
            old.write_text('{"normal":[0,0,1],"offset":0}')
            with self.assertRaisesRegex(SystemExit, "geometry changed"):
                desk.load(path)
            main.calibrate_desk(["--leader-id", "bench", "--leader-port", "test"])
            self.assertEqual(create.call_args.args[0].id, "bench")
            self.assertEqual(enter.call_count, 12)
            self.assertEqual(dev.bus.sync_read.call_count, 12)
            dev.bus.write_calibration.assert_not_called()
            self.assertEqual(path.read_text(), "original")
            self.assertAlmostEqual(desk.load(path).offset, 0.0)
            with self.assertRaises(SystemExit):
                desk.load(Path(tmp) / "other.json")
            path.write_text("changed")
            with self.assertRaisesRegex(SystemExit, "changed"):
                desk.load(path)

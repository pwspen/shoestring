"""limits.toml is the dashboard's only source for firmware ceilings."""

import time
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from robot import firmware_limits
from robot.dashboard import learning_settings, motor, motor_schema
from robot.rust_report import Sample
from tests.dashboard.rust_motor_test import IDLE


class FirmwareLimitsTest(unittest.TestCase):
    def raised(self, section, key, value):
        """Use a copy of limits.toml with one key changed."""
        folder = self.enterContext(TemporaryDirectory())
        path = Path(folder) / "limits.toml"
        lines = firmware_limits.PATH.read_text().splitlines()
        start = next(i for i, x in enumerate(lines) if x.startswith(f"[{section}]"))
        n = next(i for i in range(start, len(lines)) if lines[i].startswith(f"{key} ="))
        lines[n] = f"{key} = {value}"
        path.write_text("\n".join(lines) + "\n")
        self.enterContext(patch.object(firmware_limits, "PATH", path))

    def learn(self, **changes):
        spec = motor_schema.load()["modes"]["learn"]
        values = spec["values"] | changes
        return learning_settings.validate(values, spec["defaults_learn"])

    def test_errors_name_the_hardware_key_and_file(self):
        with self.assertRaisesRegex(
            ValueError,
            r"peak = 8000 .*protection\.max_current_ma = 7000 in firmware/rust/limits\.toml",
        ):
            self.learn(peak=8000)
        with self.assertRaisesRegex(
            ValueError, r"protection\.max_current_ma = 7000 .*limits\.toml"
        ):
            firmware_limits.ceiling(
                8000, "protection.max_current_ma", "motor.toml fields.ma"
            )

    def test_modes_have_no_ceilings_of_their_own(self):
        values = self.learn(peak=1000, sustained=1000, travel=90)
        self.assertEqual(values["travel"], 90)
        self.assertEqual(motor_schema.bounds()["speed"][0], 1)
        self.assertGreater(motor_schema.bounds()["travel"][1], 360000)

    def test_hardware_ceiling_follows_the_file(self):
        self.assertEqual(motor_schema.bounds()["peak"], (1, 7000))
        self.raised("protection", "max_current_ma", 150)
        self.assertEqual(motor_schema.bounds()["peak"], (1, 150))
        # The motor.toml default of 200 mA now exceeds the ceiling.
        with self.assertRaisesRegex(
            ValueError, r"peak.* = 200 .*protection\.max_current_ma"
        ):
            motor_schema.load()

    def test_speed_trip_sets_the_window_trip(self):
        self.assertEqual(firmware_limits.window_counts(), 142)
        self.assertEqual(firmware_limits.learn_rates(), [100, 125, 200, 250, 500, 1000])
        self.raised("motion", "speed_trip_mrpm", 30000)
        self.assertEqual(firmware_limits.window_counts(), 66)

    def test_board_must_report_the_same_limits(self):
        crc = firmware_limits.load()["crc"]
        line = b"RUST off=1 ticks=5 fault=0"
        self.assertRegex(firmware_limits.check_profile(line), "predates")
        self.assertRegex(
            firmware_limits.check_profile(line + f" config={crc + 1}".encode()),
            "different",
        )
        self.assertIsNone(
            firmware_limits.check_profile(line + f" config={crc}".encode())
        )

    def test_mismatched_board_cannot_test_or_start(self):
        m = motor.Motor()
        m._configure()
        m.limits_issue = "Rebuild and flash"
        idle = Sample.parse(IDLE)
        m.samples.append(idle)
        m.received = time.monotonic()
        for action in ("test", "start"):
            with self.subTest(action), self.assertRaisesRegex(ValueError, "flash"):
                m._command(action, {"tick": idle.tick})


if __name__ == "__main__":
    unittest.main()

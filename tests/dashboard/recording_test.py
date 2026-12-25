"""Records decoded from the bytes that the firmware's own test packs."""

import unittest
from pathlib import Path

import numpy as np

from robot.dashboard import recording
from robot.dashboard.motor_policy import TICKS_MS

_ROOT = Path(__file__).resolve().parents[2]
_HEX, *_VALUES = (_ROOT / "firmware/rust/tests/record.txt").read_text().splitlines()
FIXTURE = bytes.fromhex(_HEX)


class RecordingTest(unittest.TestCase):
    def test_the_firmware_fixture_decodes_to_the_same_values(self):
        fields = recording.layout().descr
        (record,) = recording.decode([FIXTURE], fields)
        names, values = zip(*(line.split() for line in _VALUES), strict=True)
        self.assertEqual(names, record.dtype.names)
        np.testing.assert_allclose(record.tolist(), [float(v) for v in values], 1e-5)

    def test_time_runs_through_gaps_and_a_clock_wrap(self):
        ticks = 2**32 - 2 * TICKS_MS + np.array([0, 1, 2, 5]) * TICKS_MS
        records = np.zeros(4, recording.layout())
        records["tick"] = ticks % 2**32
        np.testing.assert_allclose(recording.seconds(records), [0, 0.001, 0.002, 0.005])
        self.assertEqual(recording.lost(records), 2)
        header, *rows = recording.csv(records).splitlines()
        self.assertEqual(header.split(","), ["seconds", *records.dtype.names])
        self.assertEqual(
            [row.split(",")[0] for row in rows], ["0", "0.001", "0.002", "0.005"]
        )


if __name__ == "__main__":
    unittest.main()

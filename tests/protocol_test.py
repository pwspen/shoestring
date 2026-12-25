"""protocol.toml is the only definition of USB field order and scale."""

import re
import unittest

from robot import protocol
from robot.dashboard import motor_schema

# Settings the dashboard dropped. Editing protocol.toml changes the checksum the
# board reports, so their scales leave with the next firmware change.
RETIRED = {"target_speed", "move", "sweep_speed", "snap_speed"}


class ProtocolTest(unittest.TestCase):
    def test_every_scale_names_a_field_or_setting(self):
        table = protocol.load()
        wire = {
            name for section in table.values() for name in section.get("fields", [])
        }
        settings = {key.replace("-", "_") for key in motor_schema.load()["fields"]}
        for name in table["scale"]:
            with self.subTest(name):
                self.assertIn(name, wire | settings | RETIRED)

    def test_encode_follows_the_file(self):
        values = {name: i for i, name in enumerate(protocol.fields("push"))}
        self.assertEqual(protocol.encode("push", values), "0 1 2")
        with self.assertRaisesRegex(ValueError, "Missing push fields"):
            protocol.encode("push", {"id": 1})
        with self.assertRaises(ValueError):
            protocol.encode("push", values | {"id": 1.5})

    def test_firmware_counts_no_positions_by_hand(self):
        source = "".join(
            path.read_text()
            for path in protocol.PATH.parent.glob("src/*.rs")
            if path.name in ("command.rs", "learning.rs", "experiment.rs")
        )
        self.assertIsNone(re.search(r"\[i32; 17\]|\[u32; 19\]|v\[\d+\]", source))


if __name__ == "__main__":
    unittest.main()

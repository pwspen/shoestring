"""protocol.toml is the only definition of USB field order and scale."""

import re
import unittest

from robot import protocol
from robot.dashboard import motor_schema


class ProtocolTest(unittest.TestCase):
    def test_every_scale_names_a_field_or_setting(self):
        table = protocol.load()
        wire = {
            name for section in table.values() for name in section.get("fields", [])
        }
        settings = {key.replace("-", "_") for key in motor_schema.load()["fields"]}
        for name in table["scale"]:
            with self.subTest(name):
                self.assertIn(name, wire | settings)

    def test_encode_follows_the_file(self):
        values = {name: i for i, name in enumerate(protocol.fields("set"))}
        self.assertEqual(protocol.encode("set", values), "0 1 2 3 4")
        with self.assertRaisesRegex(ValueError, "Missing set fields"):
            protocol.encode("set", {"angle": 1})
        with self.assertRaises(ValueError):
            protocol.encode("set", values | {"bias": 1.5})

    def test_firmware_counts_no_positions_by_hand(self):
        source = (protocol.PATH.parent / "src/command.rs").read_text()
        self.assertIsNone(re.search(r"\[i32; 17\]|\[u32; 19\]|v\[\d+\]", source))


if __name__ == "__main__":
    unittest.main()

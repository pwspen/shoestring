import json
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path

import trimesh

from robot.arm import cut_jig, spec

ARM = spec.load()


class CutJigTest(unittest.TestCase):
    def test_print_layout(self):
        with tempfile.TemporaryDirectory() as tmp:
            stl = cut_jig.write(ARM, Path(tmp))
            bodies = trimesh.load(stl).split(only_watertight=False)
            steps = json.loads((Path(tmp) / "cut_jig.json").read_text())["commands"]
        self.assertEqual(steps, cut_jig.script(ARM))
        self.assertEqual(len(bodies), 4)
        for part in bodies:
            self.assertTrue(part.is_volume)
            self.assertAlmostEqual(part.bounds[0, 2], 0)
        # Independent solid-kernel reference measured in SolidCraft, in mm³.
        self.assertAlmostEqual(sum(m.volume for m in bodies), 18474.30, delta=0.5)

    def test_stops_cover_both_lengths_and_cutter_offsets(self):
        features = {s["params"]["name"]: s["params"] for s in cut_jig.script(ARM)}
        for name, rough in (("Clamp", 35.7), ("Core", 54.3)):
            channel = features[name + " channel"]
            end = channel["corner"][0] + channel["length"]
            self.assertAlmostEqual(
                features[name + " adjuster"]["base"][2],
                channel["corner"][2] + 7.9375 / 2,
            )
            foot = features[name + " foot"]
            self.assertGreater(foot["diameter"], 4.6355)
            self.assertLess(foot["diameter"], 7.9375)
            for offset in (3, 15):
                back = rough - offset + foot["height"]
                self.assertLess(back, end)
                threaded = features[name]["length"] - back + cut_jig.INSERT
                self.assertGreaterEqual(cut_jig.SCREW - threaded, 2.4)

    def test_finishing_stock_moves_stop_without_changing_channel_width(self):
        longer = replace(ARM, arm=replace(ARM.arm, cut_allowance=0.0008))
        before, after = (cut_jig.mesh(cut_jig.script(a)).extents for a in (ARM, longer))
        self.assertAlmostEqual(after[0] - before[0], 0.5, places=4)
        self.assertEqual(before[1:].tolist(), after[1:].tolist())

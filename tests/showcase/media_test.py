"""Check the actual inline README animation without a graphics driver."""

import unittest
from pathlib import Path

from PIL import Image, ImageSequence

from robot.showcase.motion import DURATION


class PreviewTest(unittest.TestCase):
    def test_loop_and_clear_margins(self):
        media = Path(__file__).resolve().parents[2] / "media"
        with Image.open(media / "showcase.webp") as preview:
            self.assertEqual(preview.info["loop"], 0)
            self.assertGreater(preview.n_frames, 1)
            duration = 0
            for i, frame in enumerate(ImageSequence.Iterator(preview)):
                frame.load()
                duration += frame.info["duration"]
                # Delta encoding previously left bright streaks along both
                # edges. Allow a little quantization on the flat background.
                for x in (0, frame.width - 16):
                    strip = frame.crop((x, 0, x + 16, frame.height))
                    for low, high in strip.getextrema():
                        self.assertLessEqual(high - low, 8, f"frame {i}, x={x}")
            self.assertAlmostEqual(duration, DURATION * 1000, delta=1)

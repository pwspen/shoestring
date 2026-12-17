"""Zone colors use the same totals as the assembly report."""

import unittest

import numpy as np

from robot.arm import contributions, metrics, spec, zones


class ZonesTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rows = contributions.breakdown(metrics.Assembly(spec.load()))

    def test_zone_endpoints_and_shared_colors(self):
        self.assertEqual(len(zones.ZONES), 7)
        for metric in ("mass", "parts", "pan", "shoulder", "elbow"):
            for pose in ("Extended", "Bent"):
                scale = zones.scale(self.rows, metric, pose)
                totals = dict.fromkeys(zones.ZONES, 0)
                for row in self.rows:
                    amount = dict(
                        zip(("pan", "shoulder", "elbow"), row[pose], strict=True)
                    )
                    amount.update(parts=1, mass=row["grams"])
                    totals[zones.ZONE[row["body"]]] += amount[metric]
                for name, endpoint in (("min", 0), ("max", -1)):
                    value = scale.legend[name]
                    expected = (
                        min(totals.values()) if endpoint == 0 else max(totals.values())
                    )
                    self.assertAlmostEqual(value, expected)
                    for zone, total in totals.items():
                        if total == expected:
                            for body in zones.ZONES[zone]:
                                self.assertEqual(
                                    bytes(scale.colors[body]).hex(),
                                    scale.legend["palette"][endpoint][1:],
                                )
                for bodies in zones.ZONES.values():
                    self.assertEqual(len({tuple(scale.colors[b]) for b in bodies}), 1)

    def test_every_part_is_counted_once(self):
        self.assertEqual(len(zones.ZONE), sum(map(len, zones.ZONES.values())))
        for pose in ("Extended", "Bent"):
            totals = [
                np.sum([r[pose] for r in self.rows if r["body"] in bodies], axis=0)
                for bodies in zones.ZONES.values()
            ]
            np.testing.assert_allclose(
                np.sum(totals, axis=0), np.sum([r[pose] for r in self.rows], axis=0)
            )

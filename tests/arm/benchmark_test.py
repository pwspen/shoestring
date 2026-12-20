"""Independent checks on drive coordinates, point loads and report updates."""

import math
import os
import subprocess
import unittest
from pathlib import Path

import numpy as np

from robot.arm import balance, benchmark, crank_study, metrics, parts, rear, spec


class BenchmarkTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.base = spec.load()
        cls.arm = rear.layout(cls.base)
        cls.model = metrics.Assembly(cls.arm)

    def test_gravity_matches_closed_linkage(self):
        amplitude, x, z = parts.gravity_moments(self.arm, mounted=True)
        for lift, fold in ((17, 17), (90, 90), (42, 130), (100, 35)):
            angle = math.radians(lift - fold)
            torque = self.model.pose(lift, fold).hold()
            m, centre, _ = self.model.props["upper_arm"]
            self.assertAlmostEqual(
                torque[1] - 0.5 * torque[2],
                amplitude * math.cos(math.radians(lift))
                - metrics.G * m * centre[2] * math.sin(math.radians(lift)),
            )
            self.assertAlmostEqual(torque[2], x * math.cos(angle) - z * math.sin(angle))

    def test_horizontal_payload_arms(self):
        pose = self.model.pose(17, 17)
        links = self.arm.links
        pitch = links["hand"].length + self.arm.claw_tip[0]
        crank = links["forearm"].length + pitch
        lift = links["upper_arm"].length * math.cos(math.radians(17))
        np.testing.assert_allclose(
            pose.hold(1) - pose.hold(),
            metrics.G * np.array([0, lift + 0.5 * crank, crank, 0, pitch, 0]),
            atol=1e-10,
        )
        self.assertAlmostEqual(
            pose.diagonal(1)[0] - pose.diagonal()[0], (lift + crank) ** 2
        )
        self.assertAlmostEqual(
            pose.diagonal(1)[2] - pose.diagonal()[2],
            crank**2 + links["elbow_hub"].end[2] ** 2,
        )

    def test_common_target(self):
        point = self.model.at(0.6, 0.3)
        np.testing.assert_allclose(point.tip, [0.6, 0, 0.3], atol=1e-10)
        self.assertTrue(np.all(point.apparent() > 0))
        self.assertAlmostEqual(point.apparent()[1], point.diagonal()[0] / 0.6**2)

    def test_retune_is_separate(self):
        before = balance.slides(self.arm)
        reference = crank_study.reference(self.base)
        self.assertFalse(reference.hollow)
        self.assertFalse(reference.bank.enabled)
        self.assertTrue(self.base.hollow)
        # The historical spring was fitted with a heavier crank. The
        # reference drive's jackshaft now rides on 688s like the elbow pin.
        self.assertAlmostEqual(
            metrics.residuals(reference, balance.slides(reference))[1],
            0.01088,
            delta=0.0001,
        )
        tuned = metrics.retune(self.arm, reference)
        self.assertEqual(before, balance.slides(self.arm))
        new = metrics.residuals(self.arm, tuned)
        old = metrics.residuals(self.arm, before)
        self.assertLess(new[0], old[0])
        self.assertEqual(new[1], old[1])  # no crank spring

    def test_report_is_current(self):
        # A partial commit can legitimately differ from the working tree.
        if (
            Path(".git").exists()
            and subprocess.run(
                [
                    "git",
                    "diff",
                    "--quiet",
                    "--",
                    "src/robot/arm",
                    "BENCHMARK.md",
                    "hardware/workspace-*.svg",
                    "hardware/contributions.svg",
                    "src/robot/dashboard/parts.html",
                ],
                check=False,
            ).returncode
        ):
            subprocess.run(
                ["mise", "run", "benchmark-staged"],
                env=dict(os.environ, BENCHMARK_CHECK="1"),
                check=True,
            )
        else:
            for path, data in benchmark.outputs().items():
                self.assertTrue(
                    path.exists() and path.read_text() == data,
                    f"{path} is stale. Run mise run benchmark",
                )

    def test_regeneration_preserves_reference_rows_and_prose(self):
        source = "Preface\n<!-- benchmark test -->\n| Title |\n|---|\n| B601-DM |\n| obsolete |\n<!-- end -->\n"
        self.assertEqual(
            benchmark.render(source, {"test": "| Rear |"}),
            source.replace("obsolete", "Rear"),
        )

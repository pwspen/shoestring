import unittest

from robot.control.settings import LiveSettings, Settings


def live() -> LiveSettings:
    return LiveSettings(Settings(fps=60, load_limit=95, grip_limit=None))


class UpdateTest(unittest.TestCase):
    def test_zone_colors_are_optional_and_validate_both_choices(self):
        self.assertNotIn("zone_pose", live().current.to_dict())
        with self.assertRaises(ValueError):
            live().update({"zone_metric": "parts"})
        arm = LiveSettings(Settings(60, 95, None, zone_metric="materials"))
        arm.update({"zone_pose": "Bent", "zone_metric": "pan"})
        with self.assertRaises(ValueError):
            arm.update({"zone_pose": "Extended", "zone_metric": "speed"})
        self.assertEqual(arm.current.zone_pose, "Bent")
        self.assertEqual(arm.current.zone_metric, "pan")

    def test_applies_valid_changes(self) -> None:
        settings = live()
        settings.update({"fps": 30.4, "grip_limit": 40})
        self.assertEqual(settings.current, Settings(30, 95, 40.0))
        settings.update({"stall_time": 0.5})
        self.assertEqual(settings.current.stall_time, 0.5)
        settings.update({"grip_limit": None})
        self.assertIsNone(settings.current.grip_limit)

    def test_overlay_defaults_and_live_changes(self) -> None:
        settings = live()
        self.assertFalse(settings.current.reach_line)
        self.assertFalse(settings.current.tip_trail)
        self.assertEqual(settings.current.fade_time, 1.0)
        settings.update({"tip_trail": True, "fade_time": 0.25})
        settings.update({"reach_line": True})
        self.assertEqual(live().update(settings.current.to_dict()), settings.current)

    def test_leader_arm_is_a_boolean_only_when_available(self):
        with self.assertRaises(ValueError):
            live().update({"leader_arm": True})
        settings = LiveSettings(Settings(60, 95, None, leader_arm=False))
        with self.assertRaises(TypeError):
            settings.update({"leader_arm": 1})
        self.assertTrue(settings.update({"leader_arm": True}).leader_arm)
        self.assertFalse(settings.update({"leader_arm": False}).leader_arm)

    def test_rejects_bad_values_and_keeps_current(self) -> None:
        settings = live()
        for changes in (
            {"fps": 0},
            {"load_limit": 120},
            {"stall_time": 5},
            {"load_limit": "high"},
            {"fps": True},
            {"speed": 1},
            {"reach_line": 1},
            {"tip_trail": "false"},
            {"fade_time": 0},
            {"fade_time": 11},
            {"fps": 30, "load_limit": -1},
        ):
            with self.subTest(changes), self.assertRaises((ValueError, TypeError)):
                settings.update(changes)
        self.assertEqual(settings.current, Settings(60, 95, None))


if __name__ == "__main__":
    unittest.main()

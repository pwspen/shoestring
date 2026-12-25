"""These tests never read the hardware or rig saved on this machine."""

from pathlib import Path

from robot.dashboard import hardware

hardware.CONFIG = Path("tests/dashboard/no-hardware.json")
hardware.LEGACY = Path("tests/dashboard/no-rig.json")

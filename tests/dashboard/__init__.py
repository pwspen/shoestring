"""These tests never read the hardware saved on this machine."""

from pathlib import Path

from robot.dashboard import hardware

hardware.CONFIG = Path("tests/dashboard/no-hardware.json")

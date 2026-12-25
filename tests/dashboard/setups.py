"""Schemas with other hardware than the default pendulum installed."""

import contextlib
import tempfile
from pathlib import Path
from unittest.mock import patch

from robot.dashboard import hardware, motor_schema


@contextlib.contextmanager
def files():
    """An empty place for hardware.json, as on a new machine."""
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder) / "hardware.json"
        with patch.object(hardware, "CONFIG", path):
            yield path


def edit(**request):
    current = motor_schema.load()["hardware"]
    hardware.edit({"version": current["version"]} | request, current)
    return motor_schema.load()["hardware"]


def bare():
    """The schema of a motor with nothing on its shaft."""
    with files():
        edit(action="install", id="motor")
        return motor_schema.load()

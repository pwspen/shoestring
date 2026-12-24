"""USB command fields, read from the file the firmware parser is built from.

Never restate a field order or a wire scale in Python. Build packets here,
so an edit to firmware/rust/protocol.toml moves the dashboard and the
firmware together.
"""

import functools
import tomllib
from pathlib import Path

from robot.xdrive import require

PATH = Path(__file__).resolve().parents[2] / "firmware/rust/protocol.toml"
NAME = "firmware/rust/protocol.toml"


@functools.cache
def _read(stamp):
    return tomllib.loads(PATH.read_text())


def load():
    stat = PATH.stat()
    return _read((stat.st_mtime_ns, stat.st_size))


def fields(section):
    """Field names of one command section, in wire order."""
    return load()[section]["fields"]


def scale(name):
    """Wire integers per unit of a setting. 1 when protocol.toml has none."""
    return load()["scale"].get(name, 1)


def encode(section, values):
    """Space-separated wire integers of a section's fields, in order."""
    names = fields(section)
    missing = [name for name in names if name not in values]
    require(not missing, f"Missing {section} fields {missing} ({NAME})")
    for name in names:
        require(
            type(values[name]) is int and -(2**31) <= values[name] < 2**32,
            f"Invalid {section} field {name}",
        )
    return " ".join(str(values[name]) for name in names)

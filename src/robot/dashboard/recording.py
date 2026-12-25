"""The drive's 1 kHz records, laid out by [record] in protocol.toml."""

import io

import numpy as np

from robot import protocol
from robot.dashboard.motor_policy import TICKS_MS, TICKS_S

KINDS = {"unsigned": "<u4", "signed": "<i4", "floats": "<f4"}


def layout():
    """NumPy type of one record as the board sends it."""
    lists = protocol.load()["record"].items()
    return np.dtype([(name, KINDS[kind]) for kind, names in lists for name in names])


def decode(blocks, fields):
    """Records of one run, stored with the layout they were made with."""
    return np.frombuffer(b"".join(blocks), np.dtype([tuple(f) for f in fields]))


def steps(records):
    """Device ticks from each record to the next. The clock wraps."""
    return np.diff(records["tick"].astype(np.int64)) % 2**32


def seconds(records):
    """Time since the first record."""
    return np.r_[0, np.cumsum(steps(records))] / TICKS_S


def lost(records):
    """Milliseconds that never arrived between the first and last record."""
    return int(np.sum(steps(records) // TICKS_MS - 1))


def csv(records):
    names = records.dtype.names
    columns = [seconds(records), *(records[name] for name in names)]
    out = io.StringIO()
    header = ",".join(["seconds", *names])
    np.savetxt(out, np.column_stack(columns), "%.10g", ",", header=header, comments="")
    return out.getvalue()

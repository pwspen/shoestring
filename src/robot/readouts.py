"""Snapshot diagnostics, event log and viewer layout. See readouts.md.

The load plot uses motor torques logged with the 3D frame by SimBus or Pose.
The other readings stay available in the recording for inspection.
"""

import math
import time
from collections.abc import Mapping
from typing import Any

import rerun as rr
import rerun.blueprint as rrb

INTERVAL = 0.05  # s between logged snapshots, the dashboard's old 20 Hz
STYLE_EVERY = 5.0  # s between resends of the lines' names and colours
READINGS = (
    "current",
    "temperature",
    "voltage",
    "velocity",
    "position",
    "goal",
    "target",
)
PALETTE = [
    (31, 119, 180),
    (255, 127, 14),
    (44, 160, 44),
    (214, 39, 40),
    (148, 103, 189),
    (140, 86, 75),
    (227, 119, 194),
    (127, 127, 127),
]


def joint_lines(names: list[str]) -> rr.SeriesLines:
    colors = [PALETTE[i % len(PALETTE)] for i in range(len(names))]
    return rr.SeriesLines(colors=colors, names=names)


def note(name: str, joint: Mapping[str, Any], unit: str) -> tuple[str, str] | None:
    """Why the joint needs attention, as (level, text), or None."""
    if joint.get("alarms"):
        return "ERROR", f"{name}: alarm {', '.join(joint['alarms'])}"
    if joint.get("limited"):
        gap = abs((joint.get("target") or 0) - (joint.get("goal") or 0))
        return "WARN", (
            f"{name}: held {gap:.1f}{unit} short of the leader "
            "to stay under the load limit"
        )
    return None


class Readouts:
    def __init__(self) -> None:
        self._logged = 0.0
        self._styled = -STYLE_EVERY
        self._notes: dict[str, tuple[str, str] | None] = {}

    def show(self, snapshot: Mapping[str, Any]) -> None:
        """Each quantity is one entity with a series per joint: the viewer
        pays per logged entity, and 54 of them 20 times a second left the
        page minutes behind."""
        now = time.perf_counter()
        if now - self._logged < INTERVAL:
            return
        self._logged = now
        joints: Mapping[str, Mapping[str, Any]] = snapshot["joints"]
        names = list(joints)
        if now - self._styled >= STYLE_EVERY:
            self._styled = now
            self._style(names)
        for key in READINGS:
            values = [joints[n].get(key) for n in names]
            if any(isinstance(v, (int, float)) for v in values):
                rr.log(f"readings/{key}", rr.Scalars([number(v) for v in values]))
        for name, joint in joints.items():
            current = note(name, joint, "%" if name == "gripper" else "°")
            if current != self._notes.get(name):
                if current:
                    rr.log("events", rr.TextLog(current[1], level=current[0]))
                elif self._notes.get(name):
                    rr.log("events", rr.TextLog(f"{name}: back to normal"))
                self._notes[name] = current

    def _style(self, names: list[str]) -> None:
        """Name and colour each joint's line; a joint keeps its colour across
        the plots. Static, so sent again every STYLE_EVERY seconds: a server
        that restarted, or one that dropped the run's start, still gets it."""
        for key in READINGS:
            rr.log(f"readings/{key}", joint_lines(names), static=True)


def number(value: Any) -> float:
    """A reading to plot, NaN (a gap) where there's none yet."""
    return float(value) if isinstance(value, (int, float)) else math.nan


def blueprint() -> rrb.Blueprint:
    """Keep the arm, motor load and events visible together."""
    return rrb.Blueprint(
        rrb.Horizontal(
            rrb.Spatial3DView(name="Arm", origin="/", contents="/model/**"),
            rrb.Vertical(
                rrb.TimeSeriesView(name="Load (N·m)", contents="/motor_load"),
                rrb.TextLogView(name="Events", origin="/events"),
                row_shares=[4, 1],
            ),
            column_shares=[3, 2],
        ),
        rrb.TimePanel(timeline="time", state="collapsed"),
        collapse_panels=True,
    )

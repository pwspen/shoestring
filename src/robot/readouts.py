"""What the dashboard used to draw itself, logged to rerun from each snapshot:
how hard each servo pushes against its limits, its readings, and when the
limiter holds it or it raises an alarm. See readouts.md.

`Readouts` logs at whatever time the robot's frame last set, so the plots line
up with the 3D view in both modes. `blueprint` is the layout the page opens
with; anything can be shown, hidden or moved from there in rerun.
"""

import math
import time
from collections.abc import Mapping
from typing import Any

import rerun as rr
import rerun.blueprint as rrb

INTERVAL = 0.05  # s between logged snapshots, the dashboard's old 20 Hz
STYLE_EVERY = 5.0  # s between resends of the lines' names and colours
# Readings plotted per joint: snapshot key and the tab's title.
READINGS = {
    "current": "Current, mA",
    "temperature": "Temperature, °C",
    "voltage": "Voltage, V",
    "velocity": "Speed, steps/s",
    "position": "Position",
    "goal": "Goal",
    "target": "Leader",
}
# One colour per joint along the chain, shared by its usage and limit lines.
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


def torque_limit(joint: Mapping[str, Any]) -> float:
    """The joint's effective torque limit, % of max torque: the lower of the
    live and EEPROM limits that are set."""
    limits = [
        v for v in (joint.get("torque_limit"), joint.get("max_torque_limit")) if v
    ]
    return min(limits) if limits else 100.0


def usage(joint: Mapping[str, Any]) -> float:
    """How hard the joint pushes, % of its torque limit."""
    return 100 * abs(joint.get("load") or 0) / torque_limit(joint)


def load_limit(name: str, settings: Mapping[str, Any]) -> float:
    """The limiter's limit for the joint, % of its torque limit, 0 if off."""
    if name == "gripper" and settings.get("grip_limit") is not None:
        return float(settings["grip_limit"])
    return float(settings.get("load_limit") or 0)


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
        settings = snapshot.get("settings") or {}
        rr.log("usage", rr.Scalars([usage(joint) for joint in joints.values()]))
        rr.log("load_limit", rr.Scalars([load_limit(n, settings) for n in names]))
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
        colors = [PALETTE[i % len(PALETTE)] for i in range(len(names))]
        rr.log("usage", rr.SeriesLines(colors=colors, names=names), static=True)
        rr.log(
            "load_limit",
            rr.SeriesLines(
                colors=colors,
                names=[f"{n} limit" for n in names],
                widths=[0.5] * len(names),
            ),
            static=True,
        )
        for key in READINGS:
            rr.log(
                f"readings/{key}",
                rr.SeriesLines(colors=colors, names=names),
                static=True,
            )


def number(value: Any) -> float:
    """A reading to plot, NaN (a gap) where there's none yet."""
    return float(value) if isinstance(value, (int, float)) else math.nan


def blueprint() -> rrb.Blueprint:
    """The 3D arm on the left; on the right the load on each servo, its
    readings in tabs, and the event log. Whatever else a run logs, such as
    the sim's torques, is under Other."""
    readings = [
        rrb.TimeSeriesView(contents=f"/readings/{key}", name=title)
        for key, title in READINGS.items()
    ]
    other = rrb.TimeSeriesView(
        name="Other",
        contents=[
            "+ /**",
            "- /model/**",
            "- /usage",
            "- /load_limit",
            "- /readings/**",
            "- /events",
        ],
    )
    return rrb.Blueprint(
        rrb.Horizontal(
            rrb.Spatial3DView(name="Arm", origin="/", contents="/model/**"),
            rrb.Vertical(
                rrb.TimeSeriesView(
                    name="Load, % of torque limit",
                    contents=["/usage", "/load_limit"],
                ),
                rrb.Tabs(*readings, other),
                rrb.TextLogView(name="Events", origin="/events"),
                row_shares=[3, 2, 1],
            ),
            column_shares=[3, 2],
        ),
        rrb.TimePanel(timeline="time", state="collapsed"),
        collapse_panels=True,
    )

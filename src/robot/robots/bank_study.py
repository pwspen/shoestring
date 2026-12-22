"""Matched Newton trials. Lock the same installed bank for the control run."""

import json
import math
from dataclasses import replace
from functools import partial
from pathlib import Path

import numpy as np

from robot.robots.arm import ARM, ROBOT, SPANS, ArmSim, build


def command(t):
    if t < 0.5:
        return "settle", 0
    if t < 1.2:
        return "correction", 10
    if t < 3.4:
        return "reverse", float(np.interp(t, [1.2, 1.65, 2, 2.9], [10, 76, 76, -76]))
    if t < 4.6:
        return "grip", -76
    if t < 5.8:
        return "return", 0
    # Linear chirp from 1 to 10 Hz over nine seconds.
    u = t - 5.8
    return "chirp", 2 * math.sin(math.tau * (u + u * u / 2))


def trial(mode):
    robot = (
        replace(ROBOT, model=partial(build, ARM, lock_bank=True))
        if mode == "locked"
        else ROBOT
    )
    bus = ArmSim(robot, solver="lox")
    if mode == "dry":
        bus.arm = replace(ARM, split=replace(ARM.split, oil_viscosity=0))
    goal = {j.name + ".pos": j.centre for j in ROBOT.joints}
    rows = []
    for i in range(round(14.8 / bus.dt)):
        t = i * bus.dt
        _, target = command(t)
        goal["forearm_roll.pos"] = target
        goal["pair.pos"] = goal["thumb.pos"] = 30 if 3.4 <= t < 4 else 0
        bus.send(goal)
        q, _ = bus._joint_state()
        wrist = math.degrees(q[bus.roll_axis])
        lag = bus.relative_roll(q)
        extra, _ = SPANS.at(lag)
        bus.step()
        rows.append(
            [
                t,
                target,
                wrist,
                wrist - math.degrees(lag),
                math.degrees(lag),
                target - wrist,
                bus.torque[bus.roll_axis],
                1000 * max(abs(extra)),
                max(bus.pulls),
                min(bus.wrist_tensions),
            ]
        )
    return np.array(rows)


def main():
    folder = Path("build/split")
    folder.mkdir(parents=True, exist_ok=True)
    series = []
    for mode in ("locked", "passive", "dry"):
        data = trial(mode)
        if not np.isfinite(data).all():
            raise ValueError(mode)
        print(
            mode,
            "peak |bank°, lag°, error°, drive Nm, payout mm, finger N| and min wrist N",
        )
        time = data[:, 0]
        for phase in ("correction", "reverse", "grip", "return", "chirp"):
            block = data[[command(t)[0] == phase for t in time]]
            print(
                phase,
                np.round(np.abs(block[:, 3:9]).max(axis=0), 3),
                round(block[:, 9].min(), 2),
            )
        step = data[(time >= 0.5) & (time < 1.2)]
        outside = step[np.abs(step[:, 5]) > 0.5]
        print(
            "10° step last outside ±0.5° (ms)",
            round(1000 * (outside[-1, 0] - 0.5)) if len(outside) else 0,
        )
        # Approximate amplification over 1 Hz bands, normalized to command amplitude.
        print(
            "1–10 Hz bank gain",
            [
                round(
                    float(
                        np.max(abs(data[(time >= i + 5.8) & (time < i + 6.8), 3])) / 2
                    ),
                    2,
                )
                for i in range(9)
            ],
            flush=True,
        )
        view = data[(time >= 0.4) & (time <= 4.6)][::5]
        if mode == "locked":
            series.append({"name": "Command", "y": view[:, 1].tolist()})
        if mode != "dry":
            series.append({"name": mode + " wrist", "y": view[:, 2].tolist()})
        if mode != "locked":
            series.append({"name": mode + " bank", "y": view[:, 3].tolist()})
    plot = {
        "title": "Newton roll reversal and grip change",
        "kind": "line",
        "x": {"label": "Time (s)", "values": view[:, 0].tolist()},
        "y": {"label": "Roll (deg)"},
        "series": series,
    }
    (folder / "bank.plot.json").write_text(json.dumps(plot))


if __name__ == "__main__":
    main()

"""Where the mounted hardware is right now, from every report, gates on or off.

The shaft is measured. The upper link has no sensor, so its angle is the
free swing that the measured shaft motion must have caused.
"""

import math
from types import SimpleNamespace

from robot.dashboard import disturbance, hardware
from robot.dashboard.motor_policy import TICKS_S

STEP_S = 0.001
# Least damping ratio of the free link. A wrong starting angle has to fade.
SETTLE = 0.02
MDEG = 180_000 / math.pi  # unit: millidegrees per radian


class Mechanism:
    """Angles are absolute from hanging down once marked, in radians."""

    def __init__(self, setup, start=0.0):
        values = setup["values"]
        _, self.b, self.d, _, self.h = hardware.mechanics(setup["kind"], values)
        self.controller = setup.get("controller")
        self.linked = setup["kind"] == hardware.PENDULUM
        self.damping = 0.0
        if self.linked:
            floor = 2 * SETTLE * math.sqrt(self.h * self.d)
            self.damping = max(values["hinge_damping_nm_s"], floor)
        self.rotor_counts = int(values["rotor_counts"])
        self.counts = self.rotor_counts * values["gear"]
        self.shaft = self.link = start
        self.link_rate = self.speed = 0.0
        self.marked = False
        self.last = None
        self.split = None  # parts of the disturbance estimate during a run

    def mark(self, angle):
        """Everything rests in one line at this angle from hanging down."""
        self.shaft = angle
        # Off the upright, a free link hangs whatever the lower one does.
        self.link = angle if abs(angle) == math.pi else 0.0
        self.link_rate = 0.0
        self.marked = True

    def update(self, sample):
        """Fields to store with this report."""
        last, self.last = self.last, sample
        # A latched fault can repeat an old clock. Hold the last pose.
        if last is not None and "fault" not in (sample.state, last.state):
            dt = (sample.tick - last.tick) % 2**32 / TICKS_S
            driving = self.split and sample.state == "drive"
            self.advance(
                self.travel(last, sample, dt),
                dt,
                sample,
                (last.q + sample.q) / 2000 if driving else None,
            )
        return {
            "shaft_mdeg": round(self.shaft * MDEG),
            "link_mdeg": round(self.link * MDEG) if self.linked else None,
            "pose_marked": self.marked,
            "parts": self.split.parts()
            if self.split and sample.state == "drive"
            else None,
        }

    def travel(self, last, sample, dt):
        """Shaft motion since the last report. Rotor counts fall as it turns
        forward, and speed tells how many whole rotor turns went by."""
        moved = last.rotor - sample.rotor
        expected = (last.speed + sample.speed) / 2 / 60_000 * self.counts * dt
        moved += round((expected - moved) / self.rotor_counts) * self.rotor_counts
        return moved / self.counts * math.tau

    def advance(self, moved, dt, sample, amps=None):
        start = self.shaft
        self.shaft += moved
        if dt == 0 or not (self.linked or self.split):
            return
        speed = moved / dt
        if sample.upper_mdeg is not None and sample.state == "drive":
            # The board runs its own estimate in its pendulum modes.
            from_down = sample.learning or (
                self.controller is not None and sample.balance_design == self.controller
            )
            origin = 0.0 if from_down else math.pi
            link = origin + sample.upper_mdeg / MDEG
            self.link_rate = (link - self.link) / dt
            self.link, self.speed = link, speed
            return
        steps = max(1, math.ceil(dt / STEP_S))
        step = dt / steps
        accel = (speed - self.speed) / dt
        # Momentum about the hinge stays continuous when the shaft speed jumps.
        bend = start - self.link
        momentum = self.d * self.link_rate + self.b * math.cos(bend) * self.speed
        rate = 0.0
        for i in range(steps):
            shaft = start + speed * i * step
            if self.linked:
                bend = shaft - self.link
                rate = (momentum - self.b * math.cos(bend) * speed) / self.d
                momentum += step * (
                    self.b * math.sin(bend) * speed * rate
                    - self.h * math.sin(self.link)
                    + self.damping * (speed - rate)
                )
                # Moving with the new rate keeps a free swing from gaining energy.
                rate = (momentum - self.b * math.cos(bend) * speed) / self.d
                self.link += step * rate
            if amps is not None:
                self.split.step(shaft, speed, accel, self.link, rate, amps, step)
        if self.linked:
            bend = self.shaft - self.link
            self.link_rate = (momentum - self.b * math.cos(bend) * speed) / self.d
        self.speed = speed


def replay(run):
    """Add the pose and the disturbance parts to runs recorded without them."""
    samples = run["samples"]
    if not run["hardware"] or not samples:
        return
    first = samples[0]
    posed = first.get("shaft_mdeg") is not None
    if posed and "parts" in first:
        return
    upright = run["settings"]["mode"] == 7
    model = Mechanism(run["hardware"], math.pi if upright else 0.0)
    if posed:
        model.shaft = first["shaft_mdeg"] / MDEG
        # Hardware assigned later may have a link the recording did not.
        model.link = (first.get("link_mdeg") or 0) / MDEG
    model.split = disturbance.split(run["hardware"], run["settings"])
    for sample in samples:
        found = model.update(SimpleNamespace(**sample))
        # A recorded pose knew about marks and motion before the run.
        sample.update(found | {k: v for k, v in sample.items() if v is not None})

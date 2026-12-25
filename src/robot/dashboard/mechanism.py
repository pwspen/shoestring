"""Where the mounted hardware is right now, from every report, gates on or off.

The shaft is measured. The upper link has no sensor, so its angle is the
free swing that the measured shaft motion must have caused.
"""

import math

from robot.dashboard import hardware
from robot.dashboard.motor_policy import TICKS_S
from robot.firmware_limits import OUTPUT_COUNTS, ROTOR_COUNTS

STEP_S = 0.001
# Least damping ratio of the free link. A wrong starting angle has to fade.
SETTLE = 0.02
MDEG = 180_000 / math.pi  # unit: millidegrees per radian


class Mechanism:
    """Angles are absolute from hanging down once marked, in radians."""

    def __init__(self, setup):
        values = setup["values"]
        _, self.b, self.d, _, self.h = hardware.mechanics(setup["kind"], values)
        self.linked = setup["kind"] == hardware.PENDULUM
        self.damping = 0.0
        if self.linked:
            floor = 2 * SETTLE * math.sqrt(self.h * self.d)
            self.damping = max(values["hinge_damping_nm_s"], floor)
        self.shaft = self.link = 0.0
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
        expected = (last.speed + sample.speed) / 2 / 60_000 * OUTPUT_COUNTS * dt
        moved += round((expected - moved) / ROTOR_COUNTS) * ROTOR_COUNTS
        return moved / OUTPUT_COUNTS * math.tau

    def advance(self, moved, dt, amps=None):
        start = self.shaft
        self.shaft += moved
        if dt == 0 or not (self.linked or self.split):
            return
        speed = moved / dt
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

"""What the installed hardware should add to the LADRC disturbance estimate.

The firmware calls every acceleration its current does not explain a
disturbance. The hardware model predicts the parts of it from measured motion.
"""

import math

from robot import protocol
from robot.dashboard import hardware, motor_fields

TRACKING = tuple(m.wire for m in motor_fields.MODES.values() if "ladrc" in m.groups)
POLES = 3  # unit: equal observer poles, each a first order lag


class Disturbance:
    """Accelerations at the output shaft in rad/s², positive with rotation."""

    def __init__(self, setup, settings):
        terms = hardware.dynamics(setup)
        self.load, self.drag = hardware.load(terms), hardware.drag(terms)
        # The controller's inertia: the upper link hangs free and in line.
        self.inertia = self.load.resting_inertia
        assumed = settings["b0"] / protocol.scale("b0")
        self.excess = terms["nm_a"] / self.inertia - assumed
        # Equal once b0 comes from this hardware, apart from wire rounding.
        if math.isclose(self.excess + assumed, assumed, rel_tol=0.01):
            self.excess = 0.0
        self.bias = terms["bias_nm"]
        self.rate = math.tau * settings["observer"]
        names = ["friction"]
        if terms["gravity_nm"]:
            names.insert(0, "gravity")
        if self.load.linked:
            names.insert(1, "link")
        if self.excess or self.bias:
            names.append("motor")
        self.stages = {name: [0.0] * POLES for name in names}

    def step(self, shaft, speed, accel, link, link_rate, amps, dt):
        """Pass the torques of this instant through the observer's lag."""
        torque = {
            "gravity": -self.load.weight(shaft),
            "friction": -self.drag.torque(speed),
            # The fits count a positive bias as load on the motor.
            "motor": self.excess * self.inertia * amps - self.bias,
        }
        if self.load.linked:
            # Beyond the inertia already in the controller's gain.
            reaction = self.load.reaction(shaft, speed, accel, link, link_rate)
            torque["link"] = -reaction - self.load.relief * accel
        keep = math.exp(-self.rate * dt)
        for name, lag in self.stages.items():
            value = torque[name] / self.inertia
            for i in range(POLES):
                value = lag[i] = value + keep * (lag[i] - value)

    def parts(self):
        """In mrad/s², like the firmware's disturbance_mrad_s2."""
        return {name: round(lag[-1] * 1000) for name, lag in self.stages.items()}


def split(setup, settings):
    """None where the firmware estimates no disturbance to split."""
    if (
        settings.get("mode") not in TRACKING
        or not settings.get("b0")
        or not settings.get("observer")
    ):
        return None
    return Disturbance(setup, settings)

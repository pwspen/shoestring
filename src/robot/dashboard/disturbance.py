"""What the installed hardware should add to the LADRC disturbance estimate.

The firmware calls every acceleration its current does not explain a
disturbance. The hardware model predicts the parts of it from measured motion.
"""

import math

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
        self.bias = terms["bias_nm"]
        self.rate = math.tau * settings["observer"]
        names = ["friction"]
        if terms["gravity_nm"]:
            names.insert(0, "gravity")
        if self.load.linked:
            names.insert(1, "link")
        if self.bias:
            names.append("bias")
        self.stages = {name: [0.0] * POLES for name in names}

    def step(self, shaft, speed, accel, link, link_rate, dt):
        """Pass the torques of this instant through the observer's lag."""
        torque = {
            "gravity": -self.load.weight(shaft),
            "friction": -self.drag.torque(speed),
            # A positive bias is load on the motor.
            "bias": -self.bias,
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
    return Disturbance(setup, settings) if settings["mode"] in TRACKING else None

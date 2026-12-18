"""Locked-axis contributions in the forearm frame, kg m². Fold and roll at zero."""

import numpy as np

from robot.arm import bowden, parts

AXES = ("lift", "elbow", "roll", "pitch", "deviation")
# Pitch, deviation and common opening in degrees
POSES = {"pinch": (0, 0, 0), "open": (0, 0, 50), "tilt": (30, 30, 0)}


def measure(screen, angles):
    """Include tube and clamp because changing their length shifts inertia too."""
    links = screen.arm.links
    p, d, opening = np.radians(angles)
    forward = links["forearm"].length
    elbow = np.array([forward, 0, 0]) + links["elbow_hub"].end
    shoulder = elbow + [links["upper_arm"].length, 0, 0]
    pitch = bowden.rotation(p, 0)
    palm = bowden.rotation(p, d)
    x, y, z = np.eye(3)
    axes = np.array([y, y, x, -y, pitch @ z])
    origins = np.array([-shoulder, -elbow, *np.zeros((3, 3))])
    out = np.zeros(5)
    for name in ("forearm", "carrier", "hand", *screen.digits):
        solids = screen.bodies[name]
        offset = np.zeros(3)
        rotation = palm
        if name == "forearm":
            solids = [s for s in solids if s.name in screen.fork]
            offset[0] = -forward
            rotation = np.eye(3)
            count = 3
        elif name == "carrier":
            rotation = pitch
            count = 4
        else:
            count = 5
            if name in screen.digits:
                joint = screen.digits[name]
                offset = palm @ joint.at
                rotation = palm @ bowden.rotation(0, joint.axis[2] * opening)
        mass, com, tensor = parts.mass_properties(solids)
        r = rotation @ com + offset - origins[:count]
        v = np.cross(axes[:count], r)
        local = axes[:count] @ rotation
        out[:count] += (mass * v * v + (local @ tensor) * local).sum(axis=1)
    return out


# Last integrated hand, b0bf7a4, same axes and poses.
REFERENCE = {
    "pinch": (0.354292599, 0.074735452, 0.000271119, 0.000296482, 0.000296037),
    "open": (0.354073814, 0.074615784, 0.000293043, 0.000274623, 0.000296101),
    "tilt": (0.353050034, 0.074265697, 0.000342227, 0.000252353, 0.000296037),
}

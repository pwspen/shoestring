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


# Printed exits and cups, 4254133. Same axes, poses and scope.
REFERENCE = {
    "pinch": (0.318708027, 0.069221657, 0.000166582, 0.000247110, 0.000248635),
    "open": (0.318602366, 0.069163751, 0.000183452, 0.000236329, 0.000254724),
    "tilt": (0.317515598, 0.068789745, 0.000214512, 0.000212973, 0.000248635),
}


def upstream(screen):
    """Unchanged structure, roll drive and bank at the same zero fold and roll."""
    from robot.arm import metrics

    frames = metrics.Assembly(screen.arm).motions(0, 0)
    other = np.zeros(len(AXES))
    for name, solids in screen.bodies.items():
        if name in ("hand", "carrier", *screen.digits):
            continue
        if name == "forearm":
            solids = [s for s in solids if s.name not in screen.fork]
        tensor, _ = metrics.contribution(frames[name], parts.mass_properties(solids))
        other[:3] += np.diag(tensor)[1:4]
    return other

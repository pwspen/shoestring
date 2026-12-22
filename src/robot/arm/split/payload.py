"""Static wrist tension feasibility for a horizontal forearm and closed pinch."""

import numpy as np

from robot.arm import bowden, grasp, parts, tripod, wide_wrist
from robot.arm.split import check, shaft


def limits(arm, steps=20, *, include_roll=False, lag_deg=None):
    """Yield pitch, deviation, roll in degrees and limiting pinch mass in kg.

    Solve for a feasible common bias at every sampled pose and load. This
    ignores grasp friction, so even a feasible mass is only an upper bound.
    """
    bodies, hinges = tripod.assembly(arm)
    props = {k: parts.mass_properties(v)[:2] for k, v in bodies.items()}
    low, high = tripod.limits(arm)
    rolls = np.linspace(*arm.joints[arm.index["forearm_roll"]].range, 39)
    # Up in the unrolled forearm frame.
    phi = np.radians(rolls)
    up = np.array([np.zeros_like(phi), np.sin(phi), np.cos(phi)])
    spans = shaft.Spans(arm)
    # Gravity sees absolute wrist roll even when the bank follows perfectly.
    relative = phi if lag_deg is None else np.full_like(phi, np.radians(lag_deg))
    arms = np.array([spans.at(v)[1] for v in relative])
    drive = grasp.Drive(arm)
    rated = parts.torque_limits(arm, arm.joints[arm.index["forearm_roll"]])[0]
    for p, d in wide_wrist.poses(arm.wide_wrist, steps):
        path = tripod.route(arm, p, d)
        friction = wide_wrist.friction(arm, path)
        lo, hi = low * friction, high[::2] / friction
        pitch, side = np.degrees([p, d])
        pose = check.frames(arm, hinges, pitch=pitch, side=side)
        at, r = pose["thumb"]
        tip = at + r.apply(grasp.tip(arm.fingers))
        moments = []
        for i, hinge in enumerate(hinges):
            if hinge.name not in ("forearm_roll", "wrist_flex", "wrist_deviation"):
                continue
            origin = pose[hinge.child][0]
            axis = pose[hinge.parent][1].apply(hinge.axis)
            # Both wrist hinges are upstream of every digit.
            empty = np.zeros(3)
            for child in hinges[i:]:
                if child.child == "bank":
                    continue
                mass, centre = props[child.child]
                at, r = pose[child.child]
                empty += mass * (at + r.apply(centre) - origin)
            moments.append(np.cross(axis, [empty, tip - origin]) @ up * 9.81)

        # Columns of inv map the two torques and total pull to three
        # tensions. Each line bounds the same scalar total pull.
        inv = np.linalg.inv(np.vstack((-path.jac.T, np.ones(3))))
        unit = inv[:, 2, None]
        if np.any(unit <= 0):
            raise ValueError("wrist cannot maintain positive preload")
        gravity, load = moments[0]
        empty_n, per_kg = (inv[:, :2] @ arr for arr in np.stack(moments[1:], axis=1))
        lower, upper = (lo[:, None] - empty_n) / unit, (hi[:, None] - empty_n) / unit
        slope = -per_kg / unit
        if include_roll:
            # At each roll angle the torque demand is affine in mass and
            # common pull. Intersect the two drive bounds with the line bounds.
            hand = drive.bias(drive.pinch) * np.exp(
                arm.tripod.friction * bowden.loop(arm, p, d, jointed=True).wrap
            )
            jac = arms[:, :3] * friction
            gain = (jac @ unit).ravel()
            base = gravity + arms[:, 3:] @ hand + np.sum(jac * empty_n.T, axis=1)
            gradient = load + np.sum(jac * per_kg.T, axis=1)
            active = abs(gain) > 1e-12
            scale = np.where(active, gain, 1.0)
            start = (-np.sign(gain) * rated - base) / scale
            end = (np.sign(gain) * rated - base) / scale
            lower = np.vstack((lower, np.where(active, start, -np.inf)))
            upper = np.vstack((upper, np.where(active, end, np.inf)))
            slope = np.vstack((slope, -gradient / scale))
        # Every lower bound must be <= every upper bound. The first
        # crossing ends the connected feasible interval starting at zero.
        room = upper[None, :, :] - lower[:, None, :]
        loss = slope[:, None, :] - slope[None, :, :]
        bound = np.divide(room, loss, out=np.full_like(room, np.inf), where=loss > 0)
        capacity = bound.min(axis=(0, 1))
        capacity[room.min(axis=(0, 1)) < 0] = -np.inf
        if include_roll:
            # A zero moment arm gives an independent gravity constraint.
            for sign in (-1, 1):
                room = rated - sign * base
                fixed = np.divide(
                    room,
                    sign * gradient,
                    out=np.full_like(room, np.inf),
                    where=(sign * gradient > 0),
                )
                capacity = np.where(
                    active,
                    capacity,
                    np.minimum(capacity, np.where(room < 0, -np.inf, fixed)),
                )
        for roll, kg in zip(rolls, capacity, strict=True):
            yield pitch, side, roll, kg

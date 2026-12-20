"""Match SO-101 hand orientation in the arm's forearm frame."""

from math import atan2, copysign, hypot, pi, tau

from robot.robots import so101


def solve(pose: dict[str, float]) -> tuple[float, float, float]:
    """Intrinsic X, -Y, Z angles in radians, before the mechanical stops."""
    m = so101.Kinematics.wrist_orientation(pose)
    # Rx(roll) Ry(-flex) Rz(side). At gimbal lock the two outer
    # rotations coincide up to sign. Put their combined turn in roll.
    c = hypot(m[0, 0], m[0, 1])
    flex = atan2(-m[0, 2], c)
    if c < 1e-10:
        return atan2(m[2, 1], m[1, 1]), flex, 0.0
    roll = atan2(-m[1, 2], m[2, 2])
    side = atan2(-m[0, 1], m[0, 0])
    # Preserve the leader's turn across ±180° before clamping roll.
    aligned = so101.aligned("wrist_roll", pose["wrist_roll"])
    roll += tau * round((aligned - roll) / tau)
    # The leader bends slightly past 90°. Use the equivalent Euler branch
    # near pure flex there, avoiding a half-turn of both outer axes.
    if abs(roll - aligned) > pi / 2:
        roll -= copysign(pi, roll - aligned)
        flex = copysign(pi, flex) - flex
        side -= copysign(pi, side)
    return roll, flex, side

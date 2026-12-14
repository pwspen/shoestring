"""SO-101 new-calibration geometry shared by the leader and playground."""

import math
from functools import cache
from typing import TYPE_CHECKING

from robot.robots import so_arm

if TYPE_CHECKING:
    import newton

# At zero the arm faces +X. Inclinations from shoulder to elbow and elbow
# to wrist from the URDF's joint origins. The hand points horizontally and
# the jaw hinge leans 0.04868 rad below -Y. Forearm roll has no counterpart.
UPPER = math.atan2(0.11257, 0.028)
LOWER = math.atan2(0.0052, 0.1349)
# SO-101 angle = sign * big arm angle + offset (radians).
LIKE_ARM = {
    "shoulder_pan": (-1, 0.0),
    "shoulder_lift": (-1, UPPER),
    "elbow_flex": (1, LOWER - UPPER),
    "wrist_flex": (-1, -LOWER),
    "wrist_roll": (-1, math.pi / 2 + 0.0486795),
}
JAW_OPEN = 1.74533  # URDF upper limit, closed at zero


@cache
def model() -> "newton.Model":
    """Read-only geometry for forward kinematics. Each twin owns its state."""
    import newton

    builder = newton.ModelBuilder(up_axis=newton.Axis.Z)
    path = so_arm.fetch("SO101", "so101_new_calib.urdf")
    builder.add_urdf(str(path), floating=False, enable_self_collisions=False)
    return builder.finalize(device="cpu", skip_validation_inertia=True)

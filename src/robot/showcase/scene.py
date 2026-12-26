"""Record the simulator's own Rerun meshes, overlays and poses in frame order."""

import math

import newton
import numpy as np
import rerun as rr
import rerun.blueprint as rrb
from scipy.spatial.transform import Rotation

from robot.play.twin import Twin
from robot.robots.arm import ARM, ROBOT, ArmSim
from robot.robots.cable_view import CableView
from robot.robots.hand_demo import ease
from robot.showcase.motion import (
    DURATION,
    HIGH,
    LEADER,
    LEADER_PAN_LIMIT,
    LOW,
    LOWERED,
    REACH,
    RETURN,
    Routine,
)
from robot.stream import Bodies

FPS = 30
FRAMES = DURATION * FPS
VIEW = "Trio arm" if ARM.integrated else "Split arm"
BACKGROUND = (21, 30, 43)
VIEWER_EYE = (1, 0, 0)


def camera(t: float):
    """Eye, scaled forward vector, right and up in the simulator's world frame."""
    t %= DURATION

    def blend(start: float, arrive: float, leave: float, end: float) -> float:
        """Ease into a view, hold it, then ease back out."""
        return ease(
            max(
                0.0, min(1.0, (t - start) / (arrive - start), (end - t) / (end - leave))
            )
        )

    hand = blend(1.1, REACH, RETURN - 0.2, RETURN + 1.6)
    follow = blend(4.5, 5.65, 6.8, 8.2)
    rear = blend(9.3, LOW - 0.2, LOWERED - 0.25, 16.25)
    lift = blend(LOW, HIGH, HIGH, LOWERED)

    # Follow the wrist circle just enough to keep the cable loops in frame.
    eye = np.array([1.62, -0.28, 0.738]) + hand * np.array([-0.40, 0.065, -0.198])
    target = np.array([0.18, -0.114, 0.339]) + hand * np.array([0.57, -0.068, 0.087])
    target[1] -= 0.06 * hand * (1 - hand)
    target += follow * np.array([0, 0.014, 0.030])

    # Look across the coils at their longest, backing up for the high reach.
    eye += rear * (np.array([0.94, 0.075, 0.15]) - eye)
    target += rear * (np.array([0.0, 0.055, 0.19]) - target)
    eye += lift * np.array([0.33, -0.05, 0.262])
    target += lift * np.array([0, 0.02, 0.255])
    half_angle = 19 + 6 * (hand + rear) + 4 * hand * (1 - hand)
    if ARM.integrated:
        half_angle += 1.5 * hand  # Include both camera booms with roll parked.
    front = target - eye
    front /= np.linalg.norm(front)
    right = np.cross(front, [0, 0, 1])
    right /= np.linalg.norm(right)
    up = np.cross(right, front)
    return eye, front / math.tan(math.radians(half_angle)), right, up


def blueprint():
    view = rrb.Spatial3DView(
        name=VIEW,
        contents="/model/**",
        titlebar=False,
        line_grid=False,
        background=BACKGROUND,
        eye_controls=rrb.EyeControls3D(
            position=VIEWER_EYE, look_target=(0, 0, 0), eye_up=(0, 0, 1)
        ),
    )
    return rrb.Blueprint(view, collapse_panels=True)


def record(viewer: newton.viewer.ViewerRerun, indices: range):
    """Record the batch before seeking so capture speed never affects motion."""
    routine = Routine({j.name: j.range for j in ROBOT.joints})
    arm = ArmSim(ROBOT, solver="kinematic", targets=routine)
    twin = Twin(LEADER, pan_limit=LEADER_PAN_LIMIT)
    cables = CableView(arm.arm, arm.dof)
    viewer.set_model(arm.model)
    # Newton initializes a wall-clock timeline. Only the frame index is used here.
    rr.reset_time()
    rr.log("/", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
    bodies = Bodies(viewer)
    bodies.send_meshes()
    twin.send()
    stream = rr.get_global_data_recording()
    assert stream is not None
    for i in indices:
        t = i / FPS
        rr.set_time("frame", sequence=i)
        arm.send(routine(t))
        arm.pose()
        bodies.log(arm.state)
        cables.draw(arm.state, i == indices.start)
        if not ARM.integrated:
            arm.draw_balance(arm.state.joint_q.numpy())
        twin.draw(twin.from_sim(ROBOT, arm.goal))

        # Move both robots together relative to a fixed eye. This avoids
        # the interactive viewer's time-dependent camera smoothing.
        eye, front, right, up = camera(t)
        axes = Rotation.from_matrix(
            np.vstack((-front / np.linalg.norm(front), right, up))
        )
        rr.log(
            "/model",
            rr.Transform3D(
                translation=VIEWER_EYE - axes.apply(eye),
                quaternion=rr.Quaternion(xyzw=axes.as_quat()),
            ),
        )
        # Rerun can retain views of Newton's mutable pose arrays until flush.
        stream.flush(timeout_sec=15)
    rr.send_blueprint(blueprint())
    stream.flush(timeout_sec=15)

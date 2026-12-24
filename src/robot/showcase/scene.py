"""Record the simulator's own Rerun meshes, overlays and poses in frame order."""

import math

import newton
import numpy as np
import rerun as rr
import rerun.blueprint as rrb
from scipy.spatial.transform import Rotation

from robot.play.twin import Twin
from robot.robots.arm import ROBOT, ArmSim
from robot.robots.cable_view import CableView
from robot.robots.hand_demo import ease
from robot.showcase.motion import DURATION, LEADER, REACH, RETURN, Routine
from robot.stream import Bodies

FPS = 30
FRAMES = DURATION * FPS
VIEW = "Split arm"
BACKGROUND = (21, 30, 43)
VIEWER_EYE = (1, 0, 0)


def camera(t: float):
    """Eye, scaled forward vector, right and up in the simulator's world frame."""
    t %= DURATION
    weight = ease(
        max(0.0, min(1.0, (t - 1.1) / (REACH - 1.1), (RETURN + 1.6 - t) / 1.8))
    )
    eye = np.array([1.78, -0.22, 0.76]) + weight * np.array([-0.62, -0.06, -0.23])
    target = np.array([0.18, 0.016, 0.36]) + weight * np.array([0.62, -0.04, 0.042])
    target[1] += 0.42 * weight * (1 - weight)
    follow = ease(max(0.0, min(1.0, (t - 5.0) / 1.6, (8.2 - t) / 1.4)))
    target[2] += 0.063 * follow
    target[1] -= 0.015 * follow
    front = target - eye
    front /= np.linalg.norm(front)
    right = np.cross(front, [0, 0, 1])
    right /= np.linalg.norm(right)
    up = np.cross(right, front)
    return (
        eye,
        front / math.tan(math.radians(18.5 + 4 * weight + 3.5 * weight * (1 - weight))),
        right,
        up,
    )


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


def record(viewer: newton.viewer.ViewerRerun):
    """Record the take before seeking so capture speed never affects motion."""
    routine = Routine({j.name: j.range for j in ROBOT.joints})
    arm = ArmSim(ROBOT, solver="kinematic", targets=routine)
    twin = Twin(LEADER)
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
    for i in range(FRAMES):
        t = i / FPS
        rr.set_time("frame", sequence=i)
        arm.send(routine(t))
        arm.pose()
        bodies.log(arm.state)
        cables.draw(arm.state, i == 0)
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

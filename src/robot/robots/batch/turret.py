"""Gravity, modal damping, motor saturation and balance in motor coordinates."""

import math

import numpy as np
import warp as wp

from robot.arm import balance, stops
from robot.robots.arm import ARM, CUSHIONS, ROBOT
from robot.robots.damping import (
    DAMPING_RATIO,
    JOINT_TO_MOTOR,
    MODEL_PERIOD,
    STALE,
    VELOCITY_TIME,
    Inertia,
)
from robot.sim import STEPS

DT = STEPS["lox"]
PERIOD = round(MODEL_PERIOD / DT)
TRANSFORM = wp.constant(wp.mat33(*JOINT_TO_MOTOR.flat))
DRIVES = [j.actuator for j in ROBOT.joints[:3]]


@wp.struct
class Turret:
    paths: wp.array(dtype=wp.mat33)
    rotor: wp.mat33
    child: wp.vec3i
    axis: wp.array(dtype=wp.vec3)
    anchor: wp.array(dtype=wp.vec3)
    mass: wp.array(dtype=float)
    com: wp.array(dtype=wp.vec3)
    tensor: wp.array(dtype=wp.mat33)
    gravity: wp.vec3
    curves: wp.array2d(dtype=wp.vec2)
    springs: wp.array2d(dtype=float)
    stops: wp.array2d(dtype=float)
    limit: wp.vec2
    peak: wp.vec3
    continuous: wp.vec3


def spring_data(slide):
    b, s = slide.frame, slide.spring
    r = b.pulley
    fixed = (
        r * math.pi
        + math.hypot(b.spring_back - 2 * r, b.return_height - slide.height)
        + b.return_height
        - slide.bottom
        - s.cable
        - s.free
    )
    return [slide.radius, slide.phase, r, slide.height, fixed, s.initial, s.rate]


def parameters(model, n):
    ref = Inertia(ARM, model, closed=True, joints=n)
    if ref.path[:, 3:].any():
        raise ValueError("unexpected turret linkage")

    def upload(x, dtype=float):
        return wp.array(x, dtype=dtype, device=model.device)

    t = Turret()
    t.paths = upload(ref.path[:, :3].transpose(0, 2, 1).copy(), wp.mat33)
    t.rotor = wp.mat33(*ref.rotor.flat)
    t.child = wp.vec3i(*ref.child[:3])
    t.axis = upload(ref.axes[:3], wp.vec3)
    t.anchor = upload(ref.anchors[:3], wp.vec3)
    t.mass = upload(ref.mass)
    t.com = upload(ref.com, wp.vec3)
    t.tensor = upload(ref.tensor, wp.mat33)
    t.gravity = wp.vec3(*ref.gravity)
    t.curves = upload(np.array([a.torque_curve for a in DRIVES]), wp.vec2)
    t.peak = wp.vec3(*(a.peak for a in DRIVES))
    t.continuous = wp.vec3(*(a.continuous for a in DRIVES))
    t.springs = upload([spring_data(s) for s in balance.slides(ARM)])
    t.stops = upload(
        [
            [
                (-math.inf if isinstance(s, stops.ClosedLanding) else s.low),
                s.high,
                s.travel,
                s.radius,
                s.stroke,
                s.stiffness,
                s.damping,
            ]
            for s in CUSHIONS
        ]
    )
    t.limit = wp.vec2(model.joint_limit_ke.numpy()[2], model.joint_limit_kd.numpy()[2])
    return t


@wp.func
def dynamics(t: Turret, poses: wp.array(dtype=wp.transform), offset: int):
    axes = wp.mat33()
    moments = wp.mat33()
    for i in range(3):
        pose = poses[offset + t.child[i]]
        axis = wp.transform_vector(pose, t.axis[i])
        moment = wp.cross(wp.transform_point(pose, t.anchor[i]), axis)
        for j in range(3):
            axes[i, j] = axis[j]
            moments[i, j] = moment[j]
    mass = t.rotor
    hold = wp.vec3()
    for b in range(t.mass.shape[0]):
        pose = poses[offset + b]
        centre = wp.transform_point(pose, t.com[b])
        angular = t.paths[b] * axes
        linear = angular * wp.skew(centre) + t.paths[b] * moments
        local = angular * wp.quat_to_matrix(wp.transform_get_rotation(pose))
        mass += t.mass[b] * (linear * wp.transpose(linear)) + local * t.tensor[
            b
        ] * wp.transpose(local)
        hold -= t.mass[b] * (linear * t.gravity)
    return mass, hold


@wp.func
def spring(a: wp.array2d(dtype=float), i: int, q: float):
    x = a[i, 0] * wp.cos(q + a[i, 1])
    z = a[i, 0] * wp.sin(q + a[i, 1])
    r = a[i, 2]
    dx, dz = x + r, a[i, 3] - z
    d2 = dx * dx + dz * dz
    beta = wp.atan2(dx, dz) - wp.asin(r / wp.sqrt(d2))
    extension = wp.sqrt(d2 - r * r) - r * beta + a[i, 4]
    if extension < 0.0:
        return 0.0
    return (x * wp.cos(beta) + z * wp.sin(beta)) * (a[i, 5] + a[i, 6] * extension)


@wp.func
def cushion(a: wp.array2d(dtype=float), i: int, q: float, v: float):
    gap = q - a[i, 0]
    sign = 1.0
    if gap >= a[i, 2]:
        gap = a[i, 1] - q
        sign = -1.0
    if gap >= a[i, 2]:
        return 0.0
    angle = wp.max(0.0, gap)
    lever = a[i, 3] * wp.cos(angle)
    compression = a[i, 4] - a[i, 3] * wp.sin(angle)
    return (
        sign
        * lever
        * (a[i, 5] * compression + a[i, 6] * wp.max(0.0, -sign * v * lever))
    )


@wp.func
def drive(t: Turret, i: int, request: float, spin: float):
    top = t.peak[i]
    if request * spin > 0.0:
        speed = wp.abs(spin)
        top = wp.float32(0.0)
        for j in range(1, t.curves.shape[1]):
            b = t.curves[i, j]
            if speed <= b[0]:
                a = t.curves[i, j - 1]
                top = wp.lerp(a[1], b[1], (speed - a[0]) / (b[0] - a[0]))
                break
    return wp.clamp(request, -top, top)


@wp.struct
class Motion:
    valid: int
    tick: int
    position: wp.vec3
    previous: wp.vec3
    recent: wp.vec3
    velocity: wp.vec3
    acceleration: wp.vec3


@wp.kernel
def sample(
    goal: wp.array2d(dtype=float),
    tick: int,
    speed: wp.vec3,
    motion: wp.array(dtype=Motion),
):
    """CommandMotion's median filter, evaluated only on a new target."""
    w = wp.tid()
    m = motion[w]
    pos = TRANSFORM * wp.vec3(goal[w, 0], goal[w, 1], goal[w, 2])
    dt = float(tick - m.tick) * wp.static(DT)
    if m.valid != 0 and dt > 0.0 and dt < wp.static(STALE):
        slope = (pos - m.position) / dt
        target = wp.vec3()
        for i in range(3):
            if wp.abs(slope[i]) > speed[i]:
                slope[i] = 0.0
            a, b = m.previous[i], m.recent[i]
            target[i] = wp.clamp(slope[i], wp.min(a, b), wp.max(a, b))
        m.previous = m.recent
        m.recent = slope
        change = (1.0 - wp.exp(-dt / wp.static(VELOCITY_TIME))) * (target - m.velocity)
        m.velocity += change
        m.acceleration = change / dt
    else:
        m.previous = wp.vec3()
        m.recent = wp.vec3()
        m.velocity = wp.vec3()
        m.acceleration = wp.vec3()
    m.valid = 1
    m.tick = tick
    m.position = pos
    motion[w] = m


@wp.struct
class Feedback:
    tick: int
    mass: wp.mat33
    hold: wp.vec3
    damping: wp.mat33
    gain: float


@wp.kernel
def control(
    t: Turret,
    poses: wp.array(dtype=wp.transform),
    q: wp.array2d(dtype=float),
    v: wp.array2d(dtype=float),
    goal: wp.array2d(dtype=float),
    gain: wp.array(dtype=float),
    motion: wp.array(dtype=Motion),
    feedback: wp.array(dtype=Feedback),
    tau: wp.array2d(dtype=float),
):
    w = wp.tid()
    f = feedback[w]
    if f.tick % wp.static(PERIOD) == 0:
        m, h = dynamics(t, poses, w * t.mass.shape[0])
        f.mass = m
        f.hold = h
    if f.tick % wp.static(PERIOD) == 0 or gain[w] != f.gain:
        modes, values = wp.eig3(f.mass)
        gains = wp.vec3()
        for j in range(3):
            gains[j] = wp.static(2 * DAMPING_RATIO) * wp.sqrt(gain[w] * values[j])
        f.damping = modes * wp.diag(gains) * wp.transpose(modes)
        f.gain = gain[w]
    pos = wp.vec3(q[w, 0], q[w, 1], q[w, 2])
    vel = wp.vec3(v[w, 0], v[w, 1], v[w, 2])
    target = wp.vec3(goal[w, 0], goal[w, 1], goal[w, 2])
    spin = TRANSFORM * vel
    crank = pos[1] - pos[2]
    speed = vel[1] - vel[2]
    lift = spring(t.springs, 0, pos[1])
    fore = spring(t.springs, 1, crank)
    request = (
        f.hold
        + gain[w] * (TRANSFORM * (target - pos))
        - f.damping * spin
        - wp.vec3(0.0, lift + 0.5 * fore, -fore)
    )
    if f.tick - motion[w].tick < wp.static(round(STALE / DT)):
        effort = f.mass * motion[w].acceleration
        for j in range(3):
            effort[j] = wp.clamp(effort[j], -t.continuous[j], t.continuous[j])
        request += f.damping * motion[w].velocity + effort
    motor = wp.vec3()
    for j in range(3):
        motor[j] = drive(t, j, request[j], spin[j])
    on_crank = fore + cushion(t.stops, 3, crank, speed)
    penetration = wp.static(math.radians(ARM.drive.crank_min)) - crank
    if penetration > 0.0:
        on_crank += wp.max(0.0, t.limit[0] * penetration - t.limit[1] * speed)
    forces = wp.transpose(TRANSFORM) * motor + wp.vec3(0.0, lift + on_crank, -on_crank)
    for j in range(3):
        tau[w, j] = forces[j] + cushion(t.stops, j, pos[j], vel[j])
    f.tick += 1
    feedback[w] = f

"""Six winders across the passive bank and the three series-elastic drives."""

import math
from functools import cache

import numpy as np
import warp as wp

from robot.arm import tripod
from robot.arm.split import passive
from robot.robots.arm import ARM, HAND_RADII, ROBOT, SPANS, _wrist_map
from robot.robots.batch import hand
from robot.robots.batch.turret import DT

S = ARM.split
SERVO = ARM.motors["sts3215"]
COMPLIANCE = tripod.compliance(ARM)
DELAY = round(S.bank_delay / DT)
PITCH, SIDE = (int(j.range[1]) for j in ROBOT.joints[4:6])
DRIVES = [j.actuator for j in ROBOT.joints[3:6]]


@cache
def wrist_grid():
    return np.array(
        [
            [_wrist_map(p, d) for d in range(-SIDE, SIDE + 1)]
            for p in range(-PITCH, PITCH + 1)
        ],
        dtype=np.float32,
    )


@wp.struct
class Lines:
    spans: wp.array(dtype=wp.vec4)
    grid: wp.array3d(dtype=wp.vec2)
    wrist: wp.vec3
    hand: wp.vec3
    stiffness: wp.vec3
    peak: wp.vec3


def parameters(device):
    lines = Lines()
    lines.spans = wp.array(
        np.stack([SPANS.square, SPANS.dot, SPANS.cross, SPANS.rest], axis=1),
        dtype=wp.vec4,
        device=device,
    )
    lines.grid = wp.array(wrist_grid(), dtype=wp.vec2, device=device)
    lines.wrist = wp.vec3(*(np.array(ARM.bank.pitches[::2]) / 2))
    lines.hand = wp.vec3(*HAND_RADII)
    lines.stiffness = wp.vec3(*(a.stiffness for a in DRIVES))
    lines.peak = wp.vec3(*(a.peak for a in DRIVES))
    return lines


@wp.func
def span(data: wp.vec4, angle: float):
    c, s = wp.cos(angle), wp.sin(angle)
    length = wp.sqrt(data[0] + 2.0 * ((1.0 - c) * data[1] + s * data[2]))
    return length - data[3], (s * data[1] + c * data[2]) / length


@wp.struct
class Winders:
    tick: int
    inward: int
    drum: wp.vec3
    pulls: wp.vec3
    payout: wp.vec3
    horn: wp.vec3


@wp.kernel
def control(
    lines: Lines,
    q: wp.array2d(dtype=float),
    v: wp.array2d(dtype=float),
    goal: wp.array2d(dtype=float),
    history: wp.array2d(dtype=float),
    state: wp.array(dtype=Winders),
    tau: wp.array2d(dtype=float),
):
    w = wp.tid()
    f = state[w]
    bank = q[w, 14]
    speed = v[w, 14]
    roll = q[w, 3] - bank
    history[w, f.tick % wp.static(DELAY + 1)] = bank
    sensed = (
        q[w, 3]
        - history[w, wp.max(0, f.tick - wp.static(DELAY)) % wp.static(DELAY + 1)]
    )
    pos = hand.Hinges()
    vel = hand.Hinges()
    for i in range(8):
        pos[i] = q[w, 6 + i]
        vel[i] = v[w, 6 + i]
    mode, latch = hand.sequence(pos, goal[w, 6], goal[w, 8], goal[w, 7], f.inward)
    f.inward = latch
    thumb, pair, splay = float(goal[w, 6]), float(goal[w, 8]), float(goal[w, 7])
    if mode == 1:
        thumb = wp.max(0.0, thumb)
        pair = wp.max(0.0, pair)
    elif mode == 2:
        opening = wp.static(math.radians(ARM.fingers.release_open))
        thumb = wp.max(opening, thumb)
        pair = wp.max(opening, pair)
        splay = wp.static(hand.HAND.spread)
    command = hand.command(thumb, pair, splay, wp.static(COMPLIANCE))
    if f.tick == 0:
        f.horn = wp.vec3(q[w, 3], q[w, 4], q[w, 5])
        f.drum = hand.command(pos[0], pos[2], pos[1], wp.static(COMPLIANCE))
    f.tick += 1
    travel = hand.travel(pos)
    delta = wp.vec2(goal[w, 4] - f.horn[1], goal[w, 5] - f.horn[2])
    pitch = wp.clamp(
        int(wp.rint(wp.degrees(q[w, 4]))), -wp.static(PITCH), wp.static(PITCH)
    )
    side = wp.clamp(
        int(wp.rint(wp.degrees(q[w, 5]))), -wp.static(SIDE), wp.static(SIDE)
    )
    scale = wp.float32(1.0)
    reaction = wp.float32(0.0)
    preload = wp.float32(0.0)
    step = wp.static(SERVO.speed * DT)
    for i in range(3):
        extra, lever = span(lines.spans[i], roll)
        target, arm = span(lines.spans[i], sensed)
        radius = lines.wrist[i]
        advance = wp.clamp(target - f.payout[i], -step * radius, step * radius)
        f.payout[i] += advance
        tension = wp.max(
            0.0,
            wp.static(ARM.tripod.pretension)
            + (extra - f.payout[i]) / wp.static(COMPLIANCE),
        )
        reaction += lever * tension
        preload += arm * wp.static(ARM.tripod.pretension)
        winding = wp.dot(
            lines.grid[pitch + wp.static(PITCH), side + wp.static(SIDE), i], delta
        )
        available = wp.max(0.0, step - wp.abs(advance / radius))
        scale = wp.min(scale, available / wp.max(wp.abs(winding), 1.0e-15))

        # Hand lines can go slack. Limit winding by both speed and stall.
        payout, moment = span(lines.spans[i + 3], roll)
        offset, sensed_arm = span(lines.spans[i + 3], sensed)
        preload += sensed_arm * f.pulls[i]
        length = travel[i] - payout
        limit = step * lines.hand[i]
        drum = f.drum[i] + wp.clamp(command[i] - offset - f.drum[i], -limit, limit)
        pull = wp.clamp(
            (drum - length) / wp.static(COMPLIANCE),
            0.0,
            wp.static(SERVO.continuous) / lines.hand[i],
        )
        f.pulls[i] = pull
        f.drum[i] = wp.min(drum, length + pull * wp.static(COMPLIANCE))
        reaction += moment * pull
    limits = wp.vec3(
        wp.static(DRIVES[0].speed * DT),
        wp.abs(delta[0]) * scale,
        wp.abs(delta[1]) * scale,
    )
    for j in range(3):
        target_angle = goal[w, 3 + j]
        if j == 0:
            target_angle += preload / lines.stiffness[j]
        horn = f.horn[j] + wp.clamp(target_angle - f.horn[j], -limits[j], limits[j])
        effort = lines.stiffness[j] * (horn - q[w, 3 + j])
        if wp.abs(effort) > lines.peak[j]:
            effort = wp.clamp(effort, -lines.peak[j], lines.peak[j])
            horn = q[w, 3 + j] + effort / lines.stiffness[j]
        f.horn[j] = horn
        tau[w, 3 + j] = effort
    tau[w, 3] -= reaction
    tau[w, 14] = (
        reaction
        - wp.static(passive.damping(ARM) + S.bank_drag) * speed
        - wp.static(S.wire_rate) * bank
        - wp.static(S.bank_friction) * wp.tanh(speed / wp.static(S.friction_speed))
    )
    fingers = hand.forces(pos, vel, f.pulls)
    for i in range(8):
        tau[w, 6 + i] = fingers[i]
    state[w] = f

"""Device counterpart of grasp.Drive, in grasp.AXES order."""

import math

import warp as wp

from robot.robots.arm import ARM, HAND

F = ARM.fingers
Hinges = wp.types.vector(length=8, dtype=wp.float32)


@wp.func
def centre(a: float, b: float):
    return wp.vec2(
        wp.static(F.proximal) * wp.cos(a) + wp.static(F.distal) * wp.cos(a - b),
        wp.static(F.proximal) * wp.sin(a) + wp.static(F.distal) * wp.sin(a - b),
    )


@wp.func
def forces(q: Hinges, v: Hinges, pulls: wp.vec3):
    tau = -wp.static(F.damping) * v
    for n in range(3):
        i, j = 2 * n, 5 + n
        force = pulls[1] * 0.5
        preload = wp.static(F.pair_preload)
        if n == 0:
            force = pulls[0]
            preload = wp.static(F.preload)
        tau[i] += wp.static(F.knuckle) * (
            preload + wp.static(F.gradient) * (wp.static(HAND.open) - q[i]) - force
        )
        tau[j] += wp.static(F.knuckle) * (
            force - preload - wp.static(F.gradient / HAND.ratio) * q[j]
        )
    compression = wp.static(F.tail) * (wp.sin(q[1]) + wp.sin(q[3]))
    net = pulls[2] * 0.5 - wp.static(F.compression) - wp.static(F.rate) * compression
    match = wp.static(F.synchronizer) * (q[1] - q[3])
    tau[1] += net * wp.static(F.tail) * wp.cos(q[1]) - match
    tau[3] += net * wp.static(F.tail) * wp.cos(q[3]) + match

    # Project each split pad's normal force onto the five moving hinges.
    thumb = centre(q[0], q[5])
    x, y = thumb[0], thumb[1]
    for n in range(2):
        i, j, k = 2 + 2 * n, 6 + n, 1 + 2 * n
        other = centre(q[i], q[j])
        u, w = other[0], other[1]
        c, s = wp.cos(q[k]), wp.sin(q[k])
        dx = (
            x
            + wp.static(F.setback)
            - (u + wp.static(F.setback)) * c
            - wp.static(F.lane) * s
        )
        dy = wp.static(2 * F.offset) + y + w
        z = (u + wp.static(F.setback)) * s + wp.static(F.lane) * (1.0 - c)
        dist = wp.length(wp.vec3(dx, dy, z))
        if dist > 0.0 and dist < wp.static(2 * F.radius):
            along = -c * dx + s * z
            jac = Hinges()
            jac[0] = -y * dx + x * dy
            jac[5] = wp.static(F.distal) * (
                wp.sin(q[0] - q[5]) * dx - wp.cos(q[0] - q[5]) * dy
            )
            jac[i] = -w * along + u * dy
            jac[j] = wp.static(F.distal) * (
                wp.sin(q[i] - q[j]) * along - wp.cos(q[i] - q[j]) * dy
            )
            jac[k] = (z - wp.static(F.lane)) * dx + (x + wp.static(F.setback) - dx) * z
            normal = jac / dist
            load = wp.static(F.contact) * (wp.static(2 * F.radius) - dist) - wp.static(
                F.pad_loss
            ) * wp.dot(normal, v)
            tau += normal * wp.max(0.0, load)
    return tau


@wp.func
def travel(q: Hinges):
    return wp.vec3(
        wp.static(HAND.open) - q[0] + q[5],
        wp.static(HAND.open) + 0.5 * (q[6] + q[7] - q[2] - q[4]),
        0.0,
    ) * wp.static(F.knuckle) + wp.vec3(
        0.0, 0.0, wp.static(F.tail / 2) * (wp.sin(q[1]) + wp.sin(q[3]))
    )


@wp.func
def sequence(q: Hinges, thumb: float, pair: float, splay: float, inward: int):
    # Select the winding sequence using the actual finger positions.
    mode = 0
    latch = inward
    if wp.min(thumb, pair) < 0.0:
        if wp.min(q[1], q[3]) < wp.static(math.radians(F.curl_splay)):
            mode = 1
        else:
            latch = 1
    elif inward != 0:
        if wp.min(wp.min(q[0], q[2]), q[4]) >= 0.0 and wp.max(
            wp.max(q[5], q[6]), q[7]
        ) <= wp.static(HAND.bend):
            latch = 0
        elif splay < wp.static(HAND.spread):
            mode = 2
    return mode, latch


@wp.func
def curl(angle: float, preload: float, compliance: float):
    """Tendon excursion and spring bias through the root stop."""
    travel_angle = (wp.static(HAND.open) - angle) * wp.static(1 + HAND.ratio)
    if angle < 0.0:
        travel_angle = wp.static(HAND.open + HAND.bend) + angle * wp.static(
            (math.radians(F.limit) - HAND.bend - HAND.closed) / HAND.closed
        )
    force = preload + wp.static(F.gradient) * (
        wp.min(travel_angle, wp.static(HAND.stop)) / wp.static(1 + HAND.ratio)
        + wp.max(0.0, travel_angle - wp.static(HAND.stop)) / wp.static(HAND.ratio)
    )
    return wp.static(F.knuckle) * travel_angle, compliance * force


@wp.func
def command(thumb: float, pair: float, splay: float, compliance: float):
    a, u = curl(thumb, wp.static(F.preload), compliance)
    b, v = curl(pair, wp.static(F.pair_preload), compliance)
    c = wp.static(F.tail) * wp.sin(splay)
    gap = wp.max(
        wp.abs(wp.static(float(HAND.pinch[0])) - a),
        wp.abs(wp.static(float(HAND.pinch[1])) - b),
    )
    seat = wp.max(0.0, wp.static(F.seat) - c - gap)
    return wp.vec3(
        a + u + seat,
        b + 2.0 * v + seat,
        c + 2.0 * compliance * (wp.static(F.compression) + wp.static(2 * F.rate) * c),
    )

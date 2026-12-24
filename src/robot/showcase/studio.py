"""Headless studio lighting and pinhole camera using Warp's mesh ray queries."""

import math

import numpy as np
import warp as wp
from scipy.ndimage import gaussian_filter

from robot.robots.hand_demo import ease
from robot.showcase.motion import DURATION, REACH, RETURN
from robot.showcase.scene import Scene


def camera(t: float):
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


@wp.kernel
def floor_shadow(mesh: wp.uint64, shadow: wp.array2d(dtype=float)):
    # A two-metre square on the worktop, shared by all subpixel samples.
    i, j = wp.tid()
    size = shadow.shape[0]
    p = wp.vec3(
        (float(j) + 0.5) * 2.0 / float(size) - 0.7,
        (float(i) + 0.5) * 2.0 / float(size) - 0.7,
        0.0,
    )
    seed = wp.rand_init(i * size + j)
    total = wp.float32(0.0)
    for k in range(64):
        light = wp.normalize(
            wp.vec3(0.4, -0.45, 1.0) + 0.83 * wp.sample_unit_sphere_surface(seed)
        )
        hit = wp.mesh_query_ray(mesh, p, light, 1.5)
        if hit.result:
            total += wp.exp(-hit.t * 2.5)
    shadow[i, j] = total / 64.0


@wp.func
def backdrop(shadow: wp.Texture2D, eye: wp.vec3, ray: wp.vec3, x: float, y: float):
    halo = wp.exp(-0.75 * x * x - 1.8 * y * y)
    color = wp.vec3(0.002, 0.005, 0.014) + halo * wp.vec3(0.026, 0.062, 0.105)
    if ray[2] < -0.01:
        p = eye - ray * (eye[2] / ray[2])
        spot = wp.length_sq(p - wp.vec3(0.25, 0.24, 0.0))
        color += wp.vec3(0.09, 0.111, 0.13) * wp.exp(-1.65 * spot)
        uv = wp.vec2(p[0] + 0.7, p[1] + 0.7) * 0.5
        if uv[0] > 0.0 and uv[0] < 1.0 and uv[1] > 0.0 and uv[1] < 1.0:
            color *= wp.exp(-2.7 * wp.texture_sample(shadow, uv, dtype=float))
    return color


@wp.func
def shade(
    mesh: wp.uint64,
    colors: wp.array(dtype=wp.vec3),
    shadow: wp.Texture2D,
    eye: wp.vec3,
    ray: wp.vec3,
    x: float,
    y: float,
    seed: wp.uint32,
):
    hit = wp.mesh_query_ray(mesh, eye, ray, 5.0)
    if not hit.result:
        return backdrop(shadow, eye, ray, x, y)
    n = wp.normalize(wp.mesh_eval_velocity(mesh, hit.face, hit.u, hit.v))
    if wp.dot(n, ray) > 0.0:
        n = -n
    p = eye + ray * hit.t + 0.00008 * n
    ambient = 0.25 + n[2] * 0.09
    occlusion = wp.mesh_query_ray(
        mesh, p, wp.normalize(n + wp.sample_unit_sphere_surface(seed)), 0.08
    )
    if occlusion.result:
        ambient *= 1.0 - 0.87 * wp.exp(-40.0 * occlusion.t)
    key = wp.normalize(
        wp.vec3(0.65, -0.75, 1.0) + 0.42 * wp.sample_unit_sphere_surface(seed)
    )
    rim = wp.normalize(wp.vec3(-0.45, 0.78, 0.6))
    diffuse = 1.25 * wp.max(wp.dot(n, key), 0.0)
    if diffuse > 0.0 and wp.mesh_query_ray_anyhit(mesh, p, key, 1.5):
        diffuse = 0.0
    edge = wp.max(wp.dot(n, rim), 0.0)
    albedo = colors[hit.face]
    linear = wp.cw_mul(albedo, albedo)
    light = (
        wp.vec3(0.8, 0.92, 1.12) * ambient
        + wp.vec3(1.0, 0.92, 0.8) * diffuse
        + wp.vec3(0.33, 0.65, 0.96) * edge
    )
    reflected = ray - 2.0 * wp.dot(ray, n) * n
    shine = wp.pow(
        wp.max(0.0, wp.dot(reflected, wp.normalize(wp.vec3(0.65, -0.75, 1.0)))), 12.0
    )
    strip = wp.pow(wp.max(0.0, wp.dot(reflected, rim)), 20.0)
    fresnel = wp.pow(1.0 + wp.dot(n, ray), 4.0)
    gloss = (
        wp.vec3(0.95, 1.31, 1.65) * strip
        + wp.vec3(0.75, 0.68, 0.5) * shine
        + wp.vec3(0.19, 0.28, 0.4) * fresnel
    )
    return wp.cw_mul(linear, light) + gloss * (ambient + 0.2 * diffuse)


@wp.kernel
def render(
    mesh: wp.uint64,
    colors: wp.array(dtype=wp.vec3),
    shadow: wp.Texture2D,
    eye: wp.vec3,
    front: wp.vec3,
    right: wp.vec3,
    up: wp.vec3,
    side: int,
    phase: int,
    pixels: wp.array2d(dtype=wp.vec3),
):
    i, j = wp.tid()
    h, w = pixels.shape[0], pixels.shape[1]
    seed = wp.rand_init(i * w + j, phase)
    color = wp.vec3()
    for sample in range(side * side):
        x = (
            2.0 * (float(j) + (float(sample % side) + wp.randf(seed)) / float(side))
            - float(w)
        ) / float(h)
        y = 1.0 - 2.0 * (
            float(i) + (float(sample // side) + wp.randf(seed)) / float(side)
        ) / float(h)
        ray = wp.normalize(front + right * x + up * y)
        color += shade(mesh, colors, shadow, eye, ray, x, y, seed)
    pixels[i, j] += color / float(side * side)


@wp.kernel
def develop(
    light: wp.array2d(dtype=wp.vec3), exposures: int, pixels: wp.array3d(dtype=wp.uint8)
):
    i, j = wp.tid()
    for k in range(3):
        c = light[i, j][k] / float(exposures)
        pixels[i, j, k] = wp.uint8(
            255.0 * wp.sqrt(wp.min(1.0, c / (0.74 + 0.55 * c))) + 0.5
        )


def frame(
    scene: Scene, t: float, height: int = 1080, side: int = 3, shutter: float = 0.0
) -> np.ndarray:
    """Integrate the moving geometry in linear light before tone mapping."""
    scene.place(t)
    scene.mesh.refit()
    grid = wp.empty((320, 320), dtype=float)
    wp.launch(floor_shadow, grid.shape, inputs=[scene.mesh.id, grid])
    shadow = wp.Texture2D(gaussian_filter(grid.numpy(), 1.0), normalized_coords=True)
    width = height * 16 // 9
    light = wp.zeros((height, width), dtype=wp.vec3)
    # Sample the midpoint first so the soft floor shadow needs one pass.
    phases = (0, -2, -1, 1, 2) if shutter else (0,)
    for phase in phases:
        at = t + phase * shutter / 5
        if phase:
            scene.place(at)
            scene.mesh.refit()
        wp.launch(
            render,
            light.shape,
            inputs=[
                scene.mesh.id,
                scene.colors,
                shadow,
                *(wp.vec3(*v) for v in camera(at)),
                side,
                phase,
                light,
            ],
        )
    pixels = wp.empty((height, width, 3), dtype=wp.uint8)
    wp.launch(develop, light.shape, inputs=[light, len(phases), pixels])
    return pixels.numpy()

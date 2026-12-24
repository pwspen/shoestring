"""Geometrical visibility of a sampled patch. No assumed field of view or depth of field."""

import numpy as np

from robot.arm import catalog
from robot.arm.split import check
from robot.arm.vision.model import Pose, point
from robot.arm.vision.mounts import X, Y, Z, bar


def patch(study, advance=0):
    grid = np.linspace(-0.5, 0.5, 9) * study.v.patch
    return np.array(
        [study.pinch + advance * X + y * Y + z * Z for y in grid for z in grid]
    )


def clear(start, targets, obstacles):
    """Cull each sight segment against the part box before the triangle query."""
    lo, hi = np.minimum(start, targets), np.maximum(start, targets)
    mask = np.ones(len(targets), dtype=bool)
    for _, shape in obstacles:
        bounds = np.array(shape.bounding_box())
        possible = (
            mask & (lo <= bounds[3:]).all(axis=1) & (hi >= bounds[:3]).all(axis=1)
        )
        for i in np.flatnonzero(possible):
            if shape.ray_cast(start, targets[i]):
                mask[i] = False
    return mask


def cone(eye, axis, targets):
    rays = targets - eye
    cosine = rays @ axis / np.linalg.norm(rays, axis=1)
    return 2 * np.degrees(np.arccos(np.clip(cosine.min(), -1, 1)))


def stereo(study, distance, pose, advance=0):
    cams = study.pair(distance)
    targets = patch(study, advance)
    obstacles = study.placed(pose, study.fingers(pose), study.hand)
    seen = np.ones(len(targets), dtype=bool)
    for cam, other in zip(cams, reversed(cams), strict=True):
        seen &= clear(cam.eye, targets, obstacles + other.shapes())
    return int(seen.sum()), cone(cams[0].eye, cams[0].axis, targets)


def depth_view(study, cam, pose, advance):
    f = study.frames(pose)
    targets = point(f["hand"], patch(study, advance))
    start = point(f["forearm"], cam.eye)
    axis = f["forearm"][1].apply(cam.axis)
    obstacles = study.placed(pose, f, ["forearm", "carrier", *study.hand])
    for m in study.pair(study.v.working):
        obstacles += check.transform(m.shapes(), f["hand"])
    obstacles += study.routes(pose, f)
    low, high = catalog.load().cameras.depth_range
    ranges = np.linalg.norm(targets - start, axis=1)
    visible = clear(start, targets, obstacles)
    return int((visible & (ranges >= low) & (ranges <= high)).sum()), cone(
        start, axis, targets
    )


def post_gaps(study, station, cam):
    """Compare a radial stem fixed to the tube with the rolling boom against all six spans."""
    x, r, _ = station
    radial = (cam.eye - x * X) / r
    post = [
        ("post", bar(x * X + study.arm.tube.outer / 2 * radial, cam.eye, study.v.rib))
    ]
    fixed = []
    rolling = []
    roll = study.arm.joints[study.arm.index["forearm_roll"]].range
    for angle in np.linspace(*roll, 39):
        pose = Pose(roll=angle)
        f = study.frames(pose)
        lines = study.routes(pose, f)[:6]
        root = (f["forearm"][0], f["elbow_hub"][1])
        for group, frame, result in [
            (post, root, fixed),
            (cam.shapes(), f["forearm"], rolling),
        ]:
            gap, k, l = check.gap(check.transform(group, frame), lines, 0.02)
            result.append((gap, angle, k, l))
    return min(fixed), min(rolling)

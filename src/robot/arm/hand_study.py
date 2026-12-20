"""Standalone split-pad tool and an ideal quasi-static wrap around a fixed dowel."""

import json
from math import cos, sin
from pathlib import Path

import numpy as np
import trimesh
from scipy.optimize import minimize

from robot.arm import bowden, cad, fingers, grasp, mesh, spec, tripod, wide_wrist
from robot.arm.bank.detail import strand
from robot.arm.finger import study as finger_study


def wrap(arm):
    """Minimize spring energy subject to rigid cylinder contact in the curl plane.

    The dowel is fixed across all lanes. Each link is bounded by a capsule.
    Mirror symmetry between the pair's branches leaves two planar solves.
    """
    drive = grasp.Drive(arm)
    f = arm.fingers
    x, r = f.sample
    compliance = tripod.compliance()
    drum = drive.command(0, 0, 0, compliance)

    def gap(angles):
        a, b = angles
        p = np.array([-x, f.offset])
        out = []
        for length, angle in ((f.proximal, a), (f.distal, a - b)):
            u = np.array([cos(angle), sin(angle)])
            nearest = p + u * np.clip(-p @ u, 0, length)
            out.append(np.linalg.norm(nearest) - f.radius - r)
            p += length * u
        return np.array(out)

    q = drive.pose(0, 0, 0)
    for port, count in enumerate((1, 2)):

        def energy(angles, port=port, count=count):
            a, b = angles
            turns = drive.open - a
            preload = f.preload if port == 0 else f.pair_preload
            spring = f.knuckle * (
                preload * (turns + b) + f.gradient * (turns**2 + b**2 / drive.ratio) / 2
            )
            stretch = max(0, drum[port] - f.knuckle * (turns + b))
            return count * spring + stretch**2 / (2 * compliance)

        result = minimize(
            energy,
            [drive.open, 0],
            method="SLSQP",
            bounds=((0, drive.open), (0, np.radians(f.limit))),
            constraints={"type": "ineq", "fun": gap},
            options={"ftol": 1e-12},
        )
        if not result.success or min(gap(result.x)) < -1e-7:
            raise spec.SpecError("cannot wrap sample")
        q[port * 2], q[5 + port] = result.x
    q[4], q[7] = q[2], q[6]
    pulls = (drum - drive.travel(q)) / compliance
    if np.any(pulls > tripod.limits(arm)[1][1::2][tripod.FINGER_ORDER]):
        raise spec.SpecError("sample exceeds continuous line force")
    return q, pulls


def sensing(arm, pulls):
    """Worst capstan estimate for return, free closure and loaded wrap."""
    loops = [
        bowden.loop(arm, *p, jointed=True) for p in wide_wrist.poses(arm.wide_wrist, 16)
    ]
    radii = np.min([loop.bends for loop in loops], axis=0)
    if np.any(radii < arm.tripod.bend):
        raise spec.SpecError("hand outlet exceeds housing bend limit")
    factor = np.exp(arm.tripod.friction * np.max([loop.wrap for loop in loops], axis=0))
    drive = grasp.Drive(arm)
    lo, hi = tripod.limits(arm)
    high = hi[1::2][tripod.FINGER_ORDER]
    low_load = drive.bias(np.zeros(3)) / factor
    high_load = np.maximum(drive.bias(drive.pinch), pulls) * factor
    fist = drive.bias(drive.stroke) * factor
    # From open at nominal preload, including the moving idler under load.
    takeup = drive.stroke + tripod.compliance() * (fist - drive.bias(np.zeros(3)))
    reserve = arm.bank.pull / 2 - takeup
    if min(reserve) < 0:
        raise spec.SpecError("fist exceeds bank winding travel")
    return {
        "min_bend_mm": (1000 * radii).tolist(),
        "return_N": low_load.tolist(),
        "winding_N": high_load.tolist(),
        "fist_winding_N": fist.tolist(),
        "fist_continuous_margin_N": (high - fist).tolist(),
        "fist_drum_mm": (1000 * takeup).tolist(),
        "fist_reserve_mm": (1000 * reserve).tolist(),
        "margin_N": np.minimum(low_load - lo, high - high_load).tolist(),
    }


def guides(arm, q):
    """Moving envelopes outside the rigid tree. The free sheave rides on the pair lead."""
    f = arm.fingers
    _, pull, _ = grasp.Drive(arm).travel(q)
    pivot = f.station - f.setback
    a = q[1]
    x = pivot - f.tail * cos(a)
    half = grasp.spring_span(f, a) / 2
    yield fingers.tube(
        arm,
        "compression",
        f.return_od / 2,
        f.return_od / 2 - f.return_wire,
        2 * half,
        (x, -f.offset, 0),
        "steel",
        "z",
    )
    at = (f.station - f.knuckle / 2 - pull, -f.lane, 0)
    r = arm.tripod.cord_bend
    yield fingers.tube(
        arm, "equalizer", r - arm.tendon.line / 2, f.pin / 2, f.rib, at, "acetal", "y"
    )


def view(arm, bodies, hinges, q, path, dowel=False):
    scene = trimesh.Scene()
    f = arm.fingers
    frames = grasp.transforms(hinges, q)
    for name, solids in bodies.items():
        at, turn = frames[name]
        for part in mesh.meshes(arm, solids):
            obj = trimesh.Trimesh(
                turn.apply(part.vertices) + at,
                part.indices.reshape(-1, 3),
                process=False,
            )
            obj.visual.face_colors = trimesh.visual.color.hex_to_rgba(
                arm.materials[part.material].color
            )
            scene.add_geometry(obj, node_name=name + "." + part.material)
    for part in guides(arm, q):
        if part.name == "compression":
            length = part.size[2] - f.return_wire
            angle = np.linspace(0, 2 * np.pi * f.return_turns, 241)
            radius = (f.return_od - f.return_wire) / 2
            path_points = part.at + np.column_stack(
                (
                    radius * np.cos(angle),
                    radius * np.sin(angle),
                    np.linspace(-length / 2, length / 2, len(angle)),
                )
            )
            shape = strand(path_points, f.return_wire / 2)
        else:
            shape = mesh._solid(part)
            # Bight and two equal-tension legs leading toward the root guides.
            r = arm.tripod.cord_bend
            theta = np.linspace(0, np.pi, 33)
            arc = part.at + np.column_stack(
                (-r * np.sin(theta), np.zeros_like(theta), r * np.cos(theta))
            )
            end = f.station
            cord = strand(
                np.vstack(([end, *arc[0, 1:]], arc, [end, *arc[-1, 1:]])),
                arm.tendon.line / 2,
            ).to_mesh()
            line = trimesh.Trimesh(
                cord.vert_properties[:, :3], cord.tri_verts, process=False
            )
            line.visual.face_colors = trimesh.visual.color.hex_to_rgba(
                arm.materials["tendon"].color
            )
            scene.add_geometry(line, node_name="bight")
        m = shape.to_mesh()
        obj = trimesh.Trimesh(m.vert_properties[:, :3], m.tri_verts, process=False)
        obj.visual.face_colors = trimesh.visual.color.hex_to_rgba(
            arm.materials[part.material].color
        )
        scene.add_geometry(obj, node_name=part.name)
    if dowel:
        x, r = f.sample
        obj = trimesh.creation.cylinder(r, 2 * f.proximal)
        obj.apply_translation((f.station + x, 0, 0))
        scene.add_geometry(obj, node_name="fixed sample")
    scene.export(path)


def write(arm, folder):
    folder.mkdir(parents=True, exist_ok=True)
    script = cad.hand_script(arm)
    script.pop("printed")
    (folder / "hand.json").write_text(json.dumps(script, indent=1) + "\n")
    bodies, hinges = {"hand": []}, []
    fingers.install(arm, bodies, hinges)
    drive = grasp.Drive(arm)
    q, pulls = wrap(arm)
    view(
        arm,
        bodies,
        hinges,
        drive.pose(drive.closed, drive.closed, drive.spread),
        folder / "fist.glb",
    )
    view(arm, bodies, hinges, drive.pose(0, 0, 0), folder / "pinch.glb")
    view(
        arm,
        bodies,
        hinges,
        drive.pose(drive.open, drive.open, drive.spread),
        folder / "open.glb",
    )
    view(arm, bodies, hinges, q, folder / "wrap.glb", True)
    masses = {k: 1000 * sum(s.mass for s in group) for k, group in bodies.items()}
    return {
        "total_g": sum(masses.values()),
        "bank": sensing(arm, pulls),
        "mass_g": masses,
        "travel_mm": dict(zip(grasp.PORTS, drive.stroke * 1000, strict=True)),
        "wrap_deg": dict(zip(grasp.AXES, np.degrees(q), strict=True)),
        "wrap_N": dict(zip(grasp.PORTS, pulls, strict=True)),
    }


if __name__ == "__main__":
    output = Path("build/hand")
    results = write(spec.load(), output)
    results["fixture"] = finger_study.write(spec.active(), output / "finger")
    print(json.dumps(results, indent=2))

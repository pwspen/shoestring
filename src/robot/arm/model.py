"""The spec as a Newton rigid-body model: the assembly's bodies with mass,
centre and inertia summed from their solids and drawn as those solids fused
per material (mesh.py), except the provisional claw (claw.py) whose meshes
supply their own inertia and contact surfaces. `closed` keeps rod drives as real
loops, which only SolverKamino can step; the tree form lumps them for
SolverFeatherstone.
"""

# Newton types its arrays Optional/float32 and its vec and transform aliases
# loosely; the calls here follow its examples.
# pyright: reportOptionalMemberAccess=false, reportArgumentType=false

import math
from collections.abc import Callable

import newton
import warp as wp

from robot.arm import hubs, parts, spec
from robot.arm.mesh import meshes


def loop_q(arm: spec.Arm, q: dict[str, float]) -> dict[str, float]:
    """The mirrored jaw and the crank, pin and lug hinges posed for the chain's `q`."""
    out = {"opposite": q["gripper"]} if "gripper" in q else {}
    for i, j in enumerate(arm.joints):
        if j.drive:
            lift, fold = q[arm.joints[i - 1].name], q[j.name]
            # The crank stays parallel to the forearm, the rod to the upper arm.
            out[f"{j.name}_crank"] = lift - fold
            for i in range(2 * len(j.drive.pins)):
                tag = str(i + 1) if i else ""
                out[f"{j.name}_pin{tag}"] = fold
                out[f"{j.name}_lug{tag}"] = -fold
    return out


def initial_q(arm: spec.Arm, hinges: list[parts.Hinge]) -> list[float]:
    """Range centres for the chain; a rod drive's loop posed to match."""
    q = {h.name: math.radians(sum(h.range) / 2) if h.range else 0.0 for h in hinges}
    q |= loop_q(arm, q)
    return [q[h.name] for h in hinges]


def build(
    arm: spec.Arm | None = None,
    payload: float = 0.0,
    closed: bool = False,
    device: str = "cpu",
    extra: Callable[[newton.ModelBuilder], None] | None = None,
    *,
    three_finger=False,
) -> newton.Model:
    """The arm at its range centres, with `payload` kg at the fingertips;
    `extra` adds to the builder last, e.g. the sim's playground."""
    arm = arm or spec.load()
    if three_finger:
        from robot.arm import tripod

        if payload:
            raise ValueError("Tripod is a kinematic fit study without payload")
        bodies, hinges = tripod.assembly(arm, closed)
    else:
        bodies, hinges = parts.assembly(arm, closed, mounted=True)
    builder = newton.ModelBuilder(up_axis=newton.Axis.Z)
    if closed:
        newton.solvers.SolverKamino.register_custom_attributes(builder)
    visual = newton.ModelBuilder.ShapeConfig(density=0.0, has_shape_collision=False)
    ids: dict[str, int] = {}
    for name, solids in bodies.items():
        mass, com, tensor = parts.mass_properties(solids)
        # Retain the design's mass budget but distribute it over the
        # simulated claw. Newton sums the mesh inertias.
        is_claw = name in ("hand", "jaw", "opposite")
        shapes = meshes(arm, solids)
        if name == "forearm" and arm.bank.enabled:
            # A fit reference on the rolling link. No independent actuation
            # or inertial load until the hollow drive and mounts are defined.
            shapes.extend(arm.bank_model.visuals)
        if is_claw:
            density = mass / sum(part.volume for part in shapes)
            cfg = newton.ModelBuilder.ShapeConfig(
                density=density, has_shape_collision=False
            )
            ids[name] = builder.add_link(label=name)
        else:
            cfg = visual
            ids[name] = builder.add_link(
                mass=mass,
                com=wp.vec3(*com),
                inertia=wp.mat33(*(x for row in tensor for x in row)),
                label=name,
            )
        for part in shapes:
            builder.add_shape_mesh(
                ids[name],
                mesh=newton.Mesh(
                    part.vertices,
                    part.indices.flatten(),
                    normals=part.normals,
                    compute_inertia=is_claw,
                ),
                cfg=cfg,
                color=part.color,
                label=part.material,
            )
    for part in meshes(arm, hubs.stationary(arm)):
        builder.add_shape_mesh(
            -1,
            mesh=newton.Mesh(
                part.vertices,
                part.indices.flatten(),
                normals=part.normals,
                compute_inertia=False,
            ),
            cfg=visual,
            color=part.color,
            label=part.material,
        )
    if payload:
        if not math.isfinite(payload) or payload < 0:
            raise ValueError("Payload must be a finite, nonnegative mass in kg")
        # Newton combines the sphere's mass, centre and inertia with the jaw's.
        radius = arm.arm.payload_radius
        builder.add_shape_sphere(
            ids["jaw"],
            xform=wp.transform(arm.claw_tip, wp.quat_identity()),
            radius=radius,
            cfg=newton.ModelBuilder.ShapeConfig(
                density=payload / (4 / 3 * math.pi * radius**3),
                has_shape_collision=False,
            ),
            color=(0.25, 0.55, 0.85),
            label=f"caption/{payload:.1f}kg",
        )
    tree = []
    for hinge in hinges:
        mode = (
            newton.JointTargetMode.EFFORT
            if hinge.driven
            else newton.JointTargetMode.NONE
        )
        # Unlimited hinges keep Newton's unlimited default: Kamino treats any
        # finite pair, even ±π, as a limit to enforce.
        limits = (
            {
                "limit_lower": math.radians(hinge.range[0]),
                "limit_upper": math.radians(hinge.range[1]),
            }
            if hinge.range
            else {}
        )
        # Each finger turns at half the old joint speed. Reflect inertia
        # and damping through that 2:1 change, split across both hinges.
        scale = 2 if hinge.child in ("jaw", "opposite") else 1
        dof = newton.ModelBuilder.JointDofConfig(
            axis=hinge.axis,
            # A driven hinge carries its motor's rotor; 1e-3 keeps the rest stable.
            armature=scale * max(hinge.armature, 1e-3),
            damping=scale * 0.05,
            actuator_mode=mode,
            effort_limit=math.inf,
            **limits,
        )
        joint = builder.add_joint_revolute(
            ids.get(hinge.parent, -1),
            ids[hinge.child],
            parent_xform=wp.transform(wp.vec3(*hinge.at), wp.quat_identity()),
            child_xform=wp.transform(wp.vec3(*hinge.child_at), wp.quat_identity()),
            axis=dof,
            label=hinge.name,
        )
        if not hinge.closes:
            tree.append(joint)
    builder.add_articulation(tree)
    if extra:
        extra(builder)
    model = builder.finalize(device=device, skip_validation_joints=closed)
    q = model.joint_q.numpy()
    q[: len(hinges)] = initial_q(arm, hinges)  # what `extra` added keeps its own
    model.joint_q.assign(q)
    return model

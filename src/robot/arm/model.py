"""The spec as a Newton rigid-body model: the assembly's bodies with mass,
centre and inertia summed from their solids and drawn as those solids fused
per material (mesh.py). The TPU fingers use their unloaded shapes.
Set attached=False to end the chain at the receiver. In the linkage reference only, `closed` keeps rods as real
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

from robot.arm import grasp, hubs, parts, spec, tripod
from robot.arm.mesh import meshes
from robot.arm.paddle import installed


def loop_q(arm: spec.Arm, q: dict[str, float]) -> dict[str, float]:
    """The crank, pin and lug hinges posed for the chain's `q`."""
    out = {}
    for i, j in enumerate(arm.joints):
        if arm.linkage_reference and j.drive:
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
    if arm.split.enabled:
        # The two padded landings allow different amounts of overtravel.
        q["elbow_flex"] = math.radians(sum(arm.split.command) / 2)
    if "splay" in q:
        q.update(
            zip(
                grasp.AXES,
                grasp.Drive(arm).pose(q["thumb"], q["pair"], q["splay"]),
                strict=True,
            )
        )
    q |= loop_q(arm, q)
    return [q[h.name] for h in hinges]


def build(
    arm: spec.Arm | None = None,
    payload: float = 0.0,
    closed: bool = False,
    device: str = "cpu",
    extra: Callable[[newton.ModelBuilder], None] | None = None,
    *,
    attached: bool = True,
    lock_bank: bool = False,
    worlds: int | None = None,
) -> newton.Model:
    """The arm at its range centres, with `payload` kg at the fingertips;
    `extra` adds to the builder last, e.g. the sim's playground.
    With `worlds`, replicate the dynamics without visual meshes or props."""
    if worlds is not None and (worlds < 1 or extra):
        raise ValueError("headless replication requires positive worlds and no extras")
    arm = arm or spec.active()
    if payload and not attached:
        raise ValueError("tip payload needs the hand")
    if arm.integrated:
        from robot.arm import integrated

        bodies, hinges, base = integrated.assemble(arm, closed, attached)
        surfaces = integrated.visuals
    else:
        bodies, hinges = tripod.assembly(arm, closed, attached=attached)
        base = hubs.stationary(arm) if worlds is None else []
        surfaces = meshes
    if lock_bank:
        from robot.arm.split import shaft

        bank = bodies.pop("bank")
        if arm.integrated:
            at = next(h.at for h in hinges if h.name == "bank_roll")
            bodies["elbow_hub"].extend(integrated.relocate(p, at) for p in bank)
        else:
            bodies["elbow_hub"].extend(shaft.offset(p, arm.split.height) for p in bank)
        hinges = [h for h in hinges if h.name != "bank_roll"]
    builder = newton.ModelBuilder(up_axis=newton.Axis.Z)
    if closed:
        newton.solvers.SolverKamino.register_custom_attributes(builder)
    visual = newton.ModelBuilder.ShapeConfig(density=0.0, has_shape_collision=False)
    ids: dict[str, int] = {}
    for name, solids in bodies.items():
        mass, com, tensor = parts.mass_properties(solids)
        # Small, dense magnets and concentrated ferrule allowances must
        # keep their own mass properties even when the visuals are fused.
        shapes = surfaces(arm, solids) if worlds is None else ()
        ids[name] = builder.add_link(
            mass=mass,
            com=wp.vec3(*com),
            inertia=wp.mat33(*(x for row in tensor for x in row)),
            label=name,
        )
        for part in shapes:
            # The pinion moves relative to the link. CableView poses it with the cord.
            if arm.integrated and part.material == "pinion":
                continue
            builder.add_shape_mesh(
                ids[name],
                mesh=newton.Mesh(
                    part.vertices,
                    part.indices.flatten(),
                    normals=part.normals,
                    compute_inertia=False,
                ),
                cfg=visual,
                color=part.color,
                opacity=part.opacity,
                label=part.material,
            )
    for part in surfaces(arm, base) if worlds is None else ():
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
            opacity=part.opacity,
            label=part.material,
        )
    if payload:
        if not math.isfinite(payload) or payload < 0:
            raise ValueError("Payload must be a finite, nonnegative mass in kg")
        # Newton combines the sphere's mass, centre and inertia with the thumb's.
        radius = arm.arm.payload_radius
        builder.add_shape_sphere(
            ids["thumb"],
            xform=wp.transform(
                installed.tip(arm) if arm.integrated else grasp.tip(arm.fingers),
                wp.quat_identity(),
            ),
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
        # Featherstone integrates stop penalties explicitly. Its defaults are
        # unstable at 1 ms for the small servo axes with 1e-3 armature.
        parked = arm.integrated and hinge.name == "forearm_roll"
        if not closed and (
            parked
            or hinge.name
            in (
                "wrist_flex",
                "wrist_deviation",
                "bank_roll",
                *grasp.AXES,
            )
        ):
            limits.update(limit_ke=500.0, limit_kd=0.8)
        # The split-pad transmission supplies its own damping.
        external_damping = hinge.name == "bank_roll" or (
            not arm.integrated and hinge.name in grasp.AXES
        )
        dof = newton.ModelBuilder.JointDofConfig(
            axis=hinge.axis,
            # A driven hinge carries its motor's rotor; 1e-3 keeps the rest stable.
            armature=0 if hinge.name == "bank_roll" else max(hinge.armature, 1e-3),
            damping=0 if external_damping else 0.05,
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
    if worlds is not None:
        template = builder
        builder = newton.ModelBuilder(up_axis=newton.Axis.Z)
        if closed:
            newton.solvers.SolverKamino.register_custom_attributes(builder)
        builder.replicate(template, copy_count=worlds)
    model = builder.finalize(device=device, skip_validation_joints=closed)
    q = model.joint_q.numpy()
    q.reshape(worlds or 1, -1)[:, : len(hinges)] = initial_q(arm, hinges)
    model.joint_q.assign(q)
    return model

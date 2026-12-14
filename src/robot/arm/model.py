"""The spec as a Newton rigid-body model: the assembly's bodies with mass,
centre and inertia summed from their solids (which are also drawn), hinged
together. `closed` keeps rod drives as real loops, which only SolverKamino
can step; the tree form lumps them for SolverFeatherstone.
"""

# Newton types its arrays Optional/float32 and its vec and transform aliases
# loosely; the calls here follow its examples.
# pyright: reportOptionalMemberAccess=false, reportArgumentType=false

import math

import newton
import warp as wp

from robot.arm import parts, spec

# Newton's cylinders stand along z; turn them onto the solid's axis.
TURN = {
    "x": wp.quat_from_axis_angle(wp.vec3(0.0, 1.0, 0.0), math.pi / 2),
    "y": wp.quat_from_axis_angle(wp.vec3(1.0, 0.0, 0.0), -math.pi / 2),
    "z": wp.quat_identity(),
}


def loop_q(arm: spec.Arm, q: dict[str, float]) -> dict[str, float]:
    """The closed model's crank, pin and lug hinges posed for the chain's `q`."""
    out = {}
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
    q = {j.name: j.centre for j in arm.joints}
    q |= loop_q(arm, q)
    return [q[h.name] for h in hinges]


def build(
    arm: spec.Arm | None = None,
    payload: float = 0.0,
    closed: bool = False,
    device: str = "cpu",
) -> newton.Model:
    """The arm at its range centres, with `payload` kg at the fingertips."""
    arm = arm or spec.load()
    bodies, hinges = parts.assembly(arm, closed)
    builder = newton.ModelBuilder(up_axis=newton.Axis.Z)
    if closed:
        newton.solvers.SolverKamino.register_custom_attributes(builder)
    visual = newton.ModelBuilder.ShapeConfig(density=0.0, has_shape_collision=False)
    ids: dict[str, int] = {}
    for name, solids in bodies.items():
        mass, com, tensor = parts.mass_properties(solids)
        ids[name] = builder.add_link(
            mass=mass + (payload if name == "hand" else 0.0),
            com=wp.vec3(*com),
            inertia=wp.mat33(*(x for row in tensor for x in row)),
            label=name,
        )
        for solid in solids:
            xform = wp.transform(wp.vec3(*solid.at), TURN[solid.axis])
            if solid.shape == "box":
                hx, hy, hz = (s / 2 for s in solid.size)
                builder.add_shape_box(
                    ids[name], xform=xform, hx=hx, hy=hy, hz=hz, cfg=visual
                )
            else:
                length = solid.size[2] if solid.shape == "tube" else solid.size[1]
                builder.add_shape_cylinder(
                    ids[name],
                    xform=xform,
                    radius=solid.size[0],
                    half_height=length / 2,
                    cfg=visual,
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
        dof = newton.ModelBuilder.JointDofConfig(
            axis=hinge.axis,
            # A driven hinge carries its motor's rotor; 1e-3 keeps the rest stable.
            armature=max(hinge.armature, 1e-3),
            damping=0.05,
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
    model = builder.finalize(device=device, skip_validation_joints=closed)
    model.joint_q.assign(initial_q(arm, hinges))
    return model

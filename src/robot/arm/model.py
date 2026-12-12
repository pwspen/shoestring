"""The spec as a Newton rigid-body model: a chain of revolute joints on a fixed
base, each link's mass, centre and inertia summed from its solids, which are
also drawn.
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


def build(arm: spec.Arm | None = None, payload: float = 0.0) -> newton.Model:
    """The arm at its range centres, with `payload` kg at the fingertips."""
    arm = arm or spec.load()
    builder = newton.ModelBuilder(up_axis=newton.Axis.Z)
    visual = newton.ModelBuilder.ShapeConfig(density=0.0, has_shape_collision=False)
    parent, at, joints = -1, wp.transform_identity(), []
    for joint in arm.joints:
        link = arm.link_of(joint)
        solids = parts.solids(arm, link)
        mass, com, tensor = parts.mass_properties(solids)
        body = builder.add_link(
            mass=mass + (payload if joint.link == "hand" else 0.0),
            com=wp.vec3(*com),
            inertia=wp.mat33(*(x for row in tensor for x in row)),
            label=joint.link,
        )
        for solid in solids:
            xform = wp.transform(wp.vec3(*solid.at), TURN[solid.axis])
            if solid.shape == "box":
                hx, hy, hz = (s / 2 for s in solid.size)
                builder.add_shape_box(
                    body, xform=xform, hx=hx, hy=hy, hz=hz, cfg=visual
                )
            else:
                length = solid.size[2] if solid.shape == "tube" else solid.size[1]
                builder.add_shape_cylinder(
                    body,
                    xform=xform,
                    radius=solid.size[0],
                    half_height=length / 2,
                    cfg=visual,
                )
        joints.append(
            builder.add_joint_revolute(
                parent,
                body,
                parent_xform=at,
                axis=wp.vec3(*joint.axis),
                limit_lower=math.radians(joint.range[0]),
                limit_upper=math.radians(joint.range[1]),
                target_q=joint.centre,
                armature=1e-3,
                damping=0.05,
                label=joint.name,
            )
        )
        parent, at = body, wp.transform(wp.vec3(*link.end), wp.quat_identity())
    builder.add_articulation(joints)
    model = builder.finalize(device="cpu")
    model.joint_q.assign([joint.centre for joint in arm.joints])
    return model

"""The arm of params.py as a Newton rigid-body model: seven revolute joints on a
fixed base, each link a rod of its lumped masses, drawn as a tube.
"""

# Newton types its arrays Optional/float32 and its vec and transform aliases
# loosely; the calls here follow its examples.
# pyright: reportOptionalMemberAccess=false, reportArgumentType=false

import math

import newton
import warp as wp

from robot.arm import params as p

TUBE_RADIUS = p.TUBE.outer / 2
ALONG_X = wp.quat_from_axis_angle(wp.vec3(0.0, 1.0, 0.0), math.pi / 2)


def _inertia(link: p.Link) -> wp.mat33:
    """Diagonal inertia about the centre of mass, treating the link as a rod."""
    axial = link.mass * TUBE_RADIUS**2
    across = axial / 2 + sum(b.mass * (b.at - link.com) ** 2 for b in link.bodies)
    for body in link.bodies:  # the tube's own mass is spread along its length
        if body.mass == p.TUBE.mass:
            across += body.mass * p.TUBE.length**2 / 12
    return wp.mat33(axial, 0, 0, 0, across, 0, 0, 0, across)


def build(payload: float = 0.0) -> newton.Model:
    """The arm at its range centres, with `payload` kg at the fingertips."""
    builder = newton.ModelBuilder(up_axis=newton.Axis.Z)
    visual = newton.ModelBuilder.ShapeConfig(density=0.0, has_shape_collision=False)
    parent, at, joints = -1, wp.transform_identity(), []
    for joint, link in p.CHAIN:
        along = wp.vec3(*link.end)
        unit = along / link.length if link.length else wp.vec3(1.0, 0.0, 0.0)
        extra = payload if link.name == "hand" else 0.0
        body = builder.add_link(
            mass=link.mass + extra,
            com=unit * link.com,
            inertia=_inertia(link),
            label=link.name,
        )
        if link.length:
            builder.add_shape_capsule(
                body,
                xform=wp.transform(
                    along * 0.5, ALONG_X if along[0] else wp.quat_identity()
                ),
                radius=TUBE_RADIUS,
                half_height=link.length / 2,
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
        parent, at = body, wp.transform(along, wp.quat_identity())
    builder.add_articulation(joints)
    model = builder.finalize(device="cpu")
    model.joint_q.assign([joint.centre for joint, _ in p.CHAIN])
    return model

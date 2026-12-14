"""The playground's bodies: a floor, a pedestal under the robot's base, a
table with a block tower and a ball on it, and a tetherball whose string is
tied to the hand. Built into the robot's model before it's finalized; the
robot's `Play` says where. See play.md.

The string is a force, not a joint: a joint from the hand would have to join
the robot's articulation, and a string goes slack. `pull` is the spring it is
when taut, launched every step inside the captured CUDA graph.
"""

# Newton types its arrays Optional and its vec and transform aliases loosely,
# and a warp kernel's annotations are warp types, not Python ones; the code
# here follows Newton's examples.
# pyright: reportOptionalMemberAccess=false, reportArgumentType=false
# pyright: reportCallIssue=false, reportGeneralTypeIssues=false
# pyright: reportOperatorIssue=false

import newton
import numpy as np
import warp as wp

from robot.robots.robot import Play

TABLE = (0.7, 1.0, 0.04)  # m: depth along x, width, top thickness
LEG = 0.04  # m, square
FLOOR = (0.4, 3.0)  # m: the drawn floor's centre along x and its side
PEDESTAL = 0.24  # m, square
BLOCK = 0.06  # m cube
TOWERS = ((0.0, 0.3), (0.0, -0.3))  # m from the table's centre
STOREYS = 4  # blocks in each
BALL = 0.05  # m radius
BALL_AT = (-0.2, 0.0)  # m from the table's centre
STRING = 0.3  # m from the knot to the tetherball's centre
TETHERBALL = 0.04  # m radius
STIFFNESS = 2000.0  # N/m of the taut string: ω·dt ≈ 0.3 at 2 ms
DAMPING = 5.0  # N·s/m along it
MARGIN = 0.05  # m a target keeps from the props
# m around each shape where contacts are found before they touch; Newton's
# 0.1 put every block in contact with the next two, and each contact costs.
GAP = 0.01
# Featherstone's penalty contacts, N·s/m: Newton's defaults (100, 1000) are
# explicit and blow up a 0.1 kg block at 1 ms. Kamino's contacts are hard and
# don't read them.
KD, KF = 2.0, 5.0

STATIC = newton.ModelBuilder.ShapeConfig(mu=0.6, kd=KD, kf=KF)
UNSEEN = newton.ModelBuilder.ShapeConfig(mu=0.6, kd=KD, kf=KF, is_visible=False)
LOOKS = newton.ModelBuilder.ShapeConfig(
    density=0.0, has_shape_collision=False, collision_group=0
)
WOOD = newton.ModelBuilder.ShapeConfig(density=600.0, mu=0.6, kd=KD, kf=KF)
FOAM = newton.ModelBuilder.ShapeConfig(density=150.0, mu=0.6, kd=KD, kf=KF)
RUBBER = newton.ModelBuilder.ShapeConfig(density=400.0, mu=0.8, kd=KD, kf=KF)
COLOURS = [(0.9, 0.3, 0.2), (0.95, 0.7, 0.1), (0.2, 0.6, 0.9), (0.3, 0.75, 0.35)]


@wp.kernel
def pull(
    body_q: wp.array[wp.transform],
    body_qd: wp.array[wp.spatial_vector],
    body_com: wp.array[wp.vec3],
    hand: int,
    knot: wp.vec3,
    ball: int,
    length: float,
    stiffness: float,
    damping: float,
    body_f: wp.array[wp.spatial_vector],
):
    """The string's tension on the ball and the hand, when it's taut."""
    at = wp.transform_point(body_q[hand], knot)
    centre = wp.transform_point(body_q[ball], body_com[ball])
    span = centre - at
    distance = wp.length(span)
    if distance <= length:
        return
    along = span / distance
    hub = wp.transform_point(body_q[hand], body_com[hand])
    knot_v = wp.spatial_top(body_qd[hand]) + wp.cross(
        wp.spatial_bottom(body_qd[hand]), at - hub
    )
    stretching = wp.dot(wp.spatial_top(body_qd[ball]) - knot_v, along)
    tension = wp.max(stiffness * (distance - length) + damping * stretching, 0.0)
    force = along * tension  # on the hand, toward the ball
    wp.atomic_add(body_f, ball, wp.spatial_vector(-force, wp.vec3()))
    wp.atomic_add(body_f, hand, wp.spatial_vector(force, wp.cross(at - hub, force)))


def point(xform: np.ndarray, local: np.ndarray) -> np.ndarray:
    """A point on a body in world coordinates; warp's quaternions are xyzw."""
    p, u, w = xform[:3], xform[3:6], xform[6]
    t = 2 * np.cross(u, local)
    return p + local + w * t + np.cross(u, t)


class Scene:
    def __init__(self, play: Play) -> None:
        self.play = play
        x, y, z = play.table
        self.top = z
        self.towers = [np.array([x + dx, y + dy]) for dx, dy in TOWERS]
        self.blocks: list[int] = []
        self.ball = self.tetherball = self.hand = -1
        self.knot = wp.vec3(*play.tether_at)

    def build(self, builder: newton.ModelBuilder) -> None:
        """Make the robot's `collide` bodies solid and add the props."""
        names = [label.split("/")[-1] for label in builder.body_label]
        solid = {names.index(name) for name in self.play.collide}
        self.hand = names.index(self.play.tether)
        arm = []
        for shape, body in enumerate(builder.shape_body):
            if body in solid:
                # A negative group hits every group but its own: the props,
                # never the robot's other parts.
                builder.shape_flags[shape] |= int(newton.ShapeFlags.COLLIDE_SHAPES)
                builder.shape_collision_group[shape] = -1
                builder.shape_gap[shape] = GAP
                builder.shape_material_kd[shape] = KD
                builder.shape_material_kf[shape] = KF
                arm.append(shape)
        builder.rigid_gap = GAP  # for everything added from here
        self._furniture(builder)
        half = BLOCK / 2
        for tower in self.towers:
            for i in range(STOREYS):
                at = (*tower, self.top + BLOCK * (i + 0.5) + 1e-4)
                block = builder.add_body(
                    xform=wp.transform(at, wp.quat_identity()),
                    label=f"block{len(self.blocks)}",
                )
                colour = COLOURS[len(self.blocks) % len(COLOURS)]
                builder.add_shape_box(
                    block, hx=half, hy=half, hz=half, cfg=WOOD, color=colour
                )
                self.blocks.append(block)
        x, y, _ = self.play.table
        at = (x + BALL_AT[0], y + BALL_AT[1], self.top + BALL)
        self.ball = builder.add_body(
            xform=wp.transform(at, wp.quat_identity()), label="ball"
        )
        builder.add_shape_sphere(
            self.ball, radius=BALL, cfg=FOAM, color=(0.95, 0.45, 0.1)
        )
        # Placed under the knot by `settle`, once the hand has a pose.
        self.tetherball = builder.add_body(label="tetherball")
        ball = builder.add_shape_sphere(
            self.tetherball, radius=TETHERBALL, cfg=RUBBER, color=(0.95, 0.9, 0.2)
        )
        for shape in arm:  # the string would tangle; let it swing through
            builder.add_shape_collision_filter_pair(ball, shape)

    def _furniture(self, builder: newton.ModelBuilder) -> None:
        floor = self.play.floor
        # An endless plane to land on, drawn as a tile: drawn endless, it
        # sets the 3D view's zoom.
        builder.add_ground_plane(height=floor, cfg=UNSEEN)
        x, side = FLOOR
        builder.add_shape_box(
            -1,
            xform=wp.transform((x, 0.0, floor - 0.005), wp.quat_identity()),
            hx=side / 2,
            hy=side / 2,
            hz=0.005,
            cfg=LOOKS,
            color=(0.3, 0.3, 0.33),
        )
        half = PEDESTAL / 2
        builder.add_shape_box(
            -1,
            xform=wp.transform((0.0, 0.0, floor / 2), wp.quat_identity()),
            hx=half,
            hy=half,
            hz=-floor / 2,
            cfg=STATIC,
            color=(0.35, 0.35, 0.4),
        )
        x, y, z = self.play.table
        depth, width, thick = TABLE
        wood = (0.55, 0.4, 0.25)
        builder.add_shape_box(
            -1,
            xform=wp.transform((x, y, z - thick / 2), wp.quat_identity()),
            hx=depth / 2,
            hy=width / 2,
            hz=thick / 2,
            cfg=STATIC,
            color=wood,
        )
        height = z - thick - floor
        for sx in (-1, 1):
            for sy in (-1, 1):
                at = (
                    x + sx * (depth - LEG) / 2,
                    y + sy * (width - LEG) / 2,
                    floor + height / 2,
                )
                builder.add_shape_box(
                    -1,
                    xform=wp.transform(at, wp.quat_identity()),
                    hx=LEG / 2,
                    hy=LEG / 2,
                    hz=height / 2,
                    cfg=LOOKS,
                    color=wood,
                )

    def settle(self, model: newton.Model, state: newton.State) -> None:
        """Hang the tetherball under its knot, or rest it on what's below."""
        q = state.joint_q.numpy()
        start = int(model.joint_q_start.numpy()[self.tetherball_joint(model)])
        knot = self.knot_at(state.body_q.numpy())
        below = self.top if self.over_table(knot) else self.play.floor
        z = max(knot[2] - STRING, below + TETHERBALL)
        q[start : start + 7] = [knot[0], knot[1], z, 0.0, 0.0, 0.0, 1.0]
        state.joint_q.assign(q)
        newton.eval_fk(model, state.joint_q, state.joint_qd, state)

    def tetherball_joint(self, model: newton.Model) -> int:
        return int(np.flatnonzero(model.joint_child.numpy() == self.tetherball)[0])

    def forces(self, model: newton.Model, state: newton.State) -> None:
        """Add the string's pull to `state.body_f`; after `clear_forces`."""
        wp.launch(
            pull,
            dim=1,
            inputs=[
                state.body_q,
                state.body_qd,
                model.body_com,
                self.hand,
                self.knot,
                self.tetherball,
                STRING,
                STIFFNESS,
                DAMPING,
            ],
            outputs=[state.body_f],
            device=model.device,
        )

    def knot_at(self, body_q: np.ndarray) -> np.ndarray:
        return point(body_q[self.hand], np.array(self.play.tether_at))

    def over_table(self, p: np.ndarray, margin: float = 0.0) -> bool:
        x, y, _ = self.play.table
        return (
            abs(p[0] - x) < TABLE[0] / 2 + margin
            and abs(p[1] - y) < TABLE[1] / 2 + margin
        )

    def knocked(self, body_q: np.ndarray) -> int:
        """Blocks whose centre is below the table top: off it."""
        return int(sum(body_q[b, 2] < self.top for b in self.blocks))

    def clear(self, p: np.ndarray) -> bool:
        """Whether a target at `p` is clear of the furniture and the tower."""
        if p[2] < self.play.floor + MARGIN:
            return False
        if max(abs(p[0]), abs(p[1])) < PEDESTAL / 2 + MARGIN and p[2] < MARGIN:
            return False
        if self.over_table(p, MARGIN) and p[2] < self.top + MARGIN:
            return False
        height = self.top + STOREYS * BLOCK + MARGIN
        near = min(np.hypot(*(p[:2] - tower)) for tower in self.towers)
        return not (near < BLOCK + MARGIN and p[2] < height)

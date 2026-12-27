"""Spring routes drawn in the pan body's frame using the solver's tangencies."""

import math

import numpy as np
import rerun as rr

from robot.arm import catalog, hubs
from robot.arm.balance import Slide
from robot.arm.spec import Arm

# Represent the coil by a sparse helix, not a winding specification.
TURN = np.linspace(0, 32 * math.pi, 193)
RING = np.linspace(0, math.tau, 41)


def _arc(x: float, y: float, z: float, r: float, angles: np.ndarray) -> np.ndarray:
    return np.column_stack(
        (x + r * np.cos(angles), np.full_like(angles, y), z + r * np.sin(angles))
    )


def draw(arm: Arm, slides: tuple[Slide, Slide], angles: tuple[float, float]) -> None:
    root = "/model/bodies/turret/balance"
    if arm.integrated:
        from robot.arm.trio import direct

        paths = list(direct.coils(arm, angles[0]))
        rr.log(
            root + "/springs",
            rr.LineStrips3D(
                paths, colors=[26, 179, 217], radii=slides[0].spring.stock.wire / 2
            ),
        )
        return
    b = arm.balance
    tendon = tuple(bytes.fromhex(arm.materials["tendon"].color.lstrip("#")))
    pivot = arm.arm.shoulder_height
    r = b.pulley
    boxes, sizes, strips, colors, radii = [], [], [], [], []
    for slide, angle, color in zip(
        slides, angles, ((74, 175, 255), (255, 173, 59)), strict=True
    ):
        s = slide.spring
        p = slide.pull(angle)
        h, y = pivot + slide.height, s.lane
        rear = -b.spring_back + r
        fixed = pivot + b.return_height
        eye = (p.x, y, pivot + p.z)
        foot = pivot + slide.bottom
        end = foot + p.length
        hook = arm.arm.edge + arm.split.shoulder.running if arm.split.enabled else 0
        coil_radius = s.outer / 2 - b.cable_radius
        for lane in s.lanes:
            # Lift lines leave their strap; the forearm line leaves the follower flange.
            seat = math.copysign(arm.tube.outer / 2, lane)
            if slide is slides[1]:
                seat = -arm.drive.bridge / 2
                if arm.split.enabled:
                    c = arm.split.counterweight
                    thick = catalog.load().sheets[c.flange].thickness
                    seat = c.lane + c.width / 2 + thick
            # Offset the fork cheeks to clear the vertical strand at the return.
            strips.append(
                [
                    (p.x, seat, eye[2]),
                    (p.x, lane, eye[2]),
                    *_arc(-r, lane, h, r, np.linspace(p.tangent, p.transfer, 12)),
                    *_arc(rear, lane, fixed, r, np.linspace(p.transfer, math.pi, 16)),
                    (-b.spring_back, lane, end),
                ]
            )
            colors.append(tendon)
            radii.append(b.cable_radius)
            coil = np.column_stack(
                (
                    -b.spring_back + coil_radius * np.cos(TURN),
                    lane + coil_radius * np.sin(TURN),
                    np.linspace(end - hook, foot + hook, len(TURN)),
                )
            )
            strips.append(
                [(-b.spring_back, lane, end), *coil, (-b.spring_back, lane, foot)]
            )
            colors.append(color)
            radii.append(b.cable_radius)
        if arm.split.enabled:
            # The box mesh already includes both sheaves and their axles.
            continue
        guide = slide.drive.guide_width
        nut = -b.rear
        beam = hubs.carriage(arm, y, h)
        boxes.extend([beam.centre, (nut, y, h)])
        sizes.extend([beam.size, (guide, guide, slide.drive.nut_length)])

        cheek = beam.centre[1]
        strips.extend(
            [
                _arc(-r, y, h, r, RING),
                _arc(rear, y, fixed, r, RING),
                [(-r, cheek, h), (-r, y, h)],
                [
                    (rear, 0, fixed),
                    (rear, cheek, fixed),
                    (rear, y, fixed),
                ],
            ]
        )
        colors.extend([(122, 138, 155)] * 4)
        radii.extend([b.cable_radius * 2] * 4)
    if boxes:
        rr.log(
            root + "/guides",
            rr.Boxes3D(centers=boxes, sizes=sizes, colors=[(135, 148, 166)]),
        )
    rr.log(root + "/springs", rr.LineStrips3D(strips, colors=colors, radii=radii))

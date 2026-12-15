"""Spring routes drawn in the pan body's frame using the solver's tangencies."""

import math

import numpy as np
import rerun as rr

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
    b = arm.balance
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
        guide = slide.drive.guide_width
        nut = -b.rear
        start = nut - b.guide_offset - guide / 2
        front = -2 * r - b.beam_gap
        boxes.extend(
            [
                ((start + front) / 2, y, h),
                (nut, y, h),
            ]
        )
        sizes.extend(
            [
                (front - start, b.beam_width, b.beam_depth),
                (guide, guide, slide.drive.nut_length),
            ]
        )

        eye = (p.x, y, pivot + p.z)
        foot = pivot + slide.bottom
        end = foot + p.length
        coil_radius = s.outer / 2 - b.cable_radius
        coil = np.column_stack(
            (
                -b.spring_back + coil_radius * np.cos(TURN),
                y + coil_radius * np.sin(TURN),
                np.linspace(end, foot, len(TURN)),
            )
        )
        seat = arm.tube.outer / 2 if slide is slides[0] else -arm.drive.bridge / 2
        # Offset the fork cheeks to clear the vertical strand at the return.
        cheek = y - math.copysign(b.beam_width / 2, y)
        strips.extend(
            [
                [
                    (p.x, seat, eye[2]),
                    eye,
                    *_arc(-r, y, h, r, np.linspace(p.tangent, p.transfer, 12)),
                    *_arc(rear, y, fixed, r, np.linspace(p.transfer, math.pi, 16)),
                    (-b.spring_back, y, end),
                ],
                [(-b.spring_back, y, end), *coil, (-b.spring_back, y, foot)],
                _arc(-r, y, h, r, RING),
                _arc(rear, y, fixed, r, RING),
                [(front, cheek, h), (-r, cheek, h), (-r, y, h)],
                [
                    (-b.spring_back - b.support_gap, y, fixed),
                    (-b.spring_back - b.support_gap, cheek, fixed),
                    (rear, cheek, fixed),
                    (rear, y, fixed),
                ],
            ]
        )
        colors.extend([color, color] + [(122, 138, 155)] * 4)
        radii.extend([b.cable_radius] * 2 + [b.cable_radius * 2] * 4)
    rr.log(
        root + "/guides",
        rr.Boxes3D(centers=boxes, sizes=sizes, colors=[(135, 148, 166)]),
    )
    rr.log(root + "/springs", rr.LineStrips3D(strips, colors=colors, radii=radii))

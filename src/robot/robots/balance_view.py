"""Spring routes drawn in the pan body's frame using the solver's tangencies."""

import math

import numpy as np
import rerun as rr

from robot.arm.balance import Slide
from robot.arm.spec import Arm

# Represent the coil by a sparse helix, not a winding specification.
TURN = np.linspace(0, 32 * math.pi, 193)
RING = np.linspace(0, math.tau, 41)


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
        side = math.copysign(b.side, y)
        top = h + r
        beam = top + s.outer / 2 + b.beam_gap + b.beam_depth / 2
        guide = slide.drive.guide_width
        boxes.extend(
            [
                (-(b.tail + r) / 2, y, beam),
                (-b.rear - b.guide_offset / 2, side, h),
                (-b.rear - b.guide_offset / 2, (side + y) / 2, beam),
                (-b.rear - b.guide_offset / 2, side, (beam + h) / 2),
            ]
        )
        sizes.extend(
            [
                (b.tail - r, b.beam_width, b.beam_depth),
                (b.guide_offset + guide, guide, slide.drive.nut_length),
                (guide, abs(side - y) + guide, b.beam_depth),
                (guide, guide, beam - h),
            ]
        )
        # Lead from the moving eye to the pulley, around its rim, then aft.
        eye = (p.x, y, pivot + p.z)
        contact = np.linspace(p.tangent, math.pi / 2, 12)
        arc = [(-r + r * math.cos(t), y, h + r * math.sin(t)) for t in contact]
        end = -b.tail + p.length
        coil_radius = s.outer / 2 - b.cable_radius
        coil = np.column_stack(
            (
                np.linspace(end, -b.tail, len(TURN)),
                y + coil_radius * np.sin(TURN),
                top + coil_radius * np.cos(TURN),
            )
        )
        seat = arm.tube.outer / 2 if slide is slides[0] else -arm.drive.bridge / 2
        strips.extend(
            [
                [(p.x, seat, eye[2]), eye, *arc, (end, y, top)],
                [(end, y, top), *coil, (-b.tail, y, top), (-b.tail, y, beam)],
                [(-r + r * math.cos(t), y, h + r * math.sin(t)) for t in RING],
                [(-r, y, h), (-r, y, beam)],
            ]
        )
        colors.extend([color, color, (122, 138, 155), (122, 138, 155)])
        radii.extend(
            [b.cable_radius, b.cable_radius, b.cable_radius * 2, b.cable_radius * 2]
        )
    rr.log(
        root + "/guides",
        rr.Boxes3D(centers=boxes, sizes=sizes, colors=[(135, 148, 166)]),
    )
    rr.log(root + "/springs", rr.LineStrips3D(strips, colors=colors, radii=radii))

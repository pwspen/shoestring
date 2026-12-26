import unittest

import numpy as np
import warp as wp

from robot.robots.arm import ARM, HAND
from robot.robots.batch import hand
from robot.robots.batch.transmission import COMPLIANCE


@wp.kernel
def evaluate(
    poses: wp.array(dtype=hand.Hinges),
    targets: wp.array(dtype=wp.vec3),
    commands: wp.array(dtype=wp.vec3),
    forces: wp.array(dtype=hand.Hinges),
    modes: wp.array(dtype=int),
):
    i = wp.tid()
    t = targets[i]
    commands[i] = hand.command(t[0], t[1], t[2], wp.static(COMPLIANCE))
    forces[i] = hand.forces(poses[i], hand.Hinges(0.1), wp.vec3(3.0, 4.0, 1.0))
    mode, latch = hand.sequence(poses[i], t[0], t[1], t[2], 1)
    modes[i] = mode * 2 + latch


@unittest.skipUnless(ARM.split.enabled and not ARM.integrated, "split arm only")
class HandTest(unittest.TestCase):
    def test_contact_curl_and_release(self):
        fist = (HAND.closed, HAND.closed, HAND.spread)
        pinch = (0.0, 0.0, 0.0)
        opened = (HAND.open, HAND.open, 0.0)
        targets = [fist, fist, pinch, opened]
        poses = np.array(
            [HAND.pose(*p) for p in [pinch, (0.0, 0.0, HAND.spread), fist, opened]]
        )
        # Compress the pads just past their centred pinch.
        poses[0, 0] -= 0.01
        device = wp.get_device()
        commands = wp.empty(4, dtype=wp.vec3, device=device)
        forces = wp.empty(4, dtype=hand.Hinges, device=device)
        modes = wp.empty(4, dtype=int, device=device)
        wp.launch(
            evaluate,
            4,
            inputs=[
                wp.array(poses, dtype=hand.Hinges, device=device),
                wp.array(targets, dtype=wp.vec3, device=device),
                commands,
                forces,
                modes,
            ],
            device=device,
        )
        np.testing.assert_allclose(
            commands.numpy(), [HAND.command(*p, COMPLIANCE) for p in targets], atol=1e-7
        )
        np.testing.assert_allclose(
            forces.numpy(),
            [HAND.forces(p, np.full(8, 0.1), np.array([3.0, 4.0, 1.0])) for p in poses],
            atol=2e-5,
        )
        np.testing.assert_array_equal(modes.numpy(), [3, 1, 5, 0])

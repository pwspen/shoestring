# Headless split-arm experiments

From the repository root, time the default 16 worlds or run a scaling sweep.

```sh
mise run arm-batch
mise run arm-batch -- --worlds 1 16 64 256 1024 --steps 1000
```

CUDA is the command default. Use `--device cpu` for a small correctness
check. The first run compiles Warp kernels and builds the live controller's
one-degree wrist map over the joint ranges. All worlds use the current
split arm, fixed spring posts and the same mass properties. No viewer,
leader, playground, payload, collision pipeline or wall-clock pacing runs.
Finger pad contact is part of the hand model.

## Changing targets

```python
import numpy as np
from robot.robots.batch.simulation import Batch, JOINTS, LAYOUT

sim = Batch(2, "cuda")
targets = np.tile([6.0, 42, 96, 15, 10, 4, 12, 12, 12], (2, 1))
targets[1, JOINTS.index("shoulder_pan")] = -6
sim.send(targets, kp=[60, 70])
sim.advance(10)
print(np.degrees(sim.q.numpy()[:, LAYOUT.index("shoulder_pan")]))
```

Each row of `send` contains degrees in `JOINTS` order, pan, lift, elbow,
roll, wrist flex, wrist deviation, thumb, splay, pair. It applies the
interactive command limits on the host. Pass a scalar or one stiffness
per arm in N·m/rad for its three turret drives. Each call samples the
command for feedforward, so send once every ten steps for a 50 Hz input.
For a device-side controller, write already limited radians to `sim.goal`
and positive stiffnesses to `sim.gain` in place and call `sim.sample()`.
Captured graphs retain references to the original arrays.

`advance` enqueues 2 ms steps. One CUDA graph launch runs the motor,
transmission and LOX kernels and copies the new state into place. The CPU
path runs those operations directly. Read `q`, `v` and `forces` in `LAYOUT`
order, in radians, rad/s and N·m. Forces are the inputs to the last step.
Reading a CUDA array with `.numpy()` synchronizes and copies it to the host.

## Timing

The command varies pan targets and stiffness across worlds, holds them
through 20 warmup steps and the measured steps, and synchronizes at both
timing boundaries. It checks final angles, speeds and forces for finite
values. Setup, new command samples and readback are outside the timer.
Frequent host commands add work proportional to the number of arms.

Multiply arm-steps/s by 0.002 for total simulated seconds per wall second.
Divide that by the number of worlds for the speed of an individual arm.
Pool MiB is the change in active Warp CUDA pool memory from before building
each batch to after stepping. It excludes the CUDA context, cached free
blocks and allocations outside the pool. It does not measure peak VRAM.

### RTX 3090 reference run

Newton 1.8.0, 1,000 measured steps per batch, default split arm.

| Arms | Batch step (ms) | Arm-steps/s | Speed per arm | Aggregate speed | Pool MiB |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 1 | 0.733 | 1,364 | 2.73× | 2.73× | 1.30 |
| 16 | 0.782 | 20,463 | 2.56× | 40.93× | 3.85 |
| 64 | 0.856 | 74,742 | 2.34× | 149.48× | 12.00 |
| 256 | 1.320 | 193,872 | 1.51× | 387.74× | 44.55 |
| 1,024 | 2.218 | 461,734 | 0.90× | 923.47× | 175.15 |

All five sizes completed. The largest tested batch exceeded the 2 ms
real-time step budget. This sweep did not establish an allocation limit.

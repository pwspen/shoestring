# The playground

`uv run main sim --robot arm --play` puts the simulated arm in a room. The
[SO-101 leader](../robots/leader.md) drives it by default. Add `--no-leader`
for an automatic sweep.

## What's there

- The arm on a bench-height pedestal (the floor is 0.75 m below its base), so
  the forearm can fold below the base.
- A table under the hand's reach at the range centres, with two towers of four
  6 cm wooden blocks and a foam ball between them. For the 18 inch split arm
  the tabletop centre is 62 cm forward and 25 cm below the base. Standard
  keeps its table 80 cm forward and 35 cm below the base.
- For scale, an SO-101 on its own pedestal 0.25 m to the arm's right, base
  level with the arm's (below).
- A numbered target. Touch it with the fingertip (within 4 cm) and the next
  appears. With `--play hold`, stay there for a second instead; the target
  turns from red to green as you hold. Far-out targets with `--payload` make
  the limiter and the series springs work for it.

Targets come from random poses within 80 % of each joint's range, so each one
is reachable. They keep 5 cm from the furniture and the towers and at least
0.3 m from the last target.

## Overlays

The [dashboard overlays](../viewer.md#overlays) apply to the main arm and
the twin. **Leader arm** toggles the twin and its pedestal.
**Reach line** shows reach and height for each arm. **Tip trail** draws the main
arm's path and shows speeds for its tip and the twin's handle. Cartesian
clearance stays visible for each displayed arm even when both measurements
are off.

## Claw

The [three-finger hand](../../../hardware/bank.md#six-line-wrist-and-hand)
has a thumb opposite the index and middle fingers. Each rigid finger has
its own pivot, drive and contact mesh. Holding a block depends on friction
and the solver. All three tips count toward reach. The thumb tip sets
the game score, speed and weight location.

## Fingertip weight

`uv run main sim --robot arm --play --payload 1` mounts a 5 cm diameter
ball on the big arm's thumb tip, labelled `1.0kg`.
The weight contributes to the thumb's mass, centre of mass and inertia, and
can hit the props. It stays attached as the thumb opens. The SO-101 carries
nothing. The same option works without `--play`.

The value is in kg. Changing it changes the mass and label while the ball
keeps its size. Zero (the default) leaves the fingertip bare.

## Scoring

The Events panel notes each target (`Target 3 in 4.2 s`) and each block
knocked off the table (its centre below the table top). The `play` plot under
Other has `targets` (how many), `seconds` (the last one's time), `knocked`,
and the fingertip's `speed` and `fastest` in m/s.
Once all eight blocks are off, press Restart on the dashboard for new towers.

## The SO-101 twin

With [`--cartesian`](../robots/leader.md#table-relative-cartesian-control),
the labels under both arms also show measured clearance above their
respective planes in mm. The Other tab plots `play/leader_mm` and
`play/arm_mm` together. These use the rigid leader handle assembly and the
palm and all three fingers, independent of the single tip used for scoring.

With a physical leader, the twin shows the [leader's measured pose](../robots/leader.md)
directly. Its reach includes the handle and trigger. The speed label tracks
the fixed handle frame, so pulling the trigger alone adds no speed.
The big arm follows the same sample through its own joint limits, load
limiter and dynamics.

Without a leader, the twin copies the simulated arm's actual joint angles
up to the SO-101's own limits. Its wrist roll follows forearm roll and
its trigger follows the thumb.

A separate Newton model on the CPU poses the twin each drawn frame. It has
no physics or collisions, so the arm swings straight through it. Its meshes
download once on first use. Offline before then, the simulation runs without
it. Toggle **Leader arm** off and on to retry the download.

## How it works

Only the robot's `collide` bodies (the arm's forearm, carrier, palm and three fingers)
hit the props. They share collision group −1, so they never hit each other.

By solver:

- `lox` (the arm's default) and `kamino` use Newton's collision pipeline and
  Kamino's hard frictional contacts.
- `featherstone` uses penalty contacts. Their damping and friction gains are
  turned down from Newton's defaults, which blow up a 0.1 kg block at 1 ms steps.
- `kinematic` has no dynamics: the props stay where they are. The trail and
  targets still work.

## Cost

On an idle RTX 3090 with the earlier two-finger arm, a 2 ms LOX step took 0.39 ms
for the plain arm and 0.61 ms with the playground. Each contact costs solver
time. Newton's default 10 cm contact gap gave about 85 contacts at rest:
every block touched the next two, and the hand touched the table below it.
LOX then ran all 16 of its iterations, 2.6 ms a step, slower than real time.
The scene's 1 cm gap (`GAP`) brings that down to 1–2 iterations. If someone
else is using the GPU, every step slows; `sim/realtime` shows it.

# The playground

`uv run main sim --robot arm --play` puts the simulated arm in a room. The
[SO-101 leader](../robots/leader.md) drives it by default. Add `--no-leader`
for an automatic sweep.

## What's there

- The arm on a bench-height pedestal (the floor is 0.75 m below its base), so
  the forearm can fold below the base.
- A table under the hand's reach at the range centres, with two towers of four
  6 cm wooden blocks and a foam ball between them.
- For scale, an SO-101 on its own pedestal 0.7 m to the arm's right, base
  level with the arm's (below).
- A numbered target. Touch it with the fingertip (within 4 cm) and the next
  appears. With `--play hold`, stay there for a second instead; the target
  turns from red to green as you hold. Far-out targets with `--payload` make
  the limiter and the series springs work for it.

Targets come from random poses within 80 % of each joint's range, so each one
is reachable. They keep 5 cm from the furniture and the towers and at least
0.3 m from the last target.

## Playground controls

Both overlays start off. The dashboard applies changes immediately and
keeps them across Restart.

- **Reach line** draws a lime line at base level from each pan axis toward
  the arm's farthest point across the ground, including joints and jaw tips.
  The distance appears below the base.
- **Tip trail** draws the moving jaw tip's path in blue, fading with age.
  Each base shows the current and maximum speed in m/s for the tip or the
  SO-101 handle. Cartesian clearance stays visible either way.
- **Fade time** sets both the trail duration and the maximum speed window
  in simulation seconds (default 1, range 0.1–10). Increasing it reveals
  earlier steps. The speed plots keep running with the trail off.

## Claw

The simulated claw has two mirrored fingers on separate pivots. Each
finger has a tapered outer rail, diagonal ribs and a grooved gripping
face. At 0% the flat lands meet along the 78 mm faces. At 100% each
finger has swung out 30°, giving a 60° opening and 94 mm between tips.
The grasp midpoint stays on the wrist axis. Both tips count toward
reach. Targets, speed and the optional weight follow the `jaw` tip.

Both fingers are rigid and each mesh contacts props. A 60 mm block fits
through the open gap. Holding it depends on friction and the solver.
The simulation splits the jaw mass and drive torque between the fingers.
After each physics step it synchronizes their angles and speeds, weighted
by inertia about each pin, then updates both poses. This approximates
ideal coupling without modelling gears or rib flex. Closed reach and the
CAD placeholders are unchanged.

## Fingertip weight

`uv run main sim --robot arm --play --payload 1` mounts a 5 cm diameter
ball on the big arm's moving jaw at the fingertip, labelled `1.0kg`.
The weight contributes to the jaw's mass, centre of mass and inertia, and
can hit the props. It stays attached as the jaw opens. The SO-101 carries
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
`play/arm_mm` together. These use the rigid leader handle assembly and all
three parts of the large claw, independent of the single tip used for scoring.

With a physical leader, the twin shows the [leader's measured pose](../robots/leader.md)
directly. Its reach includes the handle and trigger. The speed label tracks
the fixed handle frame, so pulling the trigger alone adds no speed.
The big arm follows the same sample through its own joint limits, load
limiter and dynamics.

Without a leader, the twin copies the simulated arm's actual joint angles
up to the SO-101's own limits. It ignores forearm roll, which it lacks.

A separate Newton model on the CPU poses the twin each drawn frame. It has
no physics or collisions, so the arm swings straight through it. Its meshes
download once on first use. Offline before then, `--play` runs without it.

## How it works

Only the robot's `collide` bodies (the arm's forearm, carrier, hand and both fingers)
hit the props. They share collision group −1, so they never hit each other.

By solver:

- `lox` (the arm's default) and `kamino` use Newton's collision pipeline and
  Kamino's hard frictional contacts.
- `featherstone` uses penalty contacts. Their damping and friction gains are
  turned down from Newton's defaults, which blow up a 0.1 kg block at 1 ms steps.
- `kinematic` has no dynamics: the props stay where they are. The trail and
  targets still work.

## Cost

On the RTX 3090, with nothing else on the GPU, a 2 ms LOX step takes 0.39 ms
for the plain arm and 0.61 ms with the playground. Each contact costs solver
time. Newton's default 10 cm contact gap gave about 85 contacts at rest:
every block touched the next two, and the hand touched the table below it.
LOX then ran all 16 of its iterations, 2.6 ms a step, slower than real time.
The scene's 1 cm gap (`GAP`) brings that down to 1–2 iterations. If someone
else is using the GPU, every step slows; `sim/realtime` shows it.

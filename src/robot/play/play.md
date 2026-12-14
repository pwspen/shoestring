# The playground

`uv run main sim --robot arm --play` puts the simulated arm in a room. Drive it
with the [SO-101 leader](../robots/leader.md) (`--leader`) or let the fake
leader's sweep flail about.

## What's there

- The arm on a bench-height pedestal (the floor is 0.75 m below its base), so
  the forearm can fold below the base.
- A table under the hand's reach at the range centres, with two towers of four
  6 cm wooden blocks and a foam ball between them.
- A tetherball tied to the hand on a 0.3 m string. Lift the arm and it swings;
  lower it and the string goes slack while the ball sits on the table.
- A fading trail behind the fingertip (the jaw's tip), the last 6 s of it,
  so you can write in the air. Each step is coloured by how fast the tip
  went over it, on a fixed scale: blue when still, yellow at 1.5 m/s, red at
  3 m/s and over (`FAST`). A label on the tip gives its speed and the fastest
  over the last 3 s, e.g. `1.4 m/s · max 2.7`.
- A numbered target. Touch it with the fingertip (within 4 cm) and the next
  appears. With `--play hold`, stay there for a second instead; the target
  turns from red to green as you hold. Far-out targets with `--payload` make
  the limiter and the series springs work for it.

Targets come from random poses within 80 % of each joint's range, so each one
is reachable. They keep 5 cm from the furniture and the towers and at least
0.3 m from the last target.

## Scoring

The Events panel notes each target (`Target 3 in 4.2 s`) and each block
knocked off the table (its centre below the table top). The `play` plot under
Other has `targets` (how many), `seconds` (the last one's time), `knocked`,
and the fingertip's `speed` and `fastest` in m/s.
Once all eight blocks are off, press Restart on the dashboard for new towers.

## How it works

Only the robot's `collide` bodies (the arm's forearm, carrier, hand and jaw)
hit the props. They share collision group −1, so they never hit each other.
The tetherball passes through them; a string that snagged on the wrist would
just tangle.

The string isn't a joint. A joint from the hand would have to join the arm's
articulation, and a joint can't go slack. Instead, a warp kernel (`pull`)
adds a stiff spring (2000 N/m, 5 N·s/m) between the knot and the ball while
the string is taut. The kernel runs every physics step inside the captured
CUDA graph. It pulls the hand at the knot, so the wrist's series springs
deflect as the ball swings.

By solver:

- `lox` (the arm's default) and `kamino` use Newton's collision pipeline and
  Kamino's hard frictional contacts.
- `featherstone` uses penalty contacts. Their damping and friction gains are
  turned down from Newton's defaults, which blow up a 0.1 kg block at 1 ms steps.
- `kinematic` has no dynamics: the props stay where they are, and the
  tetherball stays on the table. The trail and targets still work.

## Cost

On the RTX 3090, with nothing else on the GPU, a 2 ms LOX step takes 0.39 ms
for the plain arm and 0.61 ms with the playground. Each contact costs solver
time. Newton's default 10 cm contact gap gave about 85 contacts at rest:
every block touched the next two, and the hand touched the table below it.
LOX then ran all 16 of its iterations, 2.6 ms a step, slower than real time.
The scene's 1 cm gap (`GAP`) brings that down to 1–2 iterations. If someone
else is using the GPU, every step slows; `sim/realtime` shows it.

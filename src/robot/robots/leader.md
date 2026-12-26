# Drive the simulated arm with an SO-101

Run on the computer with USB access to the leader. Stop other teleoperation
processes using its port. With the usual leader calibration,
run `uv run main sim` (equivalent to `sim --robot arm`). The physical follower can stay
unplugged. The dashboard, limiter and rerun run as in the normal
simulation. Add `--no-leader` for the automatic sweep without USB.
The `demo` alias uses the same defaults. Use `sim --robot so100` for the SO-100.

Lox runs the closed rod linkage at 2 ms per step by default. Use
`--solver kamino` for the 1 ms PADMM solver or `--solver kinematic` for
immediate positioning without dynamic loads. Watch `sim/realtime` in
rerun. Below 1 the physics falls behind the clock.

Trio uses the [ribbed hand](../../../hardware/ribbed.md). The full trigger
stroke moves the thumb and fork from 50° open to −13.58° at first pinch.
The two hand encoders follow the rigid hinges. The simulator estimates
geometric take-up at the drums and leaves the unused splay line at zero.
Tension and spool extension estimates are available only for the wrist.
Trio parks roll and has no splay or fist command.

On Standard and Split, the [split-pad hand](../../../hardware/fingers.md) uses three simulated
pullers. The wrist still uses two equivalent servo axes. The five
`encoder_deg` channels report the two wrist angles and three representative
hinges (thumb root, index root and index splay). The other five hinges
appear under `pose_deg`. These are Newton angles. No finger angle boards
are specified. Dynamic runs show `line_N` for each tool line at the
simulated idler, before friction losses. Hand `torque` and `deflection`
refer to the winch, including preload. TPU geometry stays rigid.

For cable analysis, call `ArmSim.tendon_estimates()` on a posed simulator.
This runs only on request, outside control and drawing. It projects poses
into the tapered ±80° pitch and ±30° deviation envelope and uses all eight actual finger angles for geometric travel.

- `takeup_mm` is geometric shortening from neutral with fingers open and unsplayed.
  `drum_mm` adds estimated line extension relative to nominal pretension
  and spring return force. Positive means winding in.
- `unloaded_N` gives wrist tension at zero external torque, including the
  pose-dependent preload needed to retain tilt authority.
  `closing_upstream_N` estimates finger tension at the bank during closure
  against the opening spring alone. `bend_mm` gives the housing bend radius.

The split arm reserves space downstream of each fixed winder for future
sensors. These estimates use assumed compliance without sensor feedback.
The [routing model](../../../hardware/wide-wrist.md) omits cable dynamics,
friction reversal and contact loads. These signals do not measure grip force.

## Connecting one arm

- Plug in the leader and run `uv run main sim`. If it can't find a saved
  leader, unplug just the leader's USB cable and press Enter when asked.
  Plug it back in and press Enter again. Leave other USB devices connected.
  The simulator checks that the same device returned, saves its serial as
  `sim_leader` in the local `ports.json` and continues. No pair setup is needed.
- Until `sim_leader` is set, the simulator uses the physical pair's `leader`
  serial if available. Discovery keeps both physical assignments intact.
  A linked Git worktree without a local file also checks the main checkout.
- To bypass that file, identify the leader with `uv run lerobot-find-port`
  and use `uv run main sim --robot arm --leader-port DEVICE`. Replace
  `DEVICE` with the USB device path. A port or ID requires leader input.
- The default LeRobot calibration ID is `leader`. Use `--leader-id NAME`
  for another saved calibration. LeRobot shares the SO-100 and SO-101
  leader driver and calibration directory.
- For first-time calibration of just this leader, run
  `uv run lerobot-calibrate --teleop.type=so101_leader --teleop.port=DEVICE --teleop.id=leader`.
  The simulator never prompts to calibrate or rewrites calibration.
- On a lost connection, reconnect and restart the loop from the dashboard.
  Each start resolves the saved serial again. Explicit device paths must
  still point to the leader.

For full tuck and extension, teach the six [workspace references](workspace.md)
after desk calibration. That guide also covers recording one USB session and
replaying it with each mapping.

## Table-relative Cartesian control

On the USB machine, stop any other loop using the leader. Use the same
`--leader-id` and `--leader-port` options on all three commands if needed.

```bash
uv run main calibrate-desk
uv run main sim --robot arm --cartesian --play --solver kinematic
uv run main sim --robot arm --cartesian --play
```

1. Follow the 12 prompts. Rest the fixed handle lightly on the bare desk,
   keeping your fingers and the trigger clear. Touch near and far on the
   left, in the centre and on the right, first with the handle angled down
   and then pointing straight down. Spread the points out and press Enter
   at each touch. Ctrl+C cancels.
   The SO-101 model downloads on first use.
2. In the kinematic run, check a few **new** locations. The two clearance
   labels under the arms should be near zero at contact. Lift 10 mm and
   squeeze the trigger while holding the handle still. Then roll the
   wrist. Watch the two traces in Other
   (`play/leader_mm`, `play/arm_mm`). Check the physical leader against the
   twin if the leader reading varies systematically across the desk.
3. Stop that run and use the last command for physics. The arm reading
   comes from its simulated bodies, so it can lag or differ under load or
   when a block gets in the way. For the original joint mapping, omit
   `--cartesian`.

The plane fit uses the lowest point of the SO-101 leader's rigid handle
and wrist assembly, updating the contact points as it estimates tilt. It rejects
clustered or nearly collinear touches, tilt above 15°, RMS error above
4 mm or any miss above 8 mm. A failed fit leaves the previous file alone.
The fit lives in `~/.config/robot/desks/<leader-id>.json`. Use distinct IDs
for distinct leaders. Recalibrate once if you used the old follower-based
mapping. Repeat after moving the surface relative to the base or changing
the handle. Changing the LeRobot servo calibration file invalidates the
fit. Desk calibration never writes servo settings.

The mapper measures horizontal displacement from the pan axis to the fixed
handle frame and scales it by 2.6 to position the midpoint between the
thumb tip and the centre of the opposing pair. Height comes from the rigid handle assembly's signed
clearance above the fitted plane. Squeezing the trigger moves all three fingers while both
leader references stay fixed. The simulated wrist can move to compensate
for the changing grasp. Negative readings target zero.
The first 20 mm map 1:1. The gain increases smoothly to 2.6 by 100 mm,
so lifting from 100 to 110 mm adds 26 mm on the arm. Both planes extend
indefinitely for mapping. The reference height is the playground table
top even without `--play`. Only the finite table in physics has contact.

Inverse kinematics adjusts pan, lift, elbow and wrist flex, starting at
the previous solution. It prioritizes clearance, then horizontal position
and hand pitch, with a small preference for the direct posture. Forearm
roll, deviation and the fingers use the selected mapping and trims. The ±80° flex limit or crank stop can leave a large pitch error even
when the tips reach the desired point. Clearance uses the lowest vertex
of the palm or any of the three fingers.
The clearance excludes any attached payload.

## Keyboard trims

With SO-101 input or replay, use the dashboard or the POSIX terminal
running the command. The loop integrates held time on every tick. The
dashboard's **Keyboard & Bounce speed** slider scales keys and sweeps from 0 (paused)
to 1 (default, full no-load speed). Leader motion is independent.
Release to keep the offset in degrees. Press **0** to reset all nine.
Browser holds expire after 360 ms without a heartbeat. Terminal key
repeat renews a 60 ms hold because the terminal has no release events.

Pan, lift, elbow and roll use their geared output speeds. Hand rates follow the local slope of
each drum command, including spring take-up. Wrist rates use the three
line moment arms sampled at the nearest degree of flex and deviation.
In physics, the fastest winding line limits combined wrist motion.
The drum radii are half the pitch diameters in the bank spec. Loads
and stops can reduce actual speed.

| Axis | Decrease | Increase |
|---|---|---|
| Shoulder pan | J | L |
| Shoulder lift | K | I |
| Elbow flexion | H | U |
| Forearm roll | Q | E |
| Wrist flexion | Y | O |
| Wrist deviation | A | D |
| Pair splay (Standard and Split) | W | S |
| Thumb opening | R | F |
| Pair opening | T | G |

The trigger moves both sides together. For example, hold it
one quarter open and use R to close only the thumb. The other two fingers share
one curl drive. Stops can reduce the effect of a trim. Trims reset when
the loop restarts and stay out of the leader recording.

## Wrist mapping

`--wrist orientation` (default) matches the leader hand relative to its
forearm. The SO-101 bends then rolls. The arm rolls, bends, then deviates.
With the hand aligned straight along the forearm the two modes agree.
When bent, rolling the handle can also move the hand sideways. The result
is limited by ±76° roll and the tapered ±80° flex, ±30° deviation envelope.
Desk and workspace modes still adjust posture to reach their targets.
Workspace applies manual roll after solving, which can shift fingertip height.

Compare the same motion with the old independent joint mapping below.

```bash
uv run main sim --replay-leader session.jsonl --wrist orientation
uv run main sim --replay-leader session.jsonl --wrist direct
```

## Direct joint mapping (`--wrist direct`)

Each control cycle reads all six homed positions together. LeRobot checks
the saved calibration against the servos at connection. The servos already
apply the homing offsets, so the angle from the calibration pose is
`(reading − 2047) × 360° / 4095`, negated for reversed drive mode. Only
the trigger uses the saved travel endpoints, as 0–100% open. The twin
shows this fraction over the leader model's provisional 0–45° travel.
The trigger angle estimate does not enter the desk fit.

The [SO-101 leader model](https://github.com/TheRobotStudio/SO-ARM100/blob/141aea7bcac2744d92998e30268c413202a56f96/Simulation/SO101/so101_leader_new_calib.urdf)
defines the calibration pose. The [split elbow](../../../hardware/split.md)
allows guided folding from 139° to 180° at 90° lift. Its automatic sweep
demonstrates the fold and return. Standard stops at 139°. Both designs
preserve lift and reduce flexion to respect the
[crank stop](../../../hardware/elbow.md).

| Joint | Big arm target for leader angle θ |
|---|---|
| Shoulder pan | −θ |
| Forearm roll | 92.79° − θ from wrist roll, limited to ±76° |
| Shoulder lift | 76.03° − θ |
| Elbow flex | 73.83° + θ |
| Wrist flex | −2.21° − θ, limited to ±80° |
| Wrist deviation | 0° |

On Standard and Split, squeeze halfway for a centred pinch. From fully open to halfway, root
opening falls from 50° to 0° and splay from 18° to 0° per side. The next
quarter spreads the pair back to 18° while keeping the pinch curl.
The final quarter pulls all three fingers into a fist. Release in reverse.

In physics mode, inward pull waits for both yokes to reach at least 17°.
On a fast release the hand stays spread and commands at least 10° of
opening until all roots are nonnegative and all tips bend at most 30°.

Negative `thumb.pos` and `pair.pos` commands require full commanded splay.
They scale tendon travel to the fist at −45°. The measured root angle
reaches −45° before the end of the stroke as the distal joints continue
to 75°. Both curl channels share the grip limiter. Kinematic mode uses
the unloaded shape. See the [hand study](../../../hardware/fingers.md)
for the continuous load limitation on the physical pair drive.

## Checking alignment

Run `uv run main sim --robot arm --play --solver kinematic`.
Hold the calibration pose and then a few other poses. Compare the physical
leader to the small twin first. The twin uses the measured angles before
the big arm's limits. A consistent offset on the twin can mean the pose
used during calibration differed from the model's zero. Then compare the
directions of the big arm's links to the twin's. The arm rolls the
forearm before bending the wrist, while the twin rolls after bending.

Use a physics solver for [claw contact with props](../play/play.md#claw)
in the playground. The simulator does not enforce self-collision.

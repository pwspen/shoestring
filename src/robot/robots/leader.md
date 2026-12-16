# Drive the simulated arm with an SO-101

Run on the computer with USB access to the leader. Stop other teleoperation
processes using its port. With the usual `ports.json` and leader calibration,
run `uv run main sim --robot arm`. The physical follower can stay
unplugged. The dashboard, limiter and rerun run as in the normal
simulation. Add `--no-leader` for the automatic sweep without USB.
The `demo` alias uses the same defaults. Plain `sim` still sweeps the SO-100.

The leader drives the arm's full physics. The default `--solver lox`,
Kamino's LOX backend, steps 2 ms at a time at about 0.5 ms each on an
RTX 3090, so the ten steps of a 50 Hz control cycle (`sim`'s default
`--fps`) leave room to draw. Its loops stay closed within 0.02 mm and its
joints stay within a degree or two of the exact but slow PADMM backend
(`--solver kamino`: 1 ms steps costing 1.5–6.5 ms each, which never
converges on the four redundant rods) even under fast motion. Watch
`sim/realtime` in rerun: under about 2 the physics has little headroom,
under 1 it falls behind and the arm slows. `--solver kinematic` skips the
dynamics and poses each frame at the mapped targets with the rods closed,
drawing no torque, deflection or rod-force plots.

Why 2 ms: the arm's stiffest joint, the gripper behind its series spring,
oscillates at about 25 Hz, so a 2 ms step is 0.3 rad of that cycle. In a
slow sweep 2 ms steps drift 0.3° RMS from 1 ms ones and 4 ms steps 0.9°,
and the LOX step costs the same at any size.

## Connecting one arm

- The simulator looks up only the leader serial in `ports.json`. A linked
  Git worktree without that file also checks the main checkout.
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
large claw's tips. Height comes from the rigid handle assembly's signed
clearance above the fitted plane. Squeezing the trigger changes claw opening while both
leader references stay fixed. The simulated wrist can move to compensate
for the changing claw shape. Negative readings target zero.
The first 20 mm map 1:1. The gain increases smoothly to 2.6 by 100 mm,
so lifting from 100 to 110 mm adds 26 mm on the arm. Both planes extend
indefinitely for mapping. The reference height is the playground table
top even without `--play`. Only the finite table in physics has contact.

Inverse kinematics adjusts pan, lift, elbow and wrist flex, starting at
the previous solution. It prioritizes clearance, then horizontal position
and hand pitch, with a small preference for the direct posture. Wrist roll
and jaw opening keep their direct mappings and forearm roll stays zero.
Joint and crank stops can prevent a perfect match. The large arm uses its
simulated claw meshes for clearance, including both ribbed fingers and the housing.
The clearance excludes any attached payload.

## Direct joint mapping (`--leader`)

Each control cycle reads all six homed positions together. LeRobot checks
the saved calibration against the servos at connection. The servos already
apply the homing offsets, so the angle from the calibration pose is
`(reading − 2047) × 360° / 4095`, negated for reversed drive mode. Only
the trigger uses the saved travel endpoints, as 0–100% open. The twin
shows this fraction over the leader model's provisional 0–45° travel.
The trigger angle estimate does not enter the desk fit.

The [SO-101 leader model](https://github.com/TheRobotStudio/SO-ARM100/blob/141aea7bcac2744d92998e30268c413202a56f96/Simulation/SO101/so101_leader_new_calib.urdf)
defines the calibration pose. To align the upper arm, forearm, hand and jaw
hinge, `so101.LIKE_ARM` gives these conversions (rounded to degrees here).
The big arm copies its shoulder pan target to forearm roll, stopping at ±76°.
Panning therefore also turns the wrist bend plane. Wrist roll still has its
own control. The automatic sweep drives all axes independently.
The shoulder mount also limits how far down the forearm can point.
When lift minus flexion would fall below the [crank stop](../../../hardware/elbow.md),
the simulator keeps the requested lift and reduces elbow flexion.
From 139° to 154° flexion, both roll ranges narrow to zero and wrist
flexion converges on the angle that points the hand down. The gripper
remains independent. See [close-in work](../../../hardware/roll.md#close-in-work)
for the reach limits and the risk of lag during a fast fold.

| Joint | Big arm target for leader angle θ |
|---|---|
| Shoulder pan | −θ |
| Forearm roll | −θ from shoulder pan, limited to ±76° |
| Shoulder lift | 76.03° − θ |
| Elbow flex | 73.83° + θ |
| Wrist flex | −2.21° − θ |
| Wrist roll | 92.79° − θ |

## Tripod

`uv run main sim --robot tripod` uses the SO-101 by default. Add
`--no-leader` for an automatic sweep. Tripod supports direct joint control
in kinematic simulation. Desk and workspace mappings require `--robot arm`.

Shoulder, elbow and wrist flex follow the table above, with wrist flex
limited to ±15°. Leader wrist roll drives forearm roll at 92.79° − θ,
limited to ±76°. Sideways wrist tilt stays at zero.

Each finger opens linearly from 0° at the closed trigger. At full trigger
opening, the thumb uses 100% of its travel (30°), the index 75% (22.5°)
and the middle 50% (15°). The different slopes make independent actuation
visible. All three return to zero together.

## Checking alignment

Run `uv run main sim --robot arm --play --solver kinematic`.
Hold the calibration pose and then a few other poses. Compare the physical
leader to the small twin first. The twin uses the measured angles before
the big arm's limits. A consistent offset on the twin can mean the pose
used during calibration differed from the model's zero. Then compare the
directions of the big arm's links to the twin's with pan centred. Away
from centre the extra roll changes the hand orientation. The twin has no
forearm roll.

Use a physics solver for [claw contact with props](../play/play.md#claw)
in the playground. The simulator does not enforce self-collision.

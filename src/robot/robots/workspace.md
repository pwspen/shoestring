# Calibrated reach and replay

Use `--workspace` with the custom arm simulator. Plain `--leader` maps joints without a reach solve. `--cartesian` still uses the fixed horizontal scale.
See [SO-101 input](leader.md) for USB setup and the desk procedure.

## Teach your working area

Stop any other loop using the leader. Use the same `--leader-id NAME` throughout
for a nondefault calibration. Add `--leader-port DEVICE` for USB if needed.

```bash
uv run main calibrate-desk
uv run main calibrate-workspace
uv run main sim --robot arm --workspace --play --solver kinematic
```

Skip the first command if the desk fit is current. Hold still and press Enter
once at each workspace prompt. Keep pan centred for the first four.

1. Fold the elbow all the way in. This teaches the gesture for full tuck.
2. Settle into a typical working posture, 5–15 cm above the desk.
3. Extend forwards with the handle horizontal and clear of the desk.
4. Lift as high as you comfortably can.
5. Return to working posture and sweep left.
6. From working posture, sweep right.

The terminal shows the measured reach, clearance, pan and elbow at each step.
Spread the first three reaches by at least 4 cm per step and their elbow
angles by 20° per step. Raise at least 6 cm from working to high. Sweep
at least 25° each way. An invalid or cancelled teach leaves the old file in
place. The references live in `~/.config/robot/workspaces/<leader-id>.json`.
A changed desk file invalidates them. The desk fit itself checks the servo
calibration and leader model. No servo settings are written.

## Check the feel

First try tucking, reaching out and returning slowly. The tuck uses
139° of elbow flexion and −80° of wrist flex. With the trigger halfway at pinch,
the lowest finger sits at the pan mounting face, 34 cm above the playground
table. Horizontal extension reaches about 12.9° of elbow flexion on the split
arm, where the wrist and elbow align with the shoulder. Standard reaches
its 18° command limit. **Deep elbow
flexion deliberately takes priority over desk contact.** Unfold the elbow
for table work. Test straight sweeps and small lifts from the desk. Remove
`--solver kinematic` to compare with physics, including lag and prop contact.

Rerun shows the calibrated sweep and reach projected onto each base plane.
Enable the leader twin to see its outline. These are reference outlines.
Useful reach depends on height, finger angles and hand orientation. Orange
marks the request and teal shows the simulated result. Each uses the midpoint between the thumb and the centre of the pair in XY and the lowest point on any finger or the palm for Z.
The label shows active limits and distance between the two points in mm,
also logged as the `error_mm` series in `workspace`. The actual pose is sampled
before sending this cycle's new goal, so motion can register a tracking
error even in kinematic mode. Enable the tip trail for both paths and use
its fade time to change their length.

## Compare the same input

```bash
uv run main sim --robot arm --workspace --play --record-leader /tmp/reach.jsonl
uv run main sim --robot arm --play --replay-leader /tmp/reach.jsonl
uv run main sim --robot arm --play --replay-leader /tmp/reach.jsonl --cartesian
uv run main sim --robot arm --play --replay-leader /tmp/reach.jsonl --workspace
```

Stop between runs. Recording needs a fresh filename on each start, including
a dashboard restart. Use the same solver and FPS for comparisons. Add
`--solver kinematic` to isolate the mapping. The file holds time in simulation
seconds and calibrated joint radians before mapping or limiting. Replay
interpolates them at the simulation clock and holds the final sample until
stopped. It never opens USB. Direct replay only needs the file. The other
modes use local calibration for the same leader and verify the servo file
against the recording. Game targets and contact outcomes can vary.

## How the mapping works

The leader adapter projects the fixed handle onto its forward direction,
measures rigid clearance against the fitted desk, and supplies aligned
angles. Pan and radius use monotone cubic interpolation through the taught
references. The first 20 mm of ordinary desk lift map 1:1. The horizontal
span narrows on descent using the folded and vertical forearm references
at pedestal and table height. Trigger travel controls all three fingers.

The solver tracks forward reach, clearance, pitch and forearm roll with
deviation from the [wrist mapping](leader.md#wrist-mapping) and a preference
for staying near the last solution.
It includes the joint limits, crank stop and 139° fold cap. The simulation
doesn't check arbitrary self-collisions or guarantee clearance during motion.

# Drive the simulated arm with an SO-101

Run on the computer with USB access to the leader. Stop other teleoperation
processes using its port. With the usual `ports.json` and leader calibration,
run `uv run main sim --robot arm --leader`. The physical follower can stay
unplugged. The dashboard, limiter, Kamino and rerun run as in the normal
simulation. Omit the leader options for the automatic sweep.

## Connecting one arm

- The simulator looks up only the leader serial in `ports.json`. A linked
  Git worktree without that file also checks the main checkout.
- To bypass that file, identify the leader with `uv run lerobot-find-port`
  and use `uv run main sim --robot arm --leader-port DEVICE`. Replace
  `DEVICE` with the USB device path. A port or ID implies `--leader`.
- The default LeRobot calibration ID is `leader`. Use `--leader-id NAME`
  for another saved calibration. LeRobot shares the SO-100 and SO-101
  leader driver and calibration directory.
- For first-time calibration of just this leader, run
  `uv run lerobot-calibrate --teleop.type=so101_leader --teleop.port=DEVICE --teleop.id=leader`.
  The simulator never prompts to calibrate or rewrites calibration.
- On a lost connection, reconnect and restart the loop from the dashboard.
  Each start resolves the saved serial again. Explicit device paths must
  still point to the leader.

## Joint mapping

The simulation uses the leader's calibrated travel. Midpoints map to
midpoints and endpoints to the simulated limits. The two arms have
different geometry, so the hand paths will differ. Signs follow the
[SO-101 joint axes](https://github.com/TheRobotStudio/SO-ARM100/blob/main/Simulation/SO101/so101_new_calib.urdf).

| Leader | Simulated arm | Sign |
|---|---|---|
| Shoulder pan | Shoulder pan | − |
| Shoulder lift | Shoulder lift | − |
| Elbow flex | Elbow flex | + |
| Wrist flex | Wrist flex | − |
| Wrist roll | Wrist roll | − |
| Gripper | Jaw opening in percent | + |

Forearm roll stays commanded to 0°. The jaw is a visual and joint model.
The simulator does not enforce self-collision or simulate grasp contact.

# hardware

Design notes for the next arm: a 6-DOF, force-controlled arm with three
GIM8108 QDD motors at the shoulder and STS3215 servos in the forearm, replacing
the SO-100 follower that the code in `src/robot/` currently drives.

- [arm.md](arm.md): agreed design decisions, numbers, parts to buy, open directions.
- [learning.md](learning.md) maps out continual identification of the arm, tendon hand and grasped objects.
- [balance.md](balance.md) covers the slide frame, joint stops and impact limits.
- [shoulder.md](shoulder.md) estimates bending and twist in the motor mount.
- [elbow.md](elbow.md) covers the shared lift and elbow capstans, assembly and clearance checks.
- [lift-study.md](lift-study.md) screens mounting the lift motor below the drum.
- [roll.md](roll.md) covers the metal fork, roll drive and folded reach.
- [split.md](split.md) covers the split elbow and external tendon prototype.
- [vision.md](vision.md) covers the split arm camera placement and trial brackets.
- [camera-rig.md](camera-rig.md) covers the handheld two-camera rail for live capture.
- [cut-jig.md](cut-jig.md) covers printing and calibrating the sleeve length gauges.
- [fingers.md](fingers.md) covers the jointed split-pad tool and force estimates.
- [paddle.md](paddle.md) studies a compliant fork, thumb and suspended palm.
- [ribbed.md](ribbed.md) studies the tapered finger and internal tendon channel.
- [finger-v0.md](finger-v0.md) covers the hand-pulled PETG and TPU print kit.
- [tripod.md](tripod.md) covers the 45° reference, shared shaft stack and sensed fingers.
- [wide-wrist.md](wide-wrist.md) covers the default six-line wrist and its hardware checks.
- [tool.md](tool.md) defines the moving plate, cable handoff and tool change.
- [wrist.md](wrist.md) keeps the two-loop pitch and roll reference.
- [tendon.md](tendon.md) covers the standalone tension sensor bench fixture and its calibration.
- [pendulum.md](pendulum.md) covers the unpowered double pendulum fit kit.
- [trio.md](trio.md) covers the three-axis PETG fit prototype and temperature interface.
- [bom.md](bom.md) estimates the cost of one printed Trio arm with the proposed gravity springs.
- [bench.md](bench.md) covers the standalone GIM8108 torque fixture and initial checks.
- [capstan-bench.md](capstan-bench.md) covers the standalone printed 2:1 transmission test.
- [winch.md](winch.md) covers the two-piece STS3215 horizontal load-cell fixture.
- [wrist-rig.md](wrist-rig.md) covers the expandable wrist and finger bench with top-mounted winches.
- [xdrive.md](xdrive.md) covers Rust commissioning on the XDrive Mini with an external MT6701.
- [encoder-fixture.md](encoder-fixture.md) covers the adjustable stock Mini hand-turn fixture.
- [bank.md](bank.md) covers the rolling forearm actuators and their fit checks.
- [datasheets/](datasheets/README.md): vendor PDFs for the motors, servos and drivers.
- `*.plot.json`: exo plot specs referenced from the documents.

Rules for this folder:

- Documents only, no code or CAD. Parametric part generators belong in `src/`.
- Record decisions and the reasoning behind them, with rough numbers where they
  drove the choice. Mark estimates as estimates; mark datasheet figures as such.
- When a decision changes, edit the document rather than appending history;
  git keeps the old version.

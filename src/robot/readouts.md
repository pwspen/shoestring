# Readouts in rerun

The default layout shows the arm, one **Load (N·m)** plot and the event log.
The plot uses the `motor_load` series logged with each drawn frame.
`Actuator.plot_load` selects the motors independently of control and telemetry.

- The new arm shows its three GIM8108 motors for shoulder pan, shoulder lift
  and elbow flex. The four forearm servos still drive their joints.
- The SO-100 shows all six servos. Live torque is an estimate from the
  absolute reported load percentage times rated stall torque.
- Simulation uses the magnitude of each actuator's torque before adding
  gravity springs or rod reactions. Joint torque is divided by the drive
  ratio to get motor output torque. Kinematic runs leave the plot empty.

The limiter settings do not scale the plot. The event log still reports
holds, alarms and recovery for every joint. Current, temperature, voltage,
speed, position, goal and leader target remain under `readings/<key>` at
20 Hz for inspection in a custom view. See [viewer.md](viewer.md) for
the raw load and simulation diagnostics.

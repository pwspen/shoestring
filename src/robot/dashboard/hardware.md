# Hardware configurations

A configuration names what is on the output shaft: the bare motor, a rod or
the double pendulum. One is installed. It is the first control on the
[motor page](motor.md), and every model on the page uses its values:

- acceleration per amp for velocity and position control
- N·m per amp for torque formulas, plots and inertia
- which control types are offered, since Balance and Identify links need the
  pendulum
- starting values and models in the fit workspace

Motor constants (torque per amp, rotor inertia, gearing, friction) belong to
the motor. Editing them in one configuration changes them in all of them.
Each value is marked **Assumed** or **Measured**.

## Changing it

Disconnect USB, then pick another configuration or press **Edit**. **Add
hardware…** makes a new one. Saving installs it and reloads the page. A page
opened before the change cannot connect or start a run. They are saved in
`motor-control/hardware.json`. Until its first save the server reads the
pendulum from the older `rig.json`, which it never rewrites.

Pendulum firmware is built for one set of links. If the board has other
links, the page says so and blocks Balance and Identify links until a
[verified deployment](motor.md#double-pendulum). Other control types run on
the installed firmware.

## Fitted terms

The [fit workspace](fitting.md) can store inertia, gravity torque, bias,
viscous drag and extra low-speed drag beside the entered values. Inertia and
gravity replace what the dimensions predict and belong to the load. Changing
a dimension clears them. The others belong to the motor. They feed the
[disturbance split](disturbance.md) and later fits, never the controller's
gain or the pendulum firmware. Empty a field in the editor to drop one.

## Acceleration per amp

This is torque per amp over the inertia at the shaft. A free upper link
hangs in line and turns with only part of its inertia, so the pendulum uses
`a − b²/d` of its mass matrix instead of `a`. With both links locked
straight the true value is several times lower, and response is slower.

## Recorded with each run

A run stores a full copy: name, kind, values, their provenance and a
version. Later edits never change it. Fits combine runs of the same kind and
dimensions, and save only to the installed load. The single-body live estimate runs for the
motor and rod only.

Runs from before configurations show **Unknown hardware**, except Identify
links runs, which recorded their pendulum. In **Recent runs** assign a
configuration to one of them or to all. A hand assignment stays marked and
can be changed. A recorded copy cannot.

## Adding a kind

Declare its fields in `HARDWARE` in [motor_fields.py](motor_fields.py), its
mass and gravity terms in [hardware.py](hardware.py) and its summary in
[motor-hardware.js](motor-hardware.js).

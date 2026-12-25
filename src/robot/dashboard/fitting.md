# Fit workspace

`/motor/fitting` is the one place that turns saved motion into mechanical
parameters. It fits one equation to measured q current:

```
torque = inertia · accel + gravity · sin(angle − down) + link reaction
       + (drag + extra · exp(−(speed / 2 rpm)²)) · tanh(speed / transition)
       + viscous · speed + bias
current = torque / torque constant
```

The terms are fitted together because an error in one lands in the others.
A 10° zero error looks like 110 mA of friction on the pendulum.

## Using it

1. In **Recent runs** add runs and press **Fit these runs**, or press
   **Select all of this load** in the workspace. Any Torque, Velocity,
   Position, Impedance or Identify links run works, from any session.
2. Pick load models. Use rigid for a fixed load. The link models infer the
   unmeasured upper link from rest at down. Only the nonlinear one handles
   wide swings.
3. Set terms to Fixed, Fit or Sweep. Extra low-speed drag starts Fixed at
   zero. Fit it and keep it only if the prediction improves.
4. **Fit**, compare with the saved hardware, then **Save selected**.

Wide arcs, several speeds and both directions separate the terms best.

## What is left out

Samples are masked and the run stays:

- voltage or thermal limiting, low voltage headroom and missing reports,
  with the width of the smoother around them
- speeds below 0.1 rpm, where static friction can hold any current

High d current and past warnings are ignored, since measured q current still
gives the torque. A run with under a second left is listed as left out.

Only two things stop a fit. The runs must share a load, meaning the same
kind and dimensions. Estimates such as drag may differ, and today's are used
if that load is installed. A fixed **Down** needs a single encoder session,
because every session has its own zero.

## Reading the result

**Prediction of unseen motion** is the number to trust. Each run is predicted
by a fit to the others, in up to eight groups. Chosen validation runs are
used instead when there are any, and a single run has its last quarter
predicted from the rest. A session that only appears in the predicted runs
gets its zero from them, marked *Zero from this run*.

Standard errors treat each second of residuals as one observation. Terms that
the motion cannot separate read Unresolved. Warnings never hide a result.

Current cannot reveal torque per amp, which scales every torque. Voltage
against speed gives an independent value before gear losses, and a warning
appears when they differ by over 10%. An external torque reference is better.

**Breakaway** uses runs whose 1 kHz trace starts at rest: 30 ms still, then
two 30 ms intervals of progress. It is the largest 5 ms mean current just
before motion, less the fitted gravity and bias. Rotor motion can include
gearbox play, so it does not establish a safe starting current.

## Saving

Disconnect USB first. Drag, transition and torque per amp become the motor's
values. The pendulum firmware is built from those, so Balance needs a new
deployment. Inertia, gravity, bias, viscous and extra drag are kept beside
the dimensions, see [hardware](hardware.md#fitted-terms). A rigid fit of the
pendulum cannot save inertia, since it lumps in the free link. Recorded runs
never change.

**Show down on motor page** shares the zero of the newest encoder session.
Verify it and mark zero by hand. No fit starts motion or changes a gain.

Warning thresholds are in `[identification.fit]` of `motor-control/motor.toml`.

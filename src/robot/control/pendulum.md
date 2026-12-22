# Double inverted pendulum

Open **Double pendulum** at `/motor/pendulum`. The two heatmaps compare
staying inside the capture limits with actually settling. Tap a cell to
compare all three estimators. The independent check always uses full reach
and zero ballast, regardless of cell selection.

Run `mise run pendulum` to regenerate the dashboard snapshot from
[pendulum.toml](../../../motor-control/pendulum.toml). It takes about a
minute and never connects to a motor. For a separate result using newer
recordings, run

```sh
mise run pendulum -- --history motor-control/runs.sqlite3 --output /tmp/maps.json
```

Review the aggregate `config.noise` before replacing the TOML noise section.
Regenerate the snapshot after a configuration change. Only the aggregate
statistics and simulation results belong in the repository.

## Calibration

The initial snapshot uses 50 stored single-motor runs from December 21,
2026. Divide fault-free drive telemetry into disjoint windows within each
run, resetting on excessive gaps, repeated ticks or state changes. A rotor
span at most three counts qualifies as quiet. Use the median within-window
sample standard deviation of quiet rotor counts and of moving measured
minus target q current. The latter includes actual ripple, tracking error
and timing effects. Only eight quiet windows qualified. The records give
no direct measure of the joint friction, backlash, absolute angle bias or
1 kHz noise spectrum. The model uses independent samples and subtracts
the approximate quantization variance before rounding encoder readings.

## Mechanics and feedback

Both intact thin-walled tubes rotate in parallel vertical planes. The
lower tube ends at the passive hinge. Sliding the motor pivot or upper
clamp changes the signed center-of-mass lever without trimming either
tube. End pivots are ideal limits. Real clamp clearance, fastener loads,
out-of-plane bending and interference require separate checks. The joint
assembly is a point mass. Ballast is a point at the upper tip.

The nonlinear plant integrates absolute angles from vertical with
semi-implicit Euler. It includes reflected rotor inertia, gravity,
velocity coupling, smooth opposing hinge and motor torques, current lag,
ripple and command saturation. The motor constants are provisional
[bench values](../../../firmware/rust/src/model.rs). A smooth drag curve
cannot reproduce breakaway friction. The stress case changes torque gain,
drag, lag and noise together. Use the other cases to isolate effects.

For each geometry, linearize at upright and solve the discrete LQR
problem. The controller compensates nominal motor drag using estimated
velocity. The time-varying Kalman filter starts at zero upper tilt
with a broad prior. Its inputs are motor angle and elapsed-interval Iq,
optionally corrected with a first-order current prediction. The third
method adds relative hinge angle. Only the simulated plant and scorer
have access to true upper angle. All methods share releases and noise
draws. Regulator scale was explored with a separate development seed.

A trial begins at rest with independent uniform tilts. Exceeding either
tilt limit or the output speed limit permanently fails the trial. Settling
requires both true tilts and speeds inside their bands continuously over
the final interval. The short horizon cannot establish indefinite stability.
The existing motor firmware does not implement this balance controller.

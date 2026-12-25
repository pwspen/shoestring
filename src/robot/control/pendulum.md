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
## Assembled arm

The [Motor Control mode](../dashboard/motor.md#double-pendulum) starts with [swing-up](#swing-up) and uses a separate
design point. Run `mise run balance-design` to simulate the assembly and
generate the Rust matrices. Also regenerate the map snapshot after TOML edits.
The fit-kit distances are 392.2 and 444.2 mm. The lower tube extends 13 mm
past the hinge, so its center is 176.6 mm from the motor axis. Both tubes
weigh 125 g in the model. The 40 g hinge remains an assumption.

The shared model accepts independent `lower_` and `upper_` overrides
for `length_mm`, `mass_g` and `od_mm` in `[assembly]`, with defaults from
`[tube]`. Assembly `tip_g` defaults to zero. The design maps continue to
use common stock. The optional assembly inputs `hinge_damping_nm_s` and
`bias_nm` are hanging fit references only. The upright controller and
hanging firmware observer still omit those torques. Gear ratio and
encoder resolution are fixed by the firmware implementation. Changing
them offline cannot make the board support different hardware.

The [installed hardware](../dashboard/hardware.md) overrides the
assembly locally. Save prepares a private firmware build with a design ID
derived from the reference TOML and physical values. Only an explicit
confirmed deployment runs the [bench installer](../xdrive.md). Repository
coefficients, maps and the results below describe the original fit kit.

The assembly overrides the map's current cap and current correction. The
3% correction reduced jitter in the matched development case. It also
makes a wrong current model more consequential. The firmware uses the
previous applied request with mean Iq over the elapsed millisecond.
The isolated upright study starts its filter with the measured lower angle and zero upper angle.
A stuck or externally held lower link can produce a false upper estimate.

Each row below uses 256 three-second simulations, seed 8235, zero ballast,
a lower start within 36 counts of upright, and an upper start within ±3°.
The first request is zero. The model limits request changes to 0.1 A/ms.
Loss includes a true fall or either estimate reaching the tilt limit.
The settle bands apply continuously over the final 500 ms.

| Condition | Lost | Settled | Median peak A |
|---|---:|---:|---:|
| Matched | 0 | 186 | 0.249 |
| 1 mN·m hinge drag | 0 | 2 | 0.299 |
| Same drag and double noise | 0 | 0 | 0.364 |
| Combined stress | 256 | 0 | 1.000 |

Combined stress includes 3 mN·m hinge drag, 20% more motor drag,
double noise, 50% longer lag and 10% less torque per amp. The
simulation omits the actual current PI, voltage rails, thermal trips,
support release and mechanical stops. These figures cannot establish
hardware safety or predict real capture probability.

## Hanging dynamics

[Identify links](../dashboard/motor.md#identify-links) uses a small-angle model
about the downward equilibrium. Let x and y denote absolute lower and
upper angles. The mass matrix has diagonal a, d and off-diagonal b.
Gravity stiffnesses g and h are positive. With relative hinge damping c,

    b x″ + d y″ + h y + c (y′ − x′) = 0
    a x″ + b y″ + g x + c (x′ − y′) + drag(x′) + bias = Kt Iq

The firmware propagates z = y + (b/d)x with c = 0, starting from rest.
This avoids differentiating encoder counts twice. The offline fit varies
c, a, motor drag amplitude and bias, keeping the remaining terms fixed.
It decodes actual Iq and encoder increments from the motion trace. Gaussian
smoothing uses σ = 16 ms. Fit roughly every 10 ms with 80 ms margins
around the split and trace ends. The final second by default tests current
prediction conditional on measured motion. The passive response carries
over from the start of the run.

Friction at breakaway, a nonvertical start and errors in the torque
constant can bias all three reported parameters. Viscous damping here has
different units from the friction torque in the upright stress study.
Set sweep and fit parameters in Learn links. Each recording retains its
own settings. The dashboard saves edits in `motor-control/learning.toml`
separately from the compiled assembly design in `pendulum.toml`.

## Swing-up

Open `/motor/swing` to replay the installed geometry from hanging. The
planner uses absolute angles from down. Positive π is upright. The optimizer
chooses when to catch within five seconds. Each candidate gets two more
seconds of balance, including a final half-second settling check. A five-second
swing therefore runs for seven seconds in simulation, rehearsal and drive.
Mode 8 identification is independent of this plan.

The cross-entropy search samples 512 piecewise-linear current sequences
per round, retaining 24 elites for 50 rounds. Endpoints are zero. The
score penalizes final angle and rate error, high shaft speed and effort.
Bounded least squares refines the winner at 5 ms and 1 ms. The default
build uses saved fit-kit knots in `swing.py` for reproducibility. Other
assemblies retain the original seed 42 trajectory as a baseline so older
board IDs still refer to the same currents.

**Optimize swing** starts with 1.8, 2.2, 3.4 and 5 second swings using
seeds 1–4. Later batches sample a new time in each of four bands from
one to five seconds, in 100 ms steps. Each also replays the previous
winner with the same two-second balance window.
Both angles target +π continuously. An extra revolution would create a
jump when the catch takes over. Even seeds try gentler currents up to
1 A and speeds up to 60 rpm. Odd seeds explore a wider range. All use
the lower of the configured speed and firmware trip speed, respect the
configured peak current and penalize estimated current exposure before
derating. The final replay checks exposure at each millisecond.

Replay every refined candidate and the previous best against the same
2,048 simulated rigs, releases and noise streams. Rank by settled count,
then trials within limits, then shorter swing. Exact ties keep the
incumbent. After selection, independently check the winner on 8,192
fresh trials. This check does not affect selection. Its seed follows the
saved search cursor, so reload and Prepare reproduce it. The unperturbed
replay is a separate demonstration outside both samples.

[Simulation assumptions](swing_trials.py) are independent Gaussian draws
per trial, held constant throughout the run. Relative standard deviations
are 5% torque constant, 10% motor drag, 5% rotor inertia and 2% for each
link and attached mass. Absolute spreads are 1 mm for tube dimensions
and pivot locations, 0.4 ms current lag, 0.5° hanging zero, 2° passive
starting tilt and 1 mN·m bias torque. Use absolute normal draws for hinge
friction (0.5 mN·m) and damping (0.1 mN·m·s/rad). Enforce physical signs,
reject impossible geometry and recompute inertia and gravity terms.
The gear ratio, encoder resolution, local gravity and controller stay
fixed. Offset the true lower angle without revealing the mark error to
the observer. Preserve the configured sensor noise and current ripple.
These assumptions are sensitivity estimates, not fitted confidence bounds.
The separate upright study still uses its configured cases and trial count.

The dashboard saves the winning current knots and search position locally
for the hardware values, pendulum settings and firmware limits. Earlier
winners remain available to identify the installed firmware. A saved
sequence and balance window contribute to the firmware design ID.
Original plans retain their compiled 2.2 s swing and configured total time.
Prepare builds the saved winner. A change to the winning sequence or
timing requires a fresh build before deployment.

Linearize along the rollout and solve backwards for tracking gains with
the upright LQR terminal cost. Compute Kalman gains for four motion states
and five persistent parameter errors using the nominal path at 1 kHz.
Store the reference, current and tracking gains at 20 ms intervals (25 ms
for swings over four seconds). The nine observer gains use a separate
table at an integer multiple of that interval. The tables share 320
intervals plus two terminal rows to fit the application flash budget.

The planner and firmware interpolate the same scaled signed integers.
The first correction supplies the initial row and the last row holds to
run end. At 1 kHz the board propagates the nonlinear estimate and corrects
it from the motor encoder and Iq. At handoff both estimated angles and
rates must meet the configured capture bands. Upright LQR keeps the
estimate and uses nominal drag compensation. The independent measured
angle guard follows the reference throughout.

Validation checks both true and estimated capture, base speed and modeled
current exposure. Report the fraction that stayed within limits and the
fraction that also settled. Scores are advisory and never enter the
compiled controller. Motor-only inference can miss a real fall.
The model omits mechanical interference, breakaway, voltage saturation
and interrupt timing. A simulation does not commission the rig.

## Offline observer comparison

Run `mise run swing-observer -- DESIGN_ID` with a saved swing whose current
knots are available for the selected hardware and model. The command reads
the local plan history without contacting the board. It cannot verify which
design is installed. “Legacy” uses the v2 four-state observer and
“Adaptive” uses the v3 firmware schedule with the same current knots. It leaves the planner, firmware and deployment record unchanged.

The adaptive observer estimates torque scale, drag, torque bias, current
lag and encoder zero from the motor angle residual. Each estimate starts
at nominal, persists across the catch and is bounded to four assumed
standard deviations. Prediction uses requested and measured current.
An offline comparison cannot measure execution time on the board.

The search sample includes the same new filter with parameter learning
disabled. The independent sample compares only the legacy
and adaptive filters. Use a fresh nonnegative `--batch` after further tuning.
Speed and simultaneous speed/exposure trips are separate counts. Final
band misses count surviving trials and can overlap. The matched study
isolates each noise source with the controller gains held fixed.

When both runs have enough shared history, `build/upper-angle.plot.json`
and `build/upper-speed.plot.json` show median absolute estimation error.
Each pair ends at the last 5 ms sample at or before the baseline speed
trip. Only pairs active for that entire window contribute.

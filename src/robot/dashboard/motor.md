# Supervised XDrive bench control

Open `/motor` from the same robot site as the other tools, using a browser
at the bench. The server owns the paired USB port. The browser sends
commands to the same site and needs no USB access. Close other serial
tools first. The [local updater](../xdrive.md) handles
first installation and recovery separately. Only the paired XDrive running the Rust bench
application can connect. The dashboard verifies the USB identity and
requires valid RUST1 telemetry before it offers a command.

Choose **Connect server USB**. Anyone who can access the robot site can
claim an available controller. Restrict site access to trusted operators.
The server checks the browser origin and opens the paired CDC device
exclusively. The connection identifier
is private to the page and expires on disconnect. It provides session
isolation only. The page never accepts arbitrary serial data or exposes DFU.

## Rust bench

Use the [Rust installation procedure](../xdrive.md#rust-bench-over-usb) and
[commissioning checks](../../../firmware/rust/rehearsal.md#commissioning).
The paired Rust board boots with the driver disabled. Connecting polls
snapshots at about 50 Hz by default. **Check** exercises the actual PWM pins with
the gate low. **Hold to run** raises the gate, calibrates and starts
driving automatically if the checks pass. Review saved settings first.
Release stops the drive. A fault requires inspection and a hardware reset.

## Fit workspace

Record a slow wide arc and a few steady turns in both directions, for
example ±2, ±4 and ±6 rpm. The fits need varied speed and angle.

1. Keep the USB session and installation unchanged. Open **Fit workspace**
   from Calibration or Recent runs. Choose Train for the slow arc and
   Validate for a different speed. Without a validation run the last
   quarter of each run is reserved, with a gap for filtering. Different
   encoder frames cannot be combined. Reconnects and lost tracking start
   new frames. A legacy run can be fitted alone relative to its own start.
2. Compare rigid, linearized and nonlinear link models on the same data.
   The [hardware](hardware.md) recorded with the runs initializes the parameters. Fixed holds one value, Fit
   searches within bounds and Sweep enumerates an inclusive grid. A zero
   start for free down uses a sine and cosine estimate when possible.
   Up to 32 model and grid combinations are scored on training current.
   Inspect prediction RMS, residuals by angle and speed, and per-run R².
   Parameter errors are local linear estimates. Filtering, correlated
   samples and missing physics can make those estimates optimistic.

Angles are signed about the shaft. For a rigid load the gravity term is
`G sin(angle − down)`. Down locates the rotating center of mass, which can
differ from the link axis. A periodic cable load can mimic gravity.
The two-link models infer the unmeasured upper link from rest at down.
The nonlinear model integrates its passive equation using measured lower
motion. The linear model cannot separate a constant bias from a shift
in down. Short arcs, one direction, weak gravity, poor conditioning,
active bounds and poor validation can also prevent a reliable result.

**Fix down for next fit** keeps the angle in the workspace. A resolved
nonlinear fit can show the shaft offset on the motor page in the same
browser, hardware and encoder session while checked and gates off. Verify
alignment independently and mark zero manually. No fit can authorize
motion. The existing quick hanging replay assumes the recording started
at down. Use the workspace to test that assumption.

Only drag, drag transition speed and torque per amp map directly to
hardware values. Select estimates to adopt, disconnect USB and confirm
the save. This clears measured flags on those terms. Effective inertias and gravity moments do not uniquely
identify tube dimensions or masses. Runs are never rewritten by a fit.

## Double pendulum

**Use Rehearse only until the mechanical setup and controller are
commissioned.** The [printed fit kit](../../../hardware/pendulum.md) has no
dynamic rating. Neither firmware timing nor balance has been checked on the
assembled rig. The upper angle is inferred from motor feedback and can miss
a fall. A fault or release leaves both links free to fall.

Enter the pivot distances, hinge mass, tip load and both tubes in its
[hardware configuration](hardware.md). Saving links the board has not been
built for computes coefficients, simulates the assembly and builds a private
image under **Pendulum firmware**. It never opens USB. **Prepare** repeats
this, including after a server restart. The image stays in memory until
replacement, deployment or restart.

Review all four cases. The matched simulation must lose no releases and
settle at least one. The drag, noise and stress cases show sensitivity.
Even the reference rig loses every combined stress trial. These tests
cannot establish safe balance. Nonzero bias and hinge damping are for
offline replay only. Preparation rejects them and unsupported gearing
or encoder resolution. Preserve real measurements if a check fails.

**Deploy to board** is only for the [paired, unloaded bench](../xdrive.md#software-dfu-on-the-paired-unloaded-bench).
Remove the links, secure the bare motor, verify the supply, keep the cutoff
in reach and leave USB attached. Confirm only while present and clear.
Anyone with site access can request an update. Keep the site restricted.
The installer checks stationary idle, writes and reads back the prepared
image and checks the design ID after reboot. An interrupted or failed installation keeps powered pendulum modes blocked
until a verified deployment. There is no automatic retry.
Recommission before using the assembly. **Identify links** and **Balance** both require matching firmware and their own gate-off rehearsal.
The board reports its lengths on connection. Older versions may need a
rehearsal to identify a known design. Existing recordings stay unchanged.

1. Keep power disconnected. Weigh the completed hinge, measure the two
   lever distances and verify clearance, bearing friction and slip marks.
   Check [the assembly model and stress results](../control/pendulum.md#assembled-arm)
   before relying on the assumed geometry. Verify dynamic capacity of the
   stand, mount and clamps, independent catches for both links, a clear
   sweep, a hands-free release fixture and an independent power cutoff.
2. Follow the [unloaded installation](../xdrive.md) and commissioning
   procedure separately. On the isolated bench select **Balance**
   and **Rehearse**. The board runs a synthetic swing and catch with EN_GATE low.
   Wait for checked idle. A mismatched design or ordinary Check cannot arm
   balance. Rehearsal tests computation and timing only.
3. For a commissioned rig only, let both links hang still with gates off.
   Use **Mark hanging** after rehearsal. Only the lower angle is measured.
   Moving it more than 36 counts (about 0.1°) from zero or exceeding the
   12°/s settling speed prevents starting.
4. **Hold to balance** starts offset calibration and rechecks the zero.
   Expect a backswing followed by a full upward sweep. Keep the entire
   swept volume clear. Never restrain or catch the links by hand.
   Release or Stop ends the run. Confirm gate-off and recheck before
   another attempt. A missed catch ends the run without retrying.

The [swing-up planner](/motor/swing) replays the plan for the installed
assembly. **Optimize swing** runs a fresh offline search. It cannot alter
the board or start a run. See the [planning and validation method](../control/pendulum.md#swing-up).
Review the swing and catch cases separately. A failed matched swing check
disables mode 7 in that build while leaving Identify links available.

The mode's drive settings come from `pendulum.toml` `[assembly]` and
`[simulation]`: currently 1 A peak, 500 mA sustained, 3 V per axis, 30°
tracking error and 3 seconds at 60 rpm. The firmware only caps them at the
hardware limits in [limits.toml](../../../firmware/rust/limits.toml).
It shares current PI settings and warnings. On the position chart the solid line
is the measured lower angle and the dashed line is the estimated upper
angle. Both are absolute from hanging down for swing-up runs. Recent runs and CSV retain these
angles, Iq, request, settings and stop outcome at dashboard sample rate.
The upper estimate freezes when feedback stops. No single-rod fit applies.

### State view

The [installed hardware](hardware.md) is always drawn above the charts and
keeps moving while the gates are off. Angles are from hanging down, positive
clockwise in the drawing. With USB closed it shows the last pose in grey.

The shaft angle is measured. The upper link has no sensor, so the server
estimates it from the measured shaft motion and the recorded links, at the
50 Hz telemetry rate, and draws it dashed. The estimate starts from the marked
pose and cannot see a push, an obstacle or a link of a different weight.
During Balance and Identify links it shows the firmware's own estimate.

The board does not know its angle after power-up, so each USB session assumes
the hardware hung still when it connected. With everything hanging still and
gates off, **Mark hanging** makes that exact. In Balance and Identify links this also teaches the controller its zero. Marks last until
USB closes and write nothing to the board.

The diagram stays live when the chart is frozen. To inspect a past pose, open
**Recent runs** and move the chart cursor or time slider.

### Identify links

This identification stage assumes both links hang
freely **downward**. The mechanical checks and isolated commissioning
above still apply. Verify room below the motor for the entire assembly.
Do not use this mode on a fixture that prevents free hanging or allows
the tip to hit the bench. Confirm the starting pose independently.

Under **Torque**, choose **Examples → Identify links**. Valid sweep, limit and fit edits save automatically
to the local `motor-control/learning.toml` without USB. The first edit
creates the file. Wait for the save confirmation. Conflicting edits from
another page require a reload. Rehearse and set zero again after edits.
The XDrive needs firmware supporting `LEARN2` once for runtime settings.

The default is 4 s at 1000 Hz, with 250 ms fades. For 30 s choose 100 Hz
(3000 samples). Duration ranges from 2 to 40 s in 100 ms steps. Choose
100, 200, 250, 500 or 1000 Hz to stay within 4096 samples. Each sample
stores total encoder movement and mean Iq. Control stays at 1 kHz.
The fit uses the saved minimum peak-to-peak excursion and reserves the
final validation interval, leaving at least 1.5 s for fitting.

Choose **Rehearse**. After commissioning, with both
links settled and gates off, choose **Mark hanging**. Clear both arcs.
**Hold to learn** starts calibration and a single linear current sweep
(default 0.45 to 2.8 Hz, 160 mA) with centering and damping. Release
stops the drive. Peak, sustained, voltage, speed trip, travel trip and
the upper link stop are all editor settings. The firmware only caps
current and voltage at the hardware limits in
[limits.toml](../../../firmware/rust/limits.toml). The upper estimate
stop (default 30°) can miss a fall. The two pendulum
modes require separate checks and zeros. Neither starts the other.

**Warn below peak-to-peak motion** flags a small shaft excursion. Motion
must also cross zero to avoid a warning. **Final test interval** reserves
the tail for checking predicted current. With the defaults the plot splits
at 3 s and reserves the final second. Neither setting changes the drive.

Calibration updates when the trace is saved. **Recent runs** also lets
you inspect each recording at its original settings. The fit needs a complete
trace with some motion. It reports held-out R², motion span and any voltage
or thermal limiting instead of refusing weak sweeps. It fits effective lower inertia,
motor drag, viscous hinge damping and a constant bias under the configured
geometry and torque constant. An inferred passive trajectory comes from
the measured lower motion at each trial damping. No upper measurements
enter the fit. See [hanging dynamics](../control/pendulum.md#hanging-dynamics).

The displayed ± is sensitivity to leaving out each 250 ms block in the
linearized fit. Unresolved values may be at a bound or sensitive to the
part of the sweep used. The Iq error compares the configured model with
the fit on the reserved end of the sweep. Better agreement on one sweep
does not validate upright control. The fit never writes tuning or gains.

### Refining estimates

The dashboard recomputes separate medians for inertia, drag, viscous
hinge damping and bias using up to `history.max_fit_runs` recent matching
time-limit sweeps. New records carry all physical values and their sources.
Matching compares physical values, allowing different sweep settings and
measurement labels. Legacy recordings need the same design checksum.
History retention bounds the evidence. An estimate can change when an
old recording expires.

Incomplete traces, gaps in telemetry, limiting, small or one-sided motion,
failed convergence, nonpositive held-out R² and lack of held-out improvement
exclude a sweep. Unresolved terms never contribute. Each term has its own
count and source runs. An asterisk marks non-overlapping sensitivity ranges.
The independent check predicts current over the latest usable recording
from measured motion using only earlier medians, falling back to configured
values for missing terms. It compares this with the configured model.
Different releases give a stronger repeatability check than repeating an
identical test. Upper motion and breakaway friction still need independent
measurement.

**Compare & replay** reanalyzes one recording with the installed links and
current fit settings. This comparison stays separate from the aggregate.
The read-only `/motor/evidence` response carries numeric SI model terms,
per-sweep results, contributing run IDs, and hardware and learning revisions.
It has no connection to command generation or live ADRC updates.

## Observer Lab

Open **Observer Lab** at `/motor/observer` for a read-only comparison.
The default simulation uses independent seeds 41 and 73, an 8:1 ratio,
a provisional 195.3125 rad/s²/A gain, friction and a sinusoidal load.
It adds 0.55 count Gaussian encoder noise before rounding and 2 mA
current noise. It models neither backlash nor the active controller.

For recorded comparisons choose two different runs of at least one second
on the same load and enter a common output acceleration per amp. The
training run supplies the initial gain field when configured. The Lab
fits encoder variance from quiet training data (five counts or less over
600 ms, last 400 ms used, variance floor 1/12 count²). Without a quiet
window it uses the configured encoder σ for training or omits the evaluation noise score.
The adaptive filter scales disturbance process variance between 0.1 and
100 times its tuned value using clipped normalized innovations. It cannot
separate all sources of error. Coverage compares forecasts with measured
angles conditional on measured current. The paired 50 mA subtraction is
an offline sensitivity test, never a motor command.

Ordinary drives share the probe buffer, retaining the first 4096 complete
1 ms windows. Each word packs a signed 9-bit rotor delta below the signed
sum of twenty rounded mA samples. After idle and confirmed gate-off the
server requests `TRACE run.block` with the run tick and zero-based block
number. Each reply has up to 32 decimal words. Keep the session connected
through download. Faults, the planned gravity handoff and older firmware
do not supply a motion trace. Numeric-only TRACE still reads a complete
20 kHz probe. Verify interrupt timing on the board after a firmware update.

## Physical playground

This mode moves the real motor. Use matching, separately commissioned
[firmware](../../../firmware/rust/rehearsal.md#physical-observer-comparison)
on the secured unloaded fixture. Check the cutoff, current tracking and
timing first. Keep clear. The playground starts off on page load.
Select **Velocity** or **Position**, then choose the active observer under
**Physical playground**. Verify the gain for the installed inertia. The
target becomes zero speed or the starting position. Review the effective
limits shown below the selection. They take precedence over larger form
entries. Velocity also gets a travel guard. Both modes trip on filtered
overspeed. The normal gate-off check and continuous hold still apply.

Hold Run or Space. While driving, tap either sign, hold and drag across
the pad, or start a finite sweep, seeded random input or ± pulse pair.
Use a second finger with a touch hold. **Clear** ends the stimulus only.
Release Run to stop driving. Repeat the same profile with a new hold and
a different selection for physical comparisons. Never switch during a run.

All five observers receive identical masked input at 1 kHz. The selected
one feeds the existing LADRC feedback law. The black disturbance trace is
the limited current increment, an estimate of the applied disturbance.
Actual shaft torque and gearbox effects remain unknown. PI control and
protection see total current. The live graph and Recent runs use device
snapshots at the configured polling rate. Short transients can be missed.
Peak displacement or speed and recovery are computed on the board. Recovery
starts after the input and mask return to zero and requires the configured
dwell inside the speed tolerance, plus angle tolerance in position mode.
The CSV includes trial settings, events, estimates in µA and speeds in
milli-rpm. Offline Observer Lab replays the unmasked measured current.

In [motor.toml](../../../motor-control/motor.toml), the two tuning knobs
under `[observers]` are `alternate_hz` and `walk_ma`. A larger walk lets
the Kalman filters follow faster disturbance changes. The three share
one sensor calibration and one nominal walk. The evolving pair share
initial uncertainty. Only the adaptive variant uses the innovation cap,
rate and scale bounds. Use measured quiet encoder σ for the physical
run. The lab never applies offline fits automatically. Response time
and gain stay in the ordinary LADRC fields. The 10 Hz production reference
and firmware protection ceilings are fixed. `[observer_search]` defines
the offline sweep, scoring and input error. `[playground]` defines
additional physical limits, patterns and settling criteria.

## Formula targets

A formula is the only way to enter a target. Pick what it controls, write
it, then **Check** and **Hold to run**. A constant is a formula such as `8`.
**Examples** fills in constants, sines, steps, pulses and sweeps. The
editor works disconnected, and each control type keeps its own formula,
unit and time in the saved settings. Recent runs and CSV record the
expression, units, duration, sample scale, checksum and the torque
conversion when used.

| Control | Formula output | Example |
| --- | --- | --- |
| Torque | q current in A or estimated output torque in N·m | `0.05*sin(2*pi*t)` |
| Velocity | Output rpm, before the velocity ramp | `8*sin(2*pi*0.5*t)` |
| Position | Degrees relative to the starting shaft angle | `5*sin(2*pi*t/T)` |
| Impedance | Rest angle in degrees, or a bias in A or N·m on the spring | `5*sin(2*pi*t/T)` |
| Identify links | Excitation in A or N·m before feedback | `where(t<T/2,0.01,-0.01)` |

N·m uses the installed hardware's torque per amp. The drive measures current
and rotor motion. Friction, load and gearbox losses affect shaft torque.
**Identify links** is a torque example with its own drive time, trace rate,
centering, damping and stops. Set centering and damping to zero for
excitation alone. **Saved sweep** copies its saved sweep into a formula.
Formulas include only the fades you write into the expression.

For a position move between two places, press **Mark A** and **Mark B**
with the shaft held there, gates off after a Check. **Move between** writes a
round trip that starts at the nearer mark. Later edits are ordinary
formula edits. Marks clear on disconnect, a recheck or a run, and cannot
see gearbox backlash or shaft slip.

Use `t` for elapsed seconds and `T` for total seconds. The editor accepts
arithmetic, `^` or `**` for powers, `%`, parentheses, comparisons, `pi`,
`sin` and `cos` in radians, `abs`, `sqrt`, `exp`, `sign`, two-argument
`min` and `max`, and `where(condition, yes, no)`. Both branches must
be defined. The server interprets only these operations. It checks each
sample from zero through T minus 1 ms. Faster changes can alias or disappear.

The purple preview shows the quantized request. Orange shows current slew
or the velocity ramp from rest, without feedback, saturation or thermal
derating. Position sets a new destination each millisecond. Available speed
and torque determine tracking. The preview cannot predict measured response.

**Check** or **Rehearse** loads the profile with gates off. The buffer
allows up to 40 s. The ordinary check retains its fixed synthetic inputs.
Identify links exercises the beginning of the excitation with simulated
feedback. Playback starts on the first mechanical update after calibration.
Check again after edits and before another formula run.

**Loop** starts the formula over at T, with `t` back at 0, until you stop
the run. A formula that ends away from its first value jumps there, within
the velocity ramp or current slew. Torque, velocity and position loop on
the board, which needs firmware that reports `loop=1`. The server loops
impedance itself. Recent runs keep the latest reports of a long loop.

An impedance formula is not loaded. The board's profile player covers
torque, velocity and position, so the server evaluates the formula at the
drive's elapsed time and sends it with each held report, about 50 times
a second. The spring itself still closes at 1 kHz on the board. A report
that arrives late delays the target, so keep impedance formulas slow.

In live plots and history, purple dashes show the board’s sampled request
in mA, °/s or °. Current plots also show the final q request in gray.
Select Raw to remove averaging. A 50 Hz report can miss short pulses.

## Control settings

With the paired two-stage firmware, PWM, shunt sampling and current
protection run at 20 kHz. The encoder and current PI run at 10 kHz
during PWM. Each new duty lasts two carriers. Revalidate gains at low
current after a firmware change. Current P accepts 0.01 to 100
and Current I accepts 0 to 10,000. The defaults remain 0.55 and 1,150.
High gains can cause oscillation and voltage saturation. Check exercises
fixed gains with synthetic inputs and cannot validate a tuning choice.

The mechanical controller runs at 1 kHz. Velocity and position use the
acceleration per amp of the [installed hardware](hardware.md). The observer
bandwidth starts at 10 Hz.
Minimum response is 125 ms for speed and 186 ms for position. Torque
mode bypasses the observer.

**Sustained** is the thermal baseline for excess I²t and derating.
Even at zero speed, the controller can request the full peak current.
Setting the baseline equal to peak means steady current at peak alone adds
no excess I²t. Review both saved settings before enabling the motor.
Release Run and confirm gate-off before clearing an obstruction. The shaft
can accelerate suddenly when resistance disappears.

The observer keeps estimating disturbances at rest. In velocity mode the
reference advances at the selected ramp rate until it reaches the signed
target, including during a stall or voltage saturation. Position mode
keeps its destination. Normal q current changes are limited to
`slew_ma_per_ms` in `firmware/rust/limits.toml`.
Crossing the moving velocity reference alone leaves that limit in place.

**Speed limit** can indicate a projected overshoot of the final velocity
target or the absolute speed guard. These can reduce accelerating current
toward zero at up to 400 A/s. Speed can still exceed the target after a
stall. See the [release simulations](../../../firmware/rust/rehearsal.md#native-validation)
before choosing limits. Never release a restraint while driving.

After power-up settling, the controller requires 20 consecutive valid
encoder frames within 100 ms. Check and Run can start as soon as the
controller reports ready, even while the shaft is moving. A single invalid
frame after acquisition trips the controller. Current offset calibration
still runs before every powered start. The board tracks position through
calibration and starts the controller with measured speed. Speed and
travel limits apply even if the shaft is already moving. The USB firmware
installer separately requires a stationary shaft.

## Watching inertia converge

The live panel and Recent runs show a read-only iterated extended Kalman
filter (EKF) and the latest 400 LADRC disturbance samples. The EKF starts
from the hardware's gain on each run. Inertia in kg·m² is the hardware's
torque per amp divided by the fitted gain.

The EKF uses the mechanical model below with log gain as the first state.
It updates from measured q current and angle using non-overlapping triangular
windows with shared boundary samples. It accepts speeds from 0.01 rad/s
for slow sweeps, excludes limiting, gaps and reversals, and discounts previous
information by 0.999 per window. The starting log gain has unit standard
deviation. Measurement variance adapts to innovations with a 3 mA standard
deviation floor. Errors above five predicted standard deviations are skipped.
The trace retains the latest estimate and thins older points on long runs.

The shaded 95% band is approximate and conditional on this model, noise and
prior. Repeated cycles can narrow it even with systematic errors. A single
sine on a short arc can make acceleration almost proportional to gravity.
Try two periods, compare the rolling fit when its coverage checks pass and
investigate disagreement. Both use the same sensors. Replay uses the saved
samples, so missing or truncated history can change the result. LADRC keeps
the original gain throughout.

## Gravity fit

Turn an eccentric load through whole turns with a constant velocity
formula, such as `8` for 30 s. The motor axis must be horizontal. Up
refers to the center of mass of the whole rotating assembly. Cable drag
or another load repeating once a turn can mimic gravity.

For a completed velocity run, **Recent runs → Fit gravity** gives a
read-only estimate in that run's coordinate frame. The server skips
the ramp and a settling interval, then averages equal angle bins over
complete turns (one to three by default). It fits a constant plus sine and cosine to both −Iq
and the LADRC disturbance. Gravity contributes positive acceleration
just past the unstable upright in the positive rotation direction.
The fitted zero crossing with positive slope locates up. The observer
fit accounts for about 47 ms lag at 10 Hz. Both signals use the same
sensors, so agreement checks consistency without proving absolute angle.

By default, the fit rejects incomplete coverage, large gaps, uneven speed, persistent
limiting, current amplitude below 10 mA, either R² below 0.7, deviations
above 6° between turns and the mean, or phases disagreeing by over 8°.
These screening thresholds are provisional. Backlash, acceleration,
mount slip and angle-dependent friction can still bias the result.

## Impedance and driver-only identification

Do the [fixture checks](#running-the-unloaded-fixture) first. Use the same
installation throughout a fit. Saved settings cannot start a run. Host estimates use existing shunts, bus ADC, rotor
encoder and PWM counts. They require no external measurement instrument.
They do rely on the existing phase alignment, current scale, sense polarity
and gearing. They cannot validate the electrical safety of the installation.

### Impedance

Choose K in A/rad and B in A·s/rad at the gearbox output. The formula
moves the rest angle, or adds a bias when its unit is A or N·m. The
angle origin resets at each drive start.

The board computes `Iq = bias + K × (rest − angle) − B × speed`
at 1 kHz without disturbance cancellation. Multiply K and B by the
effective Nm/A for stiffness and damping in torque units. Quantization,
the velocity filter, the current slew, saturation and friction all affect
the felt response. High gains can oscillate. History records the most
recent transmitted target in `stream_` columns. The measured q request
reflects the local loop and limits.

### Current test

Open **Drive settings → Current test**, beside the current gains, then
Check and hold. This is powered and can move the shaft. Wait for idle and
the download before disconnecting.
Open **Recent runs** and select the test. **20 kHz CSV** contains raw q,
the q command, voltage reconstructed from PWM and displacement counts.
The capture keeps the 20 kHz sample clock. Duty and encoder readings
update on alternating samples.
The regular charts are still 50 Hz snapshots and will alias the steps.

The fit averages opposite polarities over seven settled periods, estimates
effective resistance from the change in steady voltage and current, then
integrates voltage minus resistive drop for q inductance. PWM delay is
approximate. Dead time, ADC bias, heating and inverter drop can skew
both estimates. The result reports rotor travel, peak q voltage, level
error and flux fit R². Excess motion, saturation, poor settling or
inconsistent flux bias the estimates without hiding them.

Compare measured 10–90% rise, overshoot and the first −3 dB crossing
bracket on excited harmonics. These describe electromagnetic torque
response through raw q current. Shaft torque, gear losses and the command
slew in ordinary runs are separate. For a consistent fit the page may
suggest a trial PI zero at R/L with crossover `f` (default 250 Hz), using
`P = 2π × f × L` and `I = 2π × f × R`. The page never writes gains
from the fit. Repeat the same test with reviewed trial gains to check
the trade between overshoot and bandwidth before using them in motion.

### Continuous rod model

With the bare motor or a rod, expand **Mechanical model** above the plots
during a run or in **Recent runs**.
The server uses measured q current and rotor-derived output position. It
starts fresh on each enable because the output angle resets. It also
recomputes the final fit for completed runs using the current fit settings.
The current test is excluded. These estimates never write drive settings,
change LADRC.

For one rigid, offset load, with output angle θ in radians, the model is

```text
Iq (mA) = a α + b ω + c sign(ω) − G sin(θ − up) + bias
```

Here α is output acceleration and ω is output speed. The gain is 1000/a
rad/s²/A. The other terms give viscous drag, sliding friction, gravity and
constant load or sensor bias. Separate sine and cosine coefficients give
gravity amplitude G and the angle of the heavy end pointing up relative to
the start of this run. A weak gravity signal leaves up unresolved.

The background log worker compares adjacent changes in angle over time
and averages current and gravity with matching triangular weights. The
default window spans six sample intervals at 50 Hz. Gaps, reversals,
near-zero speed, high d current, low voltage margin and current, voltage
or thermal limiting break the window. Every 500 ms and at stop, the
server fits the last 30 seconds, then downweights isolated large errors
and refits. The RMS error includes all accepted windows, which overlap.

The fit needs a wide arc, acceleration changes and both directions of
travel to separate sliding friction from bias. It can disappear as useful
motion ages out. Contact, backlash and changing loads can look like
friction or gravity. The model cannot measure static breakaway torque
or separate inertia from torque constant. Tune the horizon, cadence and
quality checks in `[identification.rod]`, the shared filters in
`[identification.mechanical]` and the gravity threshold in
`[gravity.fit]` in `motor-control/motor.toml`.

### Uncertainty and Auto-identify

Expand **Mechanical model · Auto-identify** in live telemetry or a saved
run. Shadow analysis runs automatically in the log worker and during replay.
It has no command mode, USB connection or path to change a setpoint.

Each ± value is an approximate marginal 95% interval. The server slides a
deletion block along controller time, removes the observations ending in
that block and computes the change in the six fitted coefficients with the
final robust weights held fixed. It scales the outer products of those
changes by the time step divided by block duration. The block spans at
least one measurement window. A Student t multiplier uses the number of
block durations of accepted motion to approximate degrees of freedom.
Losing rank on deletion leaves the fit visible without intervals or a plan.

The matrix uses the same units as the six displayed values. A local
linearization converts coefficient covariance into gain, gravity amplitude
and direction covariance. Direction uncertainty wraps around zero. Weak
gravity or poorly determined inertia can leave an interval unresolved.
Switch to correlation to compare entries across units. Short runs, longer
correlations, contact and model errors can make these intervals optimistic.

**Auto-identify** compares eight hypothetical excursions from rest at the
last drive angle. Each makes two smooth out-and-back moves on the same
side, either evenly timed or slow then fast. The candidates vary the sign
and use full or half of the allowed span. The server checks run duration,
travel, speed and ramp, then screens predicted current against peak and
sustained limits and q voltage against available margin. It estimates
voltage from measured speed, q current and q voltage in the same run.
These screens omit actual tracking, transient peaks and winding temperature.
They cannot establish that a motion is safe.

For the current weighted design information F and predicted window rows B,
the D-optimal score in bits is half the base-2 log of
`det(F + BᵀB) / det(F)`. One bit corresponds to halving the ideal joint
uncertainty volume. The comparison assumes equal noise, perfect tracking
and retaining the current data. The actual intervals use the block method
above and can change differently when old observations expire. Configure
block timing and candidate geometry in `[identification.shadow]`.

### Motion fit

In **Recent runs**, choose **Include run** on completed unloaded runs
from one setup, then **Fit motion**. Use several different speeds and
ramps in both directions, including deceleration while still driving.
Exclude contact, hand assistance, hard stops, changing gravity loads
and changes to the mounted inertia. The fit uses short windows above
1.15 rpm. It skips windows with reversals, gaps, high d current and low
q voltage margin, and reports each regression's R² and condition number.

One regression fits q current against acceleration, velocity, sliding
direction and constant load. Acceleration per amp is available independently
of Kt. Another fits q voltage against output speed, current and inverter
bias. With amplitude-invariant dq the ideal geared torque constant is
1.5 times that back-EMF coefficient. Their combination gives effective
installed inertia and friction estimates. These fits omit static breakaway,
gear efficiency, fast electrical transients and configuration changes.
Check repeatability and residuals. A direct shaft torque calibration needs
an independent mechanical reference.

### Learn friction

In **Recent runs → Learn friction**, select short sweeps recorded with the
same hardware in one encoder session. This analysis only reads saved runs.
It never applies a fit, changes limits or starts motion. The example is a
Velocity formula in rpm for a single supervised 3 s run with Loop off.
Secure the unloaded rig, check travel and stop controls and keep clear
throughout motion and release. Review both signs before running. An angle
in the recording guide is an analysis window, not a travel stop.

Mark hanging with the gates off and both links settled. Repeat from the
same pose within 5° of down, at least three forward starts and three
reverse starts. Include slow motion below 2 rpm and passes at 4–8 rpm.
Wait for trace download after each run. Refresh the list and select the
recordings together. The panel uses up to the first 4096 ms of each trace.
Missing reports, incomplete runs and incompatible installations cannot
be combined. Warnings, high d current, low voltage margin and current,
thermal or speed limiting exclude nearby windows. Normal current slew
is allowed because the input is measured q current.

**Breakaway** uses one start per recording. After 30 ms of rest it allows
two counts of dither and requires at least five more counts in each of
two successive 30 ms intervals. It looks back to the first departure
from the resting count and measures the largest directional 5 ms mean
over the preceding 30 ms, omitting the last 5 ms for encoder latency.
Gravity and bias are subtracted at rest. Each held-out start is compared
with the median of the other starts in its direction. The report flags
mean absolute error above 25% of the median. Rotor motion can include
gearbox play. This estimate cannot establish a safe starting current.

**Sliding** uses continuous 50 ms blocks from 0.5 to 12 rpm within 30°
of down. A 20 ms Gaussian smoother is applied to angle and current.
Inverse dynamics subtract gravity, bias, inertia and the simulated reaction
of the free upper link, assumed at rest initially. The remaining current
is signed along motion. Negative values remain visible. Each dot represents
one run's median for that direction and speed band.

For speed magnitude `v` in rpm, the fitted drag in mA is
`(C + L exp(-(v/2)²)) tanh(v π / (30 transition_rad_s)) + B v`.
The candidate coefficients are nonnegative. Recorded drag uses the saved
torque constant and drag with B and L zero. Sliding fits C and B. The
extra low-speed term L must reduce held-out RMS error by 10% to be
preferred. Each test holds out a whole run and scores the band medians.
The reported RMS weights runs equally. Displayed coefficients use all runs.
Insufficient coverage, unmarked poses or less than 10% improvement over
recorded drag make the result inconclusive. Fit quality depends on the
recorded load, motor constants and unmeasured upper-link motion.

## Shared settings

The page loads shared defaults from the server on open. Valid edits save
automatically after a short pause. **Saved** confirms the server wrote
`motor-control/config.json` in the project root. Reload other browsers to
pick up changes. The latest successful save replaces the whole form.

Gains, warnings, limits and **Ramp** are shared by every
control type. Each type keeps its own formula, speed limit, travel stop
and, for impedance, its spring. **Ramp** sets how fast the velocity
reference changes and applies to velocity only.

Settings saved before formulas load on the current shape: a saved torque,
speed or move becomes a constant formula, and values of removed modes are
dropped with the next save.

A speed limit trips in torque and impedance modes. In velocity and
position modes it limits accelerating current and cannot prevent overshoot.
The file stores integer USB units and optional idle draw in mA.

### Configuring the bench

Edit [motor-control/motor.toml](../../../motor-control/motor.toml) in
the robot project while disconnected. Reload the motor page before
connecting. A stale page or connection cannot start another run. Active
motion keeps its original settings.
No restart or reflash is needed. Use the units printed on the control.

Every setting has one name, shown under its label on the page. The same
name is the key in `motor.toml`, `config.json`, `learning.toml` and
`firmware/rust/protocol.toml`, and every error uses it. Fields, their
units and the modes are declared in [motor_fields.py](motor_fields.py).
Only the hardware ceilings in `firmware/rust/limits.toml` cap a value.
Everything else needs to be positive, or zero where that means off.

- `[defaults]` holds starting values for unsaved settings and
  `[defaults.<mode>]` a mode's own where they differ.
- `[probe]` holds the current test's drive settings.
- `[formulas]` holds the first formula of each control type.
- `[gravity.sweep]` selects the part of a constant-speed run to fit. It
  averages up to `turns` complete turns after `settle_ms` at speed.
- `[gravity.fit]` controls signal, speed, coverage and phase checks. A
  one-turn fit skips the comparison between turns. The Iq and LADRC
  phases must still agree.
- `session.toml` holds `[supervision]` and `[telemetry]`, which control
  hold timing, polling and gap detection, and `[display]`. Changing polling
  also changes live impedance update cadence.
- `[history]`, also in `session.toml`, sets retention and fit selection limits. Lowering retention
  can discard saved data on the next run. Export important runs first.
  `[identification.*]` sets offline fit criteria. Reanalysis uses current
  thresholds and the recording's original polling cadence.
- `[display]` controls chart windows, averaging and settings-save timing.
  After tightening bounds, correct flagged saved values before saving.
- The Rust command format, fixed current test and independent hardware
  protections still apply. Bounds outside the firmware envelope require
  firmware work.

Space on Run or the page holds motion until release. While waiting for
readiness another press is consumed without scrolling or queuing motion.
Use a fresh press once ready. Other controls keep their keyboard behavior.

## Running the unloaded fixture

Use only the original GIM8108-8 with the unchanged phase order, J4 wiring
and MT6701 mounting from the alignment test. Leave J4 pin 5 free. Bolt
the motor down with nothing on the shaft. Use a fused, current-limited
24 V supply and a separate, reachable cutoff. Keep clear. Use the cutoff
for unexpected movement, heating, sound or loss of supervision.

1. Connect and run the gate-off check. It exercises
   the PWM logic and current controller with synthetic feedback for half a second.
   Check the timing margin. The check cannot verify the power MOSFETs.
2. Select torque, velocity or position and set the signed target with gates off.
   Torque uses q current in mA. Velocity uses output rpm. Position uses
   output degrees relative to the start of this run. The rotor encoder
   and nominal 8:1 ratio give an estimate, subject to gearbox backlash.
   Leave **Drive time** blank for hold only. A set time (100–3,600,000 ms)
   starts after calibration and requests Stop on expiry. Keep holding to
   run. Release always requests Stop, including before the timer expires.
   Start with low settings, verify tracking and stopping, and check the
   motor temperature independently.
3. Before each run, verify all three phase voltages below 8.5 V relative
   to DC negative. Remove probes and keep clear.
   Hold the Run button or hold Space with the page or Run button focused.
   Space leaves other controls alone. Click a blank area after editing.
   A new enable measures offsets for about 122 ms before applying PWM.
   Release to request zero current and gate-off. Wait for confirmation.
   The Stop button is a software request. It cannot replace the cutoff.
4. Inspect current tracking, speed, direction and shutdown before another
   run. A fault latches off. Investigate before resetting. Disconnect
   the page before using the updater. Remove power and verify discharge
   before touching wiring.

## Percentage settings

While idle, drag a dot or edit its exact value. The end ticks mark the
available slider range. A row shows its bounds while you edit it. The
current and voltage sliders also show the percentage there. Voltage
sliders become available with live bus telemetry.

The active command, limits and gains share a pane. Telemetry scrolls
independently. On very short screens the settings can scroll above
the fixed Check, Hold to run and Stop buttons. **Limits** shows the combined
voltage budget and effective values when scaled. **Fixed** opens the
independent protection thresholds. Changing warning levels cannot move
a fault threshold.

The current limit uses 7 A as 100%,
matching the motor's rated current and
the controller's q command ceiling. A torque formula must fit inside
the selected current limit. The 350 W, 24 V supply provides about 14.6 A
DC at rated power. This does not establish a safe continuous phase
current or guarantee protection against current peaks.

Both voltage axes share a budget of about 8.94 V at 24 V with
[asymmetric PWM](../../../firmware/rust/rehearsal.md#pwm-and-low-side-current-sensing).
Setting both to 100% gives about 6.32 V per axis after scaling.
The 9.69 V input ceiling covers the highest allowed bus voltage.
Update firmware and dashboard together. Review saved limits before Run.
Previously scaled entries can now apply more voltage at the same settings.
Voltage percentages follow the bus while idle. Direct entries in volts
stay fixed. Holding Run sends the resulting mV and mA once, and the firmware
continues to enforce the combined budget as the bus changes.

## Inspecting telemetry

Hover over any trace to read all plots at the same sample.
The average selector defaults to a trailing **1 s avg** of the 50 Hz
reports for A, A err, Iq, q target and q err. Shorter windows show faster
changes. Choose **Raw** to inspect peaks, even on a frozen plot. Cursor
readings follow the selected view. The signed mean can cancel opposite
errors. It uses available samples since the last gap, run or state change.
Each average shows **mean ± one population standard deviation** of the
same reports once at least two are available. Toggle **±1σ** to show or
hide the shaded range around each solid averaged line. Iq shading follows
measured current. Its dashed target has a separate numeric deviation.
The spread describes variation in the window, including changes in the
command. The dashed tolerance lines remain independent.
Position, speed, tolerance lines, power estimates and the final trip
sample stay unaveraged. This affects display only.

The tag right of each plot is the current reading of its line, at the
line's height. It follows the selected average, except for position. While
you hover, it reads the line at the cursor.

Vertical scales step through 1, 2 and 5 times powers of ten. A scale grows
as soon as the data needs it. It shrinks only when the data uses under a
fifth of it and more than 2 s of drive motion is in view. Scales carry over
between runs so that heights stay comparable. **Refit scales** fits them to
the data in view.

Output motion uses degrees. One output rpm is 6°/s. A estimates the
change in velocity over successive 50 Hz reports using the controller
clock. It is noisy at low speed and unavailable across gaps, run changes
and fault boundaries. A err estimates commanded acceleration minus A
in velocity mode, using the ramp reported by the controller. The estimated
disturbance uses the N·m/A of the recorded hardware. Its chart
[splits it](disturbance.md) into gravity, friction and the other parts.
The DC estimate uses the sampled d/q voltage and current. Enter measured
idle draw to include it. Use a supply meter to verify actual power.

## Supervision

By default the browser receives about 50 samples per second over one telemetry
stream. While Run is held, it echoes a new device timestamp about every
40 ms, starting with the first acknowledged offset or drive sample.
During impedance control it sends on each fresh report batch.
It can send the next echo while the previous HTTP reply is in flight.
Reading telemetry alone cannot keep the motor running. Reconnecting
never starts motion or clears a controller fault.

- **Hold signal delayed** means the server requested Stop. It rejects
  echoes more than 80 ms behind the newest report and accounts for
  serial delay. It also requests Stop when telemetry shows 160 ms
  without a renewed hold. Check for confirmation of gate-off.
- The firmware accepts commands up to 120 ms old. A hold expires after
  200 ms, including offset calibration. Loss of USB DTR trips **USB**.
- The protection panel lists the independent trips and warnings.
  The q and d thresholds set warnings only. A fault freezes the final
  report. A reconnect can read that report and cannot clear the latch.

## Saved runs

**Recent runs** opens a read-only page at `/motor/history`. Anyone with
site access can review and download logs without connecting to USB.
Refresh to get a new snapshot. The server records each dashboard RUN
after it writes the command, including runs released during offset
measurement. Checks, idle monitoring and runs from other clients are
excluded. A new run is independent even if a reset reuses a device tick.

Select a run and move **Window end** to review earlier reports. The
window starts out at the last sample, with raw readings. Hover or use
the arrow keys on a plot to inspect the selected report. Plot timing
uses device ticks, with elapsed time from the first retained sample.
Server times for Stop and report receipt are relative to the RUN write.
They include USB and scheduling delays. The first Stop write can come
from the dashboard, delayed hold supervision or disconnect. The controller
can also stop independently. A Stop write alone cannot confirm gate-off.

**Download CSV** includes raw [protocol fields](../../../firmware/rust/rehearsal.md#usb-protocol),
`set_` command parameters in wire units, UTC start, server `elapsed` seconds,
Stop timing and outcome. The first matching idle or fault ends the log.
Disconnected or incomplete logs lack a confirmed terminal report. A
50 Hz run log cannot reconstruct the final 40 control cycles of DECAY.

By default the server keeps the latest 50 runs and the last 30,000 reports per run
(about ten minutes) in `motor-control/runs.sqlite3`. Download important
runs before they expire. Partial history marks omissions or device gaps
over 1.5 report periods (30 ms by default). A bounded queue feeds a background writer. Overload and
storage errors show a warning and may lose entire runs. Abrupt shutdown
can lose queued reports and leave an incomplete log.

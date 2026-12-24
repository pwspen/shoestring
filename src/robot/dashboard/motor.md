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

## Gravity calibration and fit workspace

Open **Gravity calibration** above the rig controls after commissioning.
The new firmware reports a continuous shaft reference. Older firmware
needs an [unloaded update](../xdrive.md) for this workflow. A printed fit
kit has no dynamic rating. Confirm support capacity, guards, wiring, swept
volume and an independent cutoff before powering any load.

1. Choose **Slow arc out and back**. Run Check, then teach A and B with the
   gates off under Motion. Review speed, travel, gains and current limits.
   Use as wide a safe arc as possible. A 120° span over a 30 s sine cycle
   peaks around 2.1 rpm. The guide never raises the configured limits.
   Start from a mark with the upper link still and hanging. Confirm
   clearance and hold through one cycle. Release to stop sooner.
2. Inspect the recording in **Fit motion**. For a fixture rated for free
   rotation only, collect the signed speed pairs in order. Defaults are
   ±2, ±4 and ±6 rpm. Each needs a separate clearance confirmation and
   hold. The timer allows ramp, settling, a turn and a little overrun.
   Actual travel depends on tracking and coast-down. Velocity mode has
   no position stop. Guard the whole circle including cables and both
   links. This sequence never commands an upright move or repeating snaps.
3. Keep the USB session and installation unchanged. Open **Fit workspace**
   from Calibration or Recent runs. Choose Train for the slow arc and
   Validate for a different speed. Without a validation run the last
   quarter of each run is reserved, with a gap for filtering. Different
   encoder frames cannot be combined. Reconnects and lost tracking start
   new frames. A legacy run can be fitted alone relative to its own start.
4. Compare rigid, linearized and nonlinear link models on the same data.
   The saved rig initializes the parameters. Fixed holds one value, Fit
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
browser, rig and encoder session while checked and gates off. Verify
alignment independently and mark zero manually. No fit can authorize
motion. The existing quick hanging replay assumes the recording started
at down. Use the workspace to test that assumption.

Only drag, drag transition speed and torque per amp map directly to
supported rig inputs. Select estimates to adopt, disconnect the dashboard
USB session and confirm the save. This clears measured flags on those
terms and runs the normal offline preparation. Deployment remains a
separate step. Effective inertias and gravity moments do not uniquely
identify tube dimensions or masses. Runs are never rewritten by a fit.

## Double pendulum

**Use Rehearse only until the mechanical setup and controller are
commissioned.** The [printed fit kit](../../../hardware/pendulum.md) has no
dynamic rating. Neither firmware timing nor balance has been checked on the
assembled rig. The upper angle is inferred from motor feedback and can miss
a fall. A fault or release leaves both links free to fall.

End the dashboard USB session and open **Double pendulum → Edit rig**.
Enter the two tube lengths, masses and diameters separately, pivot distances,
hinge mass and tip load. Mark measured inputs for provenance. **Use defaults**
loads the reference design as unsaved assumptions. **Save rig** writes
`motor-control/rig.json` locally, then computes coefficients, simulates
the saved assembly and builds a private image. It never opens USB.
**Prepare** repeats this for an existing profile, including after a server
restart. The image stays in memory until replacement, deployment or restart.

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
Recommission before using the assembly. **Learn links** and **Balance
upright** both require matching firmware and their own gate-off rehearsal.
The board reports its lengths on connection. Older versions may need a
rehearsal to identify a known design. Existing recordings stay unchanged.

1. Keep power disconnected. Weigh the completed hinge, measure the two
   lever distances and verify clearance, bearing friction and slip marks.
   Check [the assembly model and stress results](../control/pendulum.md#assembled-arm)
   before relying on the assumed geometry. Verify dynamic capacity of the
   stand, mount and clamps, independent catches for both links, a clear
   sweep, a hands-free release fixture and an independent power cutoff.
2. Follow the [unloaded installation](../xdrive.md) and commissioning
   procedure separately. On the isolated bench select **Balance upright**
   and **Rehearse**. The board runs a synthetic release with EN_GATE low.
   Wait for checked idle. A mismatched design or ordinary Check cannot arm
   balance. Rehearsal tests computation and timing only.
3. For a commissioned rig only, secure both links upright and still with
   gates off. Use **Set upright zero**. This teaches only the motor axis.
   The upper link must start aligned by the fixture. Moving the lower
   link more than 36 counts (about 0.1°) from zero prevents starting.
4. **Hold to balance** enables the bridge and starts offset calibration.
   The board checks the zero tolerance again when feedback begins at
   Drive. Do not restrain a driven link or attempt to catch it by hand.
   Release or Stop ends the run. Confirm gate-off and recheck before
   another attempt. There is no swing-up or automatic restart.

The mode's drive settings come from `pendulum.toml` `[assembly]` and
`[simulation]`: currently 1 A peak, 500 mA sustained, 3 V per axis, 30°
capture and 3 seconds at 60 rpm. The firmware only caps them at the
hardware limits in [limits.toml](../../../firmware/rust/limits.toml).
It shares current PI settings and warnings. On the position chart the solid line
is the measured lower angle and the dashed line is the estimated upper
angle. Both are absolute from upright. Recent runs and CSV retain these
angles, Iq, request, settings and stop outcome at dashboard sample rate.
The upper estimate freezes when feedback stops. No single-rod fit applies.

### State view

Motor Control draws the two links at the reported angles and configured
lengths. The solid link follows the encoder and the dashed link follows
the upper estimate. The gray reference shows the zero pose whenever there
is no active drive sample. Angles are absolute from the mode's vertical,
positive clockwise in this drawing. Hinge bend is upper minus lower.
Horizontal tip offset is positive to the right. Lower speed comes from
the firmware. Upper speed differences consecutive estimates within a
run and can be noisy. Gaps break the calculation.

The live diagram stays current when the chart is frozen. To inspect a
past pose, open **Recent runs** and move the chart cursor or time slider.
Saved pendulum runs open at the last drive sample. Neither the diagram nor
the estimator can confirm that the upper link is clear of an obstacle.

### Learn links

This identification stage assumes both links hang
freely **downward**. The mechanical checks and isolated commissioning
above still apply. Verify room below the motor for the entire assembly.
Do not use this mode on a fixture that prevents free hanging or allows
the tip to hit the bench. Confirm the starting pose independently.

Select **Learn links**. Valid sweep, limit and fit edits save automatically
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
links settled and gates off, choose **Set hanging zero**. Clear both arcs.
With **Saved sweep**, **Hold to learn** starts calibration and a single linear current sweep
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

**Compare & replay** reanalyzes one recording with the saved rig and
current fit settings. This comparison stays separate from the aggregate.
The read-only `/motor/evidence` response carries numeric SI model terms,
per-sweep results, contributing run IDs, and rig and learning revisions.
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

In **Torque**, **Velocity** or **Position**, choose **Formula** beside
**Constant**. In **Learn links**, choose **Formula** beside **Saved sweep**.
The editor works disconnected. Formula drafts stay in the tab by mode.
Recent runs and CSV record the expression, units, duration, sample scale,
checksum and the torque conversion when used.

| Mode | Formula output | Example |
| --- | --- | --- |
| Torque | q current in A or estimated output torque in N·m | `0.05*sin(2*pi*t)` |
| Velocity | Output rpm, before the velocity ramp | `8*sin(2*pi*0.5*t)` |
| Position | Degrees relative to the starting shaft angle | `5*sin(2*pi*t/T)` |
| Learn links | Excitation in A or estimated N·m before feedback | `where(t<T/2,0.01,-0.01)` |

These examples illustrate syntax. Review the fixture, units and limits.
N·m uses the physical rig’s output torque per amp. The drive measures current
and rotor motion. Friction, load and gearbox losses affect shaft torque.
Learn links keeps the saved drive time, trace rate, centering, damping and
stops. Set centering and damping to zero for excitation alone. Choose
**Examples → Saved sweep** to copy the saved parameters into a formula.
Custom formulas include only the fades you write into the expression.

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

**Check** or **Rehearse** loads the finite profile with gates off on matching
firmware. The buffer allows up to 40 s. The ordinary check retains its fixed
synthetic inputs. Learn links exercises the beginning of the excitation
with simulated feedback. Follow the usual zero and commissioning procedure.
Playback starts on the first mechanical update after calibration. Keep
holding Run. Release, Stop, expiry and all independent trips still apply.
Check again after edits and before another formula run.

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

The mechanical controller runs at 1 kHz. For velocity or position, enter
the estimated output acceleration per amp in rad/s²/A. This value is
shared with the gravity sweep and survives reconnects. It starts blank.
**Review it whenever the installed inertia changes.** Clearing the field
disables LADRC motion until a new estimate is entered. The observer
bandwidth is fixed at 10 Hz.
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
keeps its destination. Normal q current changes are limited to 4 A/s.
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

## Teach and oscillate

Use firmware with mode 6 support. With the load supported and the path clear,
connect and run **Check**. Confirm gates off before touching the output.
Select **Oscillate**, move the shaft slowly by hand and press **Set A**
at the desired position. Repeat at **Set B**. The board tracks encoder
turns during idle. The marks belong to this checked idle interval and clear on
disconnect, loss of tracking, recheck or run. The motor encoder cannot see
gearbox backlash or shaft slip.

Start within 36 counts (about 0.1°) of either mark. Set **Travel
stop** beyond the span, with room for coasting and tracking error.
The firmware accounts for movement during calibration and checks that
both endpoints remain inside the travel stop at drive start. Keep physical clearance
beyond both ends for overshoot and free motion after shutdown. Support gravity
loads independently. Review the gain, drive limits and duration, clear hands
and hold **Run**. Release to stop. Tracking error does not trip the drive.
Release immediately if the shaft stalls or falls behind. The controller
can keep applying current as the reference moves on.

**Round trip** includes both legs. For a span D in degrees and period T in
seconds the reference peaks are

| Profile | Speed (rpm) | Acceleration magnitude (rpm/s) |
| --- | ---: | ---: |
| Sine | πD / (6T) | 2π²D / (6T²) |
| Constant acceleration | 4D / (6T) | 16D / (6T²) |

The second profile switches from accelerating to braking halfway through
each leg. Actual acceleration depends on tracking and current slew. Set
**Second period** to zero for identical repeats or supply a distinct period
to alternate at the starting end. The faster cycle must fit below both speed
and ramp limits. The dashboard also screens ideal peak current using the
entered gain. Friction, gravity, voltage and heating can still limit motion.

### Watching inertia converge

The live panel and Recent runs show a read-only iterated extended Kalman
filter (EKF) and the latest 400 LADRC disturbance samples. The EKF starts
from the entered gain on each run. Enter the effective **output** torque per
amp to display inertia in kg·m². Inertia equals torque per amp divided by
gain. Changing this display conversion leaves the drive and estimator alone.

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

## Gravity sweep and repeating snaps

Only use this after unloaded commissioning. An eccentric load can fall
or swing after a stop. Secure the load against slipping, guard the full
swept circle including coast-down and keep the cutoff within reach. A
horizontal motor axis lets the rod turn in a vertical plane. Up refers
to the center of mass of the whole rotating assembly. Cable drag or
another load repeating once a turn can mimic gravity.

Install the fixed-cadence Rust firmware before using this sequence.
Earlier indexed firmware can trip COMMAND above 1 rpm. Guard **unlimited rotation** in the sweep direction.
Check that wires, fasteners and the fixture can accommodate repeated
full turns. Keep the hardware cutoff accessible.

1. Choose **Gravity sweep → repeating snaps**. Review the current, voltage
   and LADRC settings for the installed inertia. The signed sweep speed
   (2–15 rpm by default) sets the direction for the repeating steps.
   **Snap limit** sets the position speed limit for all moves. A quarter
   turn at 1 rpm takes at least 15 seconds. The dashboard rejects periods
   too short even for ideal motion. Allow extra time for acceleration,
   braking and the potentially longer first move. **Response** controls approach
   to the target and must be at least 186 ms.
2. With the default tolerances, set **Travel stop** above 92° for the 90° steps and their tracking
   tolerance. The first move can be up to 180° in either direction.
   Allow room for overshoot within the guarded space. The stop applies
   separately from the start of each move. It cannot limit total turns.
3. Hold through the configured steady turns (three by default). The server requests STOP, fits gravity
   after gate-off and requests the upright move as soon as the fit and
   controller are ready. **The motor can restart while the rod is swinging
   if you keep holding.** Release to cancel.
4. Position LADRC moves the heavy end to the nearest upright, then steps
   through left, down, right and up repeatedly for positive sweep RPM.
   Left assumes positive rotation looks counterclockwise from your side
   of the fixture. Gravity alone cannot distinguish the two viewpoints.
   Reverse the signed sweep RPM to reverse the steps.
5. **Snap period** includes travel. The first position drive report
   starts the clock. At the default 1,000 ms, the target is Up at 0 s,
   Left at 1 s, Down at 2 s, Right at 3 s and Up at 4 s. Arriving early
   holds position until the next deadline. There is no extra pause per lap.
   Release at any time to stop and remove torque.

The server schedules against controller ticks and advances only on a
fresh browser hold at or after each deadline. Telemetry and USB latency
can shift individual commands slightly. Later deadlines stay on the
original schedule. At a deadline, missing the previous target by more
than 2° by default requests Stop, as does missing a whole period. There
are no catch-up steps. If a step falls behind, try a longer period.
The controller independently checks tracking within 3°, the snap speed
limit, adjacent quarter turns and the travel stop.

The browser must keep sending fresh hold reports through the switch.
The server sends no USB hold commands while the gates are off. Losing
the hold, an early stop, a failed fit, a move reaching the travel stop or
a restart delay of five seconds after gate-off cancels the upright move.
The default sweep allows five total turns and 120 seconds. A shorter
**Drive time** can stop it early. The position run gets only the time
remaining after the sweep and switch, or runs while held if left blank.
The two stages appear as separate runs in history. The snap run logs
the period and tracking limit in settings. Each `stream_angle` is the
requested phase in millidegrees relative to the shaft angle used to
compute the initial move. The controller accounts for movement since
that reading, including during current offset calibration. The position display may shift by a whole revolution
when a new target crosses the wrap boundary. There is no absolute output
encoder.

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

Set current, travel and speed limits while idle. Choose K in A/rad and B
in A·s/rad at the gearbox output, then hold Space and drag **Rest angle**
or **Bias**. Release to stop. Review both sliders before every start. The
angle origin resets at each drive start. A nonzero speed reference biases
the damper. It does not advance the rest angle.

The board computes `Iq = bias + K × (rest − angle) + B × (reference − speed)`
at 1 kHz without disturbance cancellation. Set K and B to zero for streamed
q current. Multiply them by the effective Nm/A to estimate stiffness and
damping in torque units. Quantization, the velocity filter, the 4 A/s slew,
saturation and friction all affect the felt response. High gains can
oscillate. The local loop continues between messages. The browser sends
one target per fresh report batch (up to about 50 Hz) while held.
History records the most recent transmitted target in `stream_` columns.
The measured q request reflects the local loop and limits.

### Current test

After Check, select **Current test**. This is powered and can move the shaft.
Use previously verified current gains within the test range. Hold Run
through offset calibration and the short test. Release immediately if
anything looks wrong. Wait for idle and the download before disconnecting.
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

Expand **Mechanical model** above the plots during a run or in **Recent runs**.
The server uses measured q current and rotor-derived output position. It
starts fresh on each enable because the output angle resets. It also
recomputes the final fit for completed runs using the current fit settings.
The current test is excluded. These estimates never write drive settings,
change LADRC or replace the gravity sweep used to start snaps.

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

## Shared settings

The page loads shared defaults from the server on open. Valid edits save
automatically after a short pause. **Saved** confirms the server wrote
`motor-control/config.json` in the project root. Reload other browsers to
pick up changes. The latest successful save replaces the whole form.

The mode buttons stay above the shared settings. Current PI, warnings
and idle draw come first, followed by drive limits (including drive time),
LADRC and Ramp. Inactive groups stay visible and disabled. **Motion ↓**
jumps to the selected mode's limits, targets and procedure.

Velocity and Gravity sweep use one **Ramp** in rpm/s for both acceleration
and deceleration of the speed reference. Oscillate checks its profile's
peak acceleration against the same value. Position moves, gravity snaps
and the safety stop are independent of Ramp. When loading older profiles,
the page takes Velocity's saved ramp and flags any different Gravity sweep
or Oscillate values for review. The next valid save stores one shared ramp.

The selected mode and each mode's targets, speeds and travel limits
are saved separately.
Gravity sweep remembers its signed speed, snap speed limit and period.
Old dwell settings are discarded because they excluded travel time.
Impedance remembers stiffness and damping. Rest angle, bias, speed
reference, hold state and fitted gravity references are transient.
The fixed current test uses its own drive limits without overwriting
the shared limits. The dashboard imports the previous three targets
and limits on read.

A speed limit trips in torque and impedance modes. In velocity and
position modes it limits accelerating current and cannot prevent overshoot.
Lowering peak current below an inactive torque target resets that target
to zero. The file stores integer USB units and optional idle draw in mA.

### Configuring the bench

Edit [motor-control/motor.toml](../../../motor-control/motor.toml) in
the robot project while disconnected. Reload the motor page before
connecting. A stale page or connection cannot start another run. Active
motion keeps its original settings through the gates-off pause and snaps.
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
- `[gravity.sweep] min_speed` is the smallest `sweep_speed`. The sweep's
  own `speed` also applies.
- In `[gravity.sweep]`, set `turns = 4` for four steady output rotations.
  The total cap becomes four plus `extra_turns`. Allow at least
  `60 × turns / |rpm|` seconds plus ramp, settling and overrun within
  `timeout_ms`. A shorter drive timer still stops the run.
- `[gravity.fit]` controls signal, speed, coverage and phase checks.
  Live motion needs all requested turns. History fits can use fewer
  down to `minimum_turns` (default 1). For a single live rotation set
  `turns = 1` in `[gravity.sweep]`. A one-turn fit skips the comparison
  between turns. The Iq and LADRC phases must still agree.
- `[motion.snaps]` sets the tracking tolerance at each deadline.
  The travel minimum follows the position tolerance.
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
available slider range. Each row shows its bounds. The
current and voltage sliders also show the percentage there. Voltage
sliders become available with live bus telemetry. The signed target
slider spans the active mode's limits and shows percent of rated current
in torque mode.

The active command, limits and gains share a pane. Telemetry scrolls
independently. On very short screens the settings can scroll above
the fixed Check, Hold to run and Stop buttons. **Limits** shows the combined
voltage budget and effective values when scaled. **Fixed** opens the
independent protection thresholds. Changing warning levels cannot move
a fault threshold.

Both the signed torque target and the current limit use 7 A as 100%,
matching the motor's rated current and
the controller's q command ceiling. The target must fit inside the
selected current limit. The 350 W, 24 V supply provides about 14.6 A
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
Position, speed, tolerance lines, live numbers, power estimates and the
final trip sample stay unaveraged. This affects display only.

Output motion uses degrees. One output rpm is 6°/s. A estimates the
change in velocity over successive 50 Hz reports using the controller
clock. It is noisy at low speed and unavailable across gaps, run changes
and fault boundaries. A err estimates commanded acceleration minus A
in velocity mode, using the ramp reported by the controller. The estimated
disturbance torque assumes 1 N·m/A and includes friction and model error.
The DC estimate uses the sampled d/q voltage and current. Enter measured
idle draw to include it. Use a supply meter to verify actual power.

## Supervision

By default the browser receives about 50 samples per second over one telemetry
stream. While Run is held, it echoes a new device timestamp about every
40 ms, starting with the first acknowledged offset or drive sample.
During snaps and impedance control it sends on each fresh report batch.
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

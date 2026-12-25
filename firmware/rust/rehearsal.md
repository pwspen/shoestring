# Rust XDrive bench

Run `mise run firmware-rust-check` from the repository root. The first
build needs the pinned Rust toolchain, thumbv7em-none-eabihf target
and locked crates. The build installs the target if missing. The
result is `firmware/rust/target/thumbv7em-none-eabihf/release/bench`,
a hard-float ELF. The adjacent `bench.bin` carries the DFU suffix.
The build checks the 64 KiB application boundary, vectors, capability
markers and checksum without opening USB. The release uses optimization
level `s` to keep the current interrupt short within the flash budget.
The updater verifies only the occupied 16 KiB sectors,
including erased padding. It takes no automatic backup. See the
[optional full backup](../../src/robot/xdrive.md#optional-full-backup).

Cargo also links build scripts, procedural macros and tests for the host.
Both firmware tasks prefer the system `cc`. If it is absent, uv downloads
and caches Zig 0.15.2 on first use (about 89 MiB on Linux x86-64).
This requires no system package changes. Rust still links the ARM ELF.

## APERTURE diagnostics

Each ADC interrupt reads TIM1 count and direction, then the gate and
six phase pins. A mismatch still latches APERTURE and shuts down the
bridge. Only after shutdown does the handler pack those original reads.
The readings are sequential, so the timer count indicates interrupt entry
and does not timestamp the exact GPIO edge. Later interrupts preserve the
first failure until reset.

The final RUST1 fault report appends `PINS word`.
`PROFILE` carries the same decimal word as `aperture` (zero when absent).
Bits 0–15 hold TIM1 CNT, bit 16 counts down when set and bits 17–19 hold
the pre-fault phase. Bits 20–26 are PA8–10 and PB12–15 in order.
Bits 27 and 28 are the expected gate and low-side levels. High sides
must all read low. The off marker reports the later shutdown state.

The native fixture in `tests/aperture.txt` models a drive sample with
TIM1 counting down at 3176. PA9 reads high and PB13 reads low, both
unexpected. It is synthetic. Validate timing and shutdown with gates
disabled on the supervised bench before commissioning.

### Gate-off restart

Every successful PWM workload ends with the normal shutdown. Keep PB12
low for the entire test. Wait the same number of carriers as driver settling
and offset collection (currently 2,448, or 122.4 ms), without configuring the
driver or calibrating. Reconnect PWM through the powered run's handoff code
and preload neutral. Verify the first ADC sample, then shut down again.
Only then set checked. Stop cancels the test. Timing, bus, encoder, timer
and pin faults still latch. Both extra phases appear as test on READ.
During the pause the outputs are disabled and the board remains busy.

The off report appends `RESTART handoff` followed by three groups of six
decimal words. Each group contains the pin word described above, TIM1
CCER, BDTR and CCR1–3. Capture the last workload sample, the first paused
sample (phase 6) and the first restarted sample (phase 7). The pause must
read zero compares. Read the neutral preloads immediately after handoff
so a pin fault can shut down without waiting for register reads. Compare
readback describes preloads, not switch edges. A zero handoff or missing
pin word means that step did not complete. On a mismatch use `PINS` for
the failing sample. Keep the evidence through the next powered run.

The synthetic `tests/restart.txt` fixture models PB15 low at count 3829
after a neutral preload with the gate low. A successful restart cannot
rule out a fault that occurs only with the gate enabled.

## Commissioning

This image can energize the bridge. It is specific to the paired Mini V1.0,
GIM8108-8 phase order, 21 pole pairs, negative MT6701 direction and
4.143551 rad electrical offset. **Leave J4 pin 5 open.** PC12 drives
MOSI during DRV8301 configuration. Changing a motor, sensor mounting
or wiring requires revalidating alignment, phase order and current polarity.

Follow the [USB installer procedure](../../src/robot/xdrive.md#rust-bench-over-usb).
Keep motor phases disconnected and individually insulated for the first
checks. On the [motor page](../../src/robot/dashboard/motor.md#rust-bench),
connect, verify bus and encoder, then use **Check**. This commands 10,000
carrier samples of synthetic feedback at 60 output rpm with real PWM
pins and PB12 held low.
It exercises position control, alternating one-count B shunt noise,
travel and speed checks and current supervision. The real
encoder keeps tracking independently. A check makes no 1 kHz records.
The final carrier shuts down instead of writing another duty, so expect 4,999
duty writes and 499 motion windows. Check uses a
0.1 V d limit and a 9.69 V q limit so the synthetic current loop sweeps
into asymmetric modulation. Verify the gate,
complementary PWM, dead time, sampling window and timing under USB load
on the board. Check for a return to idle with the check passed and no
latched fault. Do not press Run during this isolated check.

Hardware commissioning is separate. Use the [bench precautions](../../hardware/xdrive.md)
and inspect any failed checks before reset. Disconnect both USB and 24 V
before any wiring change. Start with the secured unloaded motor, clear
of people and fixtures, a fused current-limited supply and cutoff in reach.
Verify each phase below 8.5 V relative to DC negative before enabling.
Repeat Check after reboot. Review saved settings. Verify current polarity,
speed direction, limits, release and cutoff at low energy before adding
load. Native tests cannot qualify switching, current sensing or deadlines.

### Brake resistor on JP3

The [Mini V1.0 schematic](../../hardware/datasheets/makerbase-xdrive-mini-schematic-v1.0.pdf)
shows JP3 between the AUX switch node and PGND. With USB and 24 V removed
and the bus discharged, verify the supplied 2 Ω, 50 W resistor and its
connections. Mount it for heat dissipation and keep the leads short.
The resistor pulls the node low between pulses to recharge the bootstrap.
PB10 (AUX_L) stays low. Only PB11 (AUX_H) switches.

During powered motion and controlled release the 20 kHz bus samples start
braking above 25.0 V and stop it below 24.5 V. The independent 26 V BUS trip
still shuts down all outputs. Each request starts TIM2_CH4 once. It waits
23 µs, drives high for 2 µs and stops low without CPU intervention. At most
one pulse per 50 µs sample gives 4% duty, nominally 13.5 W average at 26 V
and 13 A during a pulse. TIM2 generates no interrupts. Software still
dispatches the motion loop on its vector.

Check reads back the brake timer configuration with PB11 held low.
Verify both AUX inputs stay low at boot, idle and throughout Check.
On a secured, unloaded low-energy run, scope PB11, JP3 and the bus with
appropriately rated differential probes. Confirm pulse width, off time,
bootstrap recharge and shutdown before increasing load. Stop on unexpected
switching, heating, bus excursions or timing faults. A zero pulse count
on a run that never crosses the threshold leaves the brake untested.

The native test injects 3 W into an ideal 204.7 µF bus (C25–27) for 50 ms
with a supply that cannot sink current. It checks that an open resistor
or 20 W of regeneration still trips BUS. Real supply capacitance, wiring
inductance, sensing delay and driver switching require bench verification.

## Signals and scheduling

At boot the controller holds the gate, AUX and six phase inputs low for 100 ms
before testing the J4 clock pull-up and SPI pins. A failed pin check reports
`ENCODER_PINS`. At 20 kHz the MT6701 then has 100 ms to deliver 20 consecutive
frames with valid CRC and magnetic status. A rejected frame resets the streak.
No command can start a check or raise the gate during acquisition. Failure
to acquire reports `ENCODER_START`. After acquisition a single invalid frame
latches `ENCODER`, including during idle and Check.
SPI transfer faults, bus voltage and deadline checks remain active throughout
sampling. Inspect J4 with both supplies removed before retrying.

The F405 uses the Mini's 8 MHz crystal, 168 MHz CPU and 48 MHz USB.
TIM1 runs center-aligned with ARR 4200. OC4REF triggers paired injected
ADC1/2 conversions at count 3600. The priority 0 ADC interrupt reads B,
C and bus, then the MT6701 over SPI3. Only this interrupt can raise
PB12 or connect complementary PWM with 84 cycles of dead time. The
independent watchdog resets a stalled sampling path. A watchdog reset
boots to a fault. Power and software resets never start a run.

### PWM and low-side current sensing

The Mini keeps centered space-vector PWM
while it fits, then subtracts just enough from all three phases to keep
the largest compare at 2879. This preserves line voltages and keeps
the neutral vector at 50%. The timer itself stays center-aligned.

The upper guard at 2880 leaves 720 ticks before the ADC trigger, including
84 ticks of dead time. The lower guard at 168 keeps at least 2 µs of
commanded high time per cycle, nominally 1.5 µs after dead time. Verify
these pulses and current settling on the board before using the wider
range. With one tick reserved at each edge the available span is 2710.
The worst phase spread is √3 times the d/q magnitude. Scale the configured
d/q limits together to fit that spread at the measured bus voltage.
Reject invalid compares instead of clipping individual phases.

### Startup and control

A valid run wakes the driver with all six inputs low. Starting at 12 ms,
13 SPI transfers replace encoder reads to verify reset state, latched
60 mV overcurrent protection and 80× gain. PD2 monitors driver faults.
After 20 ms settling, collect 2,048 shunt offset pairs. Both must
stay within 1,792–2,304 counts and span at most 36 counts. Require means
of 1,967–2,031 for B and 1,929–1,993 for C. Enter PWM on a zero vector.

Idle is ready as soon as encoder acquisition succeeds. Check and Run allow
motion. Track signed displacement through setup, allowing for the 13
encoder reads skipped for driver SPI. During offset collection, apply
the raw and filtered speed trips in 1 ms windows aligned to PWM start.
Seed the speed filters, observers and velocity ramp from the measured
output speed. Relative moves start at PWM enable. Recheck the travel
limits there. STOP cancels setup immediately.

Startup enables the F405 flash instruction and data caches and prefetch,
retaining five wait states at 168 MHz. The USB command parser validates
current-loop parameters, checks the paired electrical offset and computes the
voltage scale before publishing Check or Run. At the transition to PWM,
the ADC handler binds the synthetic or freshly measured shunt offsets
and resets the PI and feedback state. This transition has the same timing
limits as every other sample.

Every mode stages TIM1 with zero compares behind low GPIO outputs.
Allow at least one dead time before the handoff. At 40 µs after the ADC
trigger the handler looks for TIM1 counting up at 1920–2003 ticks.
The independent DWT deadline closes the window at 40.5 µs. A missed
window faults with no retry. On success the handler routes both GPIO
banks, preloads neutral duty and defers USB report copying. Check keeps
the gate low. The next interrupt still checks all seven pin levels.

PROFILE `pwm_start` records the timer sample just before routing, or zero
if no handoff completed for that command. It cannot establish the physical
pin edge. Verify timing in gate-off rehearsal on an unloaded bench and
check the phase outputs with a scope before powered testing.

TIM1 and the two-shunt ADC stay at 20 kHz. The 10 kHz PI divides
each 100 µs update between two independently timed carrier interrupts.
The first reads the MT6701 and computes the electrical rotation. The
second uses that rotation, the latest filtered current and bus reading,
and the current request to update all three preloads. The timer holds
the compares through the following acquisition. The first pair starts
at neutral duty. A missing carrier trips the interval guard.

Both halves reconstruct A from measured B and C, check phase and vector
limits, filter d/q at 20 kHz (100 µs time constant), supervise current,
and honor stop, driver, bus and lease checks. Only the PI integrates at
100 µs. The held angle can lag by about 3 electrical degrees at 60 output
rpm. Check the measured axes and stability before increasing speed or
current. A priority 2 TIM2 interrupt consumes 20 filtered
q readings and unwrapped rotor displacement per 1 ms window. The mechanical
observer uses output coordinates at 8:1 and 10 Hz bandwidth. A pending
window at the next handoff trips the drive. USB runs below both interrupts.
The ADC borrows each command until the carrier finishes processing it.
It hands off the motion configuration only with the first complete window.
On later windows it passes feedback, the target or reference and the raw
values needed for logging. TIM2 packs the USB record after publishing the
current request. Check exercises the motion loop with logging disabled.
Late calculations above 43 µs suppress compare writes. Work reaching 46 µs,
bad phase, ADC overlap, invalid feedback and independent protection trips
disable the bridge and latch the first fault. Release ramps down at 400 A/s
and requires a quiet current tail within 30 ms.

Velocity and position use one load model for the whole run. At each 1 ms
step the firmware evaluates [shared physics](src/physics.rs) for gravity
at the measured angle and drag at the requested speed, then adds the bias.
The observer uses measured q minus the preceding model current. The combined
model and observer compensation is bounded by the active current limit.
The reported disturbance includes the model passed through the same three
poles. Torque and impedance bypass compensation.

Ordinary runs use measured q current through saturation and at rest.
Sustained current sets the excess I²t baseline and thermal derating only.
A stalled motor may reach peak current. Select limits for the fixture and
release Run before removing a restraint. Stored settings may allow peak
current indefinitely if the sustained setting equals peak.

The velocity reference advances every millisecond at the commanded rate
until it reaches the signed goal, including at rest and on the q voltage
rail. The rail still limits growth in current demand. Position keeps its
destination. Passing the moving velocity reference alone never cuts torque.

A sudden release can accelerate the shaft before the observer adjusts its
load estimate. In velocity mode the controller projects speed one filter
lag ahead. It subtracts one encoder count from the raw 1 ms speed magnitude
and adds any positive difference above the filtered magnitude. The 1/8
speed filter lags a constant acceleration by seven samples. The projection
uses the larger of the absolute final target and two counts/ms (0.92 output
rpm) to account for quantization, and ignores the first 10 output rpm above
it. Without that slack, encoder jitter within 1 ms kept cutting the current
of a moving arm. The price is overshoot: a 9.63 rpm target released
from a simulated 3 A stall peaks at 30 to 35 rpm.
For projected excess speed Δv beyond the slack, reduce
outward demand by Δv / (0.007 × acceleration per amp) from the previous
request, bounded at zero. This guard depends on the run’s acceleration per amp.

The separate speed ceiling uses raw travel with a one-count allowance and
filtered speed. Both speed guards set constraint bit 4. Fast changes up to
400 A/s may only remove outward current toward zero. Normal changes stay
at `slew_ma_per_ms`. The independent raw and filtered overspeed trips remain active.
The ramp and target cannot guarantee a maximum physical speed.

## Finite formula playback

[Formula targets](../../src/robot/dashboard/motor.md#formula-targets)
use one signed 16-bit word per millisecond of drive time. A full profile
occupies 80,000 bytes of SRAM. The USB
foreground accepts `DATA <sample offset> <hex>` only at idle with gates
off. Offset zero begins a transfer. Subsequent offsets must be contiguous.
The payload is little-endian. A session change discards the transfer state.

Prefix TEST and RUN with `PATH <mode> <duration> <quantum> <checksum>`
in [protocol.toml](protocol.toml) order. The board requires the loaded
length and CRC-32 of all decoded bytes, a positive scale, a matching
gate-off check and a zero scalar goal. RUN checks peak magnitude after
scaling against the selected mode’s bounds. Mode 0 uses mA, mode 1
uses milli-rpm and mode 2 uses millidegrees. The first complete feedback
window selects sample zero. TIM2 applies the reference before feedback and
limits. The last window still observes the normal drive deadline. A RUN
with duration 0 repeats the plan until Stop in modes 0 to 2. `PROFILE`
reports `loop=1` where that is supported, since older firmware rejects it. Idle
reports append `PATH` after a successful profile check. Drive reports append
`PATH <signed reference>` once the first sample has been selected.

Native tests exercise signed playback in modes 0 to 2, check binding,
checksum rejection, timing and expiry. Verify physical USB throughput,
stack margin and interrupt timing with gates disabled before commissioning.

## USB protocol

The paired 0483:5740 CDC application accepts LF or CRLF terminated ASCII.
Only the USB foreground parses commands and formats telemetry. DTR must
stay asserted. Timestamps are wrapping unsigned 20 kHz device ticks.

- `READ` requests one snapshot. Polling cannot renew motion.
  During PWM, the ADC defers normal reads to a duty update with TIM2
  idle, keeping copies off the encoder transfer and motion handoff.
  Halted reports bypass that wait. USB adds a matching run's optional
  observer data only in Drive. A timing fault after snapshot publication
  appears on the next read and can share the previous sample's tick.
- `LOG` returns the drive's [1 kHz records](#1-khz-records) since the last one.
- `TEST RUST1 tick` requests the gate-off check. The real shaft may be moving.
- `RUN RUST1 tick mode goal ma mrpm mv ms cp ci md qe de travel accel response observer sustain [model]`
  uses the dashboard integer settings in that order. Modes 0, 1 and 2
  command q mA, output milli-rpm and relative millidegrees. Voltage is mV,
  current is mA, acceleration is milli-rpm/s and response is ms. Current P
  is 0.01–100, encoded as 10–100,000. Current I is 0–10,000, unscaled.
  Append the eight integers in [protocol.toml](protocol.toml)'s model
  section. Torque and impedance require eight zeros. LADRC takes positive
  acceleration per amp, the down count, gravity, sliding drag, extra drag,
  transition speed, viscous drag and signed bias. An unknown down count
  requires zero gravity. Zero duration still requires a live lease.
- Checked idle reports append the signed teaching count after the fault
  field. Use differences only within that idle interval. One output turn
  is 131072 counts. An implausible idle delta clears Check.
- `KEEP tick run` must advance the timestamp for that run. Starts and
  renewals expire at ages above 120 ms. The lease expires at 200 ms
  including calibration. `STOP` cancels setup or starts supervised release.
- `PROFILE` gives shutdown state, sampling, FOC and motion counts, timing
  maxima in 168 MHz cycles and first fault tick. With a completed SPI read,
  `encoder_word` is the last raw 24-bit MT6701 word in decimal, including
  an invalid frame. Before any transfer it is 4294967295. Compute and total maxima
  restart on each accepted check or run. Motion timing includes preemption.
  A nonzero compute maximum with a zero total maximum on `LATE` means the
  entry cycle failed before enabling PWM. FOC and motion counts are cumulative
  since boot. FOC counts PI duty writes. The per-run `sense_max` and
  `control_max` measure completed PWM carriers by stage, including
  preemption of motion work. The overall maxima also include setup.
  Divide cycle counts by 168 to get microseconds.
  `brake_pulses` counts timer starts since the last accepted Check or Run.
  Shutdown can cancel a pending pulse. The board has no brake current sensor.

`READ` replies contain `RUST1` then tick, phase (idle/test/offsets/drive/
stopping/fault numbered from zero), ready, checked, rotor count, output
millidegrees, milli-rpm, q/d/request mA, bus ADC count, worst cycles, run
tick, warnings, d/q mV, q/d warning thresholds, disturbance mrad/s², q
headroom mV, exposure per mille, constraint flags, ramp milli-rpm, fully
disabled flag and fault number (zero or one-based Fault enum). Full
shutdown requires gate, bridge and AUX pins low and timer outputs disabled.
The base fixture is `tests/rust1.txt`. Checked idle and ordinary checked
drive reports append `REF epoch origin`. The signed
origin is the current teaching count at idle and the count after offset
calibration at drive start. Real encoder movement is accumulated through
drive and stopping independently of run-relative position. Synthetic
rehearsal motion contributes nothing. An implausible idle delta changes
the epoch. The host also scopes epochs to a single USB connection. Fits and gravity
compensation share this cross-run reference. Teaching still
requires a fresh mark within one checked idle interval.

### 1 kHz records

Every millisecond of every drive reaches the PC and nothing is kept on the
board. Once TIM2 has answered a window it adds one record to a ring of
`records` in [limits.toml](limits.toml). `LOG` empties the ring: one byte
with the number of records, then the records, oldest first, laid out by
`[record]` in [protocol.toml](protocol.toml). It is the only binary reply.

The PC sends `LOG` with every `READ`, so a normal reply holds 20 records. A
USB stall longer than the ring loses the newest ones, which show as a jump
in `tick` and never disturb control. Records stop with the last completed
window of drive and wait to be read, also after a fault. The PC drops any
left from an earlier connection. The model column is the predicted q current
before limiting. Both sides test against `tests/record.txt`. Native tests
in `tests/model.rs` exercise tracking and holding against a two-link load
with encoder quantization, wrong parameters and an incorrect zero. Verify
the extra computation on the actual board with gate-off Check and PROFILE
before testing powered motion.

### Impedance

RUN mode 3 is [impedance](../../src/robot/dashboard/motor.md#impedance).
Its goal and acceleration gain are zero. It requires Check, valid offsets,
an active lease and hold-to-run. Never use recorded timestamps for a new run.

* Mode 3 starts at zero q. Send KEEP during offsets. In drive, send
  `SET tick run angle velocity stiffness damping feed` using a newly
  observed tick and that run's original RUN tick. The five signed integers
  are relative millidegrees, milli-rpm, mA/rad, mA·s/rad and mA. The
  angle must lie inside travel. Velocity and feed must fit speed and
  peak current. Stiffness spans 0–20000 and damping 0–2000. The newest
  complete update enters the next 1 ms window without resetting state.
  After the first SET, KEEP cannot sustain the target. The same timestamp,
  timeout, disconnect, travel, speed, current and release checks apply.

## Software DFU

Use the [paired USB installer](../../src/robot/xdrive.md#rust-bench-over-usb).
For routine updates on the secured bare Mini, `mise run flash`
checks for healthy, stationary idle before and after the update with
J4 and motor phases connected. Isolate phases for first install and recovery.
With DTR asserted and gate and bridge outputs low, `DFU?` returns
`XDRIVE RUST1 GATE_OFF` followed by eight uppercase hex digits.
The exact next line must be `ENTER DFU` followed by a space and those digits
within two seconds. This is a freshness check, not authentication.
The USB session clears the request on an invalid or intervening line.

With interrupts masked the application rechecks the pins, stops TIM1,
the injected ADCs and SPI, disconnects USB and requests a software
reset immediately with two complementary words in retained SRAM. The ADC
remains the sole watchdog feeder during normal operation. Startup consumes
both words before configuring clocks. A valid software reset, low outputs
and valid system memory vectors are required. Only then does startup wait
at least 50 ms with USB detached, recheck the pins and jump to STM32 ROM.
An independent watchdog reset always rejects the request.
Cold starts follow normal application startup. The ROM owns flash access.
Manual boot remains essential if the application cannot service USB.

## Native validation

An independent double-precision reference checks the FOC rotation for
every 14-bit rotor count at four electrical offsets. The test reconstructs
both axes from filtered currents with a known phase input.

The frozen current reference uses independent numerical results.
Each 16-row group starts with a fresh
3 A limit, B/C zeros 2000 and 1961. Each row repeats the inputs for
two carrier samples. The double-precision reference filters both,
then advances the trapezoidal PI by 100 µs and centers the phase
voltages within the compare guards. Columns give equal d/q limit in mV,
rotor count, B, C, bus, request in mA, filtered d/q in mA, command d/q
in mV and A/B/C timer counts. Allow one unit of rounding per result.

The motion fixture records mode, elapsed ms, request A, estimated rad/s
and disturbance rad/s² for velocity and position control. Expected requests
include the continuous velocity ramp and full compensation during blockage.
The test checks both observers and requests over 180 ms and verifies that
constraint bit 2 stays clear.

Plant tests use a one-carrier preload delay, a 10 kHz quantized encoder,
held phase duties and noisy 20 kHz two-shunt ADC. A separate sensitivity
sweep tests ±0.4 A steps at 0 and ±50 rpm with 0.25–0.5 Ω, 150–330 µH
and PI pairs 0.5/1000 and 0.55/1150. These brackets are assumptions. The provisional motor uses 1 Nm/A at the output and
0.00008 kg m² rotor inertia. The centered 76 g tube adds about
0.0015925 kg m², excluding the mount and ties. These are estimates.

The low-current release test uses a 5 rpm target, 1 rpm/s ramp, 500 ms
response, 10 Hz observer and 145 rad/s²/A. At 200 mA peak and 100 mA
sustained, the tube simulation settles after six seconds held at rest.

The breakaway test uses the bench settings of 9.63 rpm, 4.327 rpm/s,
500 ms response, 10 Hz observer, gain 145, 3 V axis limits and PI gains
0.5 and 1000. It assumes 0.2 N·m static and 0.1 N·m sliding friction.
With both directions and both inertias, the final two seconds stayed
within 0.07 rpm of the target without a speed intervention. Very slow
commands can still take seconds to overcome friction.

**Sudden release is hazardous.** With those settings and peak and sustained
both 3 A, the frictionless release test held the shaft for six seconds
then removed the restraint. Speed peaked at about 25 rpm with the tube
and 28 rpm unloaded. These are simulated results for this model only.
Keep clear, release Run and confirm gate-off before clearing a restraint.

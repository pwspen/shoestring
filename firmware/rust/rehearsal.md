# Rust XDrive bench

Run `mise run firmware-rust-check` from the repository root. The first
build needs the pinned Rust toolchain, thumbv7em-none-eabihf target
and locked crates. The build installs the target if missing. The
result is `firmware/rust/target/thumbv7em-none-eabihf/release/bench`,
a hard-float ELF. The adjacent `bench.bin` carries the DFU suffix.
The build checks the 48 KiB application boundary, vectors, capability
markers and checksum without opening USB. The release uses optimization
level `s` to fit the existing three-sector update region.

Cargo also links build scripts, procedural macros and tests for the host.
Both firmware tasks prefer the system `cc`. If it is absent, uv downloads
and caches Zig 0.15.2 on first use (about 89 MiB on Linux x86-64).
This requires no system package changes. Rust still links the ARM ELF.

## Commissioning

This image can energize the bridge. It is specific to the paired Mini V1.0,
GIM8108-8 phase order, 21 pole pairs, negative MT6701 direction and
4.143551 rad electrical offset. **Leave J4 pin 5 open.** PC12 drives
MOSI during DRV8301 configuration. Changing a motor, sensor mounting
or wiring requires revalidating alignment, phase order and current polarity.

Follow the [USB installer procedure](../../src/robot/xdrive.md#rust-bench-over-usb).
Keep motor phases disconnected and individually insulated for the first
checks. On the [motor page](../../src/robot/dashboard/motor.md#rust-bench),
connect, verify bus and encoder, leave the shaft still for one second,
then use **Check**. This commands 10,000 cycles of synthetic feedback
at 60 output rpm with real PWM pins and PB12 held low. Verify the gate,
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

## Signals and scheduling

At boot the controller holds the gate and six phase inputs low for 100 ms
before testing the J4 clock pull-up and SPI pins. A failed pin check reports
`ENCODER_PINS`. At 20 kHz the MT6701 then has 100 ms to deliver 20 consecutive
frames with valid CRC and magnetic status. A rejected frame resets the streak.
No command can start a check or raise the gate during acquisition. Failure
to acquire reports `ENCODER_START`. After acquisition a single invalid frame
latches `ENCODER`, including during the one-second stationary check.
SPI transfer faults, bus voltage and deadline checks remain active throughout
sampling. Inspect J4 with both supplies removed before retrying.

The F405 uses the Mini's 8 MHz crystal, 168 MHz CPU and 48 MHz USB.
TIM1 runs center-aligned with ARR 4200. OC4REF triggers paired injected
ADC1/2 conversions at count 3600. The priority 0 ADC interrupt reads B,
C and bus, then the MT6701 over SPI3. Only this interrupt can raise
PB12 or connect complementary PWM with 84 cycles of dead time. The
independent watchdog resets a stalled sampling path. A watchdog reset
boots to a fault. Power and software resets never start a run.

A valid run wakes the driver with all six inputs low. Starting at 12 ms,
13 SPI transfers replace encoder reads to verify reset state, latched
60 mV overcurrent protection and 80× gain. PD2 monitors driver faults.
After 20 ms settling, collect 2,048 stationary offset pairs. Both must
stay within 1,792–2,304 counts and span at most 36 counts. Require means
of 1,967–2,031 for B and 1,929–1,993 for C. Enter PWM on a zero vector.

Startup enables the F405 flash instruction and data caches and prefetch,
retaining five wait states at 168 MHz. The USB command parser validates
current-loop parameters, reduces the electrical offset and computes the
voltage scale before publishing Check or Run. At the transition to PWM,
the ADC handler binds the synthetic or freshly measured shunt offsets
and resets the PI and feedback state. This transition has the same timing
limits as every other sample.

The 20 kHz current PI uses measured B and C, reconstructed A and the
electrical rotor angle. A priority 2 TIM2 interrupt consumes 20 filtered
q readings and unwrapped rotor displacement per 1 ms window. The mechanical
observer uses output coordinates at 8:1 and 10 Hz bandwidth. A pending
window at the next handoff trips the drive. USB runs below both interrupts.
Late calculations above 43 µs suppress compare writes. Work reaching 46 µs,
bad phase, ADC overlap, invalid feedback and independent protection trips
disable the bridge and latch the first fault. Release ramps down at 400 A/s
and requires a quiet current tail within 30 ms.

The observer uses measured q current through saturation and at rest.
Sustained current sets the excess I²t baseline and thermal derating only.
A stalled motor may reach peak current. Select limits for the fixture and
release Run before removing a restraint. Stored settings may allow peak
current indefinitely if the sustained setting equals peak.

The velocity ramp targets at most one response time of acceleration ahead
of measured speed in the requested direction. Position keeps its destination.
If a millisecond of motion exceeds the ramp magnitude or position speed
limit by more than one encoder count, or filtered speed reaches the speed
ceiling, suppress current that would accelerate farther in that direction.
Only reductions toward zero may use the Stop rate of 400 A/s (0.4 A per
motion update). Other changes stay at 4 A/s. This reduces release overshoot
without classifying the source of resistance. Independent speed trips remain.

## USB protocol

The paired 0483:5740 CDC application accepts LF or CRLF terminated ASCII.
Only the USB foreground parses commands and formats telemetry. DTR must
stay asserted. Timestamps are wrapping unsigned 20 kHz device ticks.

- `READ` requests one snapshot. Polling cannot renew motion.
- `TEST RUST1 tick` requests the gate-off check. Movement cancels setup.
- `RUN RUST1 tick mode goal ma mrpm mv ms cp ci md qe de travel accel response observer b0 sustain`
  uses the dashboard integer settings in that order. Modes 0, 1 and 2
  command q mA, output milli-rpm and relative millidegrees. Voltage is mV,
  current is mA, acceleration is milli-rpm/s and response is ms. Current P
  is scaled by 1,000. Gain is output rad/s²/A times 100 and must be positive
  for motion and zero for torque. Observer must be 10. Zero duration still
  requires a live lease.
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
  since boot. Divide cycle counts by 168 to get microseconds.

`READ` replies contain `RUST1` then tick, phase (idle/test/offsets/drive/
stopping/fault numbered from zero), ready, checked, rotor count, output
millidegrees, milli-rpm, q/d/request mA, bus ADC count, worst cycles, run
tick, warnings, d/q mV, q/d warning thresholds, disturbance mrad/s², q
headroom mV, exposure per mille, constraint flags, ramp milli-rpm, fully
disabled flag and fault number (zero or one-based Fault enum). Full
shutdown requires both gate and bridge pins low and timer outputs disabled.
The shared fixture is `tests/rust1.txt`.

## Software DFU

Use the [paired USB installer](../../src/robot/xdrive.md#rust-bench-over-usb).
For routine updates on the secured bare Mini, `mise run flash-rust`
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

The current fixture comes from SERVO7 Controller::run with the bundled
host stubs and SimpleFOC 2.4.0. Each 16-row group starts with a fresh
3 A limit, B/C zeros 2000 and 1961. Columns give equal d/q limit in mV,
rotor count, B, C, bus, request in mA, filtered d/q in mA, command d/q
in mV and A/B/C timer counts. Allow one unit of rounding per result.

The motion fixture samples Servo::motion in velocity and position modes.
It records mode, elapsed ms, request A, estimated rad/s, disturbance
rad/s² and the archived blocked state. The test checks observer estimates
for the full 180 ms. Where SERVO7 cut compensation or reset the ramp,
check the continuous ramp and full compensation separately. Rust leaves
constraint bit 2 clear. Old recordings can still show Blocked hold.

Plant tests use a one-tick voltage delay, quantized encoder and noisy
two-shunt ADC. The provisional motor uses 1 Nm/A at the output and
0.00008 kg m² rotor inertia. The centered 76 g tube adds about
0.0015925 kg m², excluding the mount and ties. These are estimates.

The low-current release test uses a 5 rpm target, 1 rpm/s ramp, 500 ms
response, 10 Hz observer and 145 rad/s²/A. At 200 mA peak and 100 mA
sustained, the tube simulation settles after six seconds held at rest.
High-current release can exceed the target substantially. In a separate
60 s stall simulation with peak and sustained both 3 A, 3 V axis limits
and current PI gains 0.4 and 100, release reached about 18 rpm unloaded
and 16 rpm with the tube. Hardware release speeds remain unverified.

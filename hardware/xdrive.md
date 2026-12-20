# XDrive Mini V1.0 with an external MT6701

The standalone PlatformIO project targets the XDrive's STM32F405RG directly.
It adapts the board setup from [SimpleFOC's example at 338394e](https://github.com/simplefoc/mks_xdrive_mini_firmware/tree/338394eb8016f0fbc6b1b8ff90de2995ad1eaad9).
This brings up USB and rotor feedback first. It omits CAN, web control and the
general motor commander. No Nucleo is involved. The 24 V bench build has one
unloaded test, with no persistent torque commands.

These builds are experimental. Sensor tests do not validate motor control.
Secure the motor with no tube, saddle, weights or other load attached. Disconnect power
before handling connectors. Provide an independent motor power cutoff.

## Wiring and mechanical fit

Check the board revision and connector orientation against the
[MKS schematic](https://github.com/makerbase-motor/MKS-ODrive/tree/master/Hardware/MKS%20ODrive%20MINI).
Use an SSI-capable MT6701 breakout with 3.3 V supply and logic. Confirm its
interface strapping and pin labels. Use short wires away from the phase leads.

| J4 pin | XDrive | MT6701 |
|---|---|---|
| 1 | 3V3 | VDD |
| 2 | GPIO6 / PB2 | CSN |
| 3 | PC10 | CLK |
| 4 | PC11 | DO |
| 5 | PC12 | Leave disconnected |
| 6 | GND | GND |

J4 shares SPI3 with the onboard AS5047 (PA15 select) and DRV8301 (PC13 select).
The firmware deselects both before polling the MT6701. The
[SimpleFOC driver notes](https://github.com/simplefoc/Arduino-FOC-drivers/tree/v1.0.9/src/encoders/mt6701)
report shared-bus trouble. Check that DO releases MISO with CSN high before
enabling the driver. If it stays driven, stop and isolate DO electrically or
change interfaces. A valid angle alone cannot establish this.

Centre the sensor on the input rotor magnet. Measured from the rear housing
plane, the Ø17.98 mm boss rises 1.50 mm and the magnet face is recessed
0.44 mm into it, at +1.06 mm. Check clearance to the entire rotating boss
through a full turn. Keep the driver and its heatsink separate from this sensor.

## Build, recovery and encoder check

Use PlatformIO Core 6.1.18 in the extracted firmware project. The platform
and SimpleFOC versions are pinned. The clock uses the V1.0 8 MHz crystal
for a 168 MHz core and 48 MHz USB. Build without uploading with `pio run`.
For a host decoder check, run
`g++ -std=c++17 -O2 check/frame_test.cpp -o /tmp/xdrive-frame && /tmp/xdrive-frame`.

Flashing replaces the installed firmware. First save the existing configuration
and obtain a matching recovery image. If using STM32 DFU for backup, confirm
the target and memory map with `dfu-util -l`. For an unprotected 1 MiB F405RG
in system DFU with internal flash on alt 0, read it before writing with
`dfu-util -d 0483:df11 -a 0 -s 0x08000000:1048576 -U original.bin`. Check the
file is 1,048,576 bytes and preserve it off the device. If readout protection is
active, stop. Removing protection can erase flash. To restore that raw backup
on the same board in DFU, use
`dfu-util -d 0483:df11 -a 0 -s 0x08000000:leave -D original.bin`.

1. Leave the motor phases disconnected and insulated. PB2 also serves as
   BOOT1. For this harness, switch off board power and unplug USB before
   unplugging J4. Connect USB, hold BOOT while restoring board power, then
   release BOOT after a second. Verify the STM32 DFU identity. After verifying
   flash, remove both supplies again before reconnecting J4 for normal boot.
2. Run `pio run -e encoder -t upload` and reset into normal boot. Open the
   board's USB CDC port at 115200. The default image holds PB12 low and has
   no PWM, arming or alignment code. The sweep reports live angles at 10 Hz.
3. Slowly turn the unpowered motor. Check that angle advances smoothly and
   reverses, with eight rotor revolutions per output revolution. A fixed
   plausible value is insufficient. Inspect the cumulative error counts.
4. CHECK_SSI means a CRC failure or a constant all-zero/all-one frame. An
   exact zero angle with zero status also produces all zeroes. Move slightly
   and retest. WEAK, STRONG and TRACK_LOST require checking the magnet, gap
   and centring. Do not proceed with unexplained errors.

The original SPI reader uses mode 2 with the SimpleFOC timing convention of skipping
the first sampled bit. It checks the full 14-bit angle, 4 status bits and
6-bit CRC per [MT6701 rev 1.8, p. 26](https://www.magntek.com.cn/upload/pdf/202407/MT6701_Rev.1.8.pdf).
Confirm framing and clock edges on the real board. Host tests check decoding,
not electrical timing.

## SSI timing diagnostic

Use the separate SSI-only diagnostic with the existing J4 wiring and pull-ups.
The bench unit measured 0.06 V and 3.27 V at chip pin 8 during five-second
holds. These levels meet the DC limits. A meter cannot verify the edges during
a transfer. For a scope check, observe CSN, CLK and DO at chip pins 8, 7 and 6
relative to sensor ground. Attach probes with both supplies disconnected.

The board holds the gate low, leaves PC11 as an input and clocks the encoder
without any I²C transactions. Each profile runs for 100 reads at a nominal
100 Hz. Timing values are requested microseconds before GPIO overhead, bus
rise time and interrupts. All profiles release CLK between frames.

| Profile | First sample | Clock half-period | CSN setup |
|---|---|---:|---:|
| 0 | Falling edge after first rise, CLK low at select | 5 | 12 |
| 1 | Same as 0 | 2 | 12 |
| 2 | Same as 0 | 10 | 100 |
| 3 | Falling edge after first rise, CLK high at select | 5 | 12 |
| 4 | Same as 3 | 2 | 12 |
| 5 | Same as 3 | 10 | 100 |
| 6 | First falling edge, CLK high at select | 5 | 12 |
| 7 | Same as 6 | 10 | 100 |

Use one USB reader at a time. The angle page plots only live `GATE_OFF`
reports. A raw serial capture also includes `SSI_STAT` totals by profile and
`SSI_FIRST` records replaying the first 30 usable frames since boot. Deduplicate
these by sample number. RAM clears on reset. Save the capture before cycling
power. Keep the shaft still for two complete sweeps, then slowly turn it by
hand. Check repeatability, magnetic status and angle tracking in both
directions before choosing a timing. An isolated CRC match can occur with
incorrect framing. Keep the phases disconnected throughout this test.

## Fixed 1 kHz SSI check

The sweep saved 30 matching frames of 0x21141D at rest (46.52°, normal
field), close to 46.47° over I²C. It counted 321 accepted frames but
eventually returned only ones. The capture began after the failure, so
it cannot identify the cause. Hold profile 0 constant to test sustained
operation without switching framing or using I²C.

The fixed reader uses TIM6 for 1,000 attempts per second. USB reporting
runs separately. Keep the phases disconnected and insulated. Use the
angle page or a serial capture, one at a time. The page reports the rate
of attempts alongside cumulative error counts. The raw stream includes
`SSI_EVENT` records for the first sample, first failure and first recovery,
retained in RAM until reset. Check their sample numbers before interpreting
repeated records. All zeros and all ones count as errors.

Run for several minutes at rest and then turn the shaft slowly both ways.
Verify continuous sampling, direction, wraparound and error counts. A
steady 1 kHz attempt rate alone says nothing about the validity of the
angles. Investigate any failures before considering motor power.

## SPI3 test

The replacement MT6701 with software SSI produced 30,000 valid reads
in a 30 s hand rotation test. Keep that firmware as a reference. The
standalone SPI3 build is an encoder test only. PB12 stays low, PA15 and
PC13 stay high, and PC12 stays disconnected from the encoder. Leave all
three motor phases disconnected and insulated. Use the same J4 wiring.

SPI3 uses PC10 as a push-pull clock and PC11 as input. Mode 1 reproduces
the successful framing with CLK low at selection and 24 bits sampled on
falling edges, MSB first. PB2 stays low for all three bytes. The 42 MHz
peripheral clock gives 2.625 MHz at /16 or 5.25 MHz at /8. The raw wire
times are about 9.14 and 4.57 µs respectively, before select delays and
software overhead. Confirm framing and signal integrity on the bench.

TIM6 requests a tick every 50 µs. The test schedules a fresh SPI read
every 20, 4 or 1 ticks and measures rotor motion every 20 ticks. USB
runs outside the interrupt. A bad sample breaks the motion estimate.
No PWM, current sensing, alignment or torque loop runs in this build.
A future current controller needs a PWM-synchronised sampling trigger.

Boot starts at the first setting. To change settings, close the angle
page's connection and send one exact line over USB CDC at 115200 with LF
or CRLF. These settings are volatile. Each selection starts new counters.

| Serial line | Read rate | SPI clock | Check |
|---|---:|---:|---|
| `SPI 1000 2625` | 1 kHz | 2.625 MHz | Compare with the software reader |
| `SPI 1000 5250` | 1 kHz | 5.25 MHz | Change the clock alone |
| `SPI 5000 5250` | 5 kHz | 5.25 MHz | Check interrupt and USB timing |
| `SPI 20000 5250` | 20 kHz | 5.25 MHz | Check all 600,000 attempts in 30 s |

The slower clock also accepts 5,000 and 20,000 reads/s. At each stage
compare 30 s of counters, then turn slowly in both directions. Check
field and CRC errors, wraparound, timing, and sustained good reads. The
dashboard shows the latest 1,000 intervals and the cumulative overruns.
Inspect the raw event records for intermittent faults. Stop on errors.
A bus or SPI hardware fault halts transfers until reset. Keep the gate
off and investigate before power cycling. Clean angle reads alone cannot
establish that the encoder releases MISO for the other devices.

## PWM-synchronised ADC bench images

Use the standalone PlatformIO current-sense project. Leave all three motor
phases disconnected and insulated for **both** images. Use the backup and
J4 power-down procedure above for manual recovery. Keep J4 connected for
[software DFU](../src/robot/xdrive.md). Neither image has phase switching
or motor commands. Keep the independent power cutoff available.

In the 20 kHz hand test the SPI-only firmware rejected 15 all-zero words
in 600,000 reads. All 15 fell in 20 ms telemetry intervals containing a
zero crossing. The ADC images decode zero as 0° with the same CRC and field
checks as other angles. The raw zero count is informational. A grounded
data line can now appear to be a stationary rotor at zero. Verify motion
in both directions. Do not rely on this reading to enable torque.

### Timing image (default)

Build with `pio run -e timing`. PB12 stays low. TIM1 runs a 20 kHz
centre-aligned carrier at 168 MHz with ARR 4200. Its internal channel 4
triggers both ADCs on the upward crossing of 3600. All timer outputs are
disabled. PA8–10 and PB13–15 stay low as GPIO. Per the [V1.0
schematic](datasheets/makerbase-xdrive-mini-schematic-v1.0.pdf), PC0
is SO1 (B, R17) and PC1 is SO2 (C, R16). Both shunts are 0.5 mΩ.
ADC1 also reads PA6 (19:1 bus divider). The ADC1 completion interrupt
checks for a fresh ADC2 result and reads the MT6701 via SPI3 at 5.25 MHz.

Capture USB CDC at 115200 for 30 s at rest and again while turning by hand.
Expect 600,000 samples per run, 50,000 µs per 1,000 intervals and no
overruns. Inspect `ADC_RUN` and `ADC_WINDOW` on serial. The angle page
accepts the existing `GATE_OFF` reports. Check latency from trigger to
interrupt and total through SPI processing against the **50 µs** period.
These measurements exclude final accounting and interrupt return. A halt
requires investigation and reset. Gate-off shunt readings cannot establish
zero-current offsets because the amplifiers are asleep.

### Offset image (separate, disconnected phases only)

`pio run -e offsets` builds the second image. It boots with EN_GATE low.
Check the phase inputs are low and the driver is in its reset state. Confirm
each SH_X is below 8.5 V at enable per the [DRV8301 power-up erratum,
§8.1.1](https://www.ti.com/lit/ds/symlink/drv8301.pdf). Check supply,
MISO release and timing first. Use the serial procedure in the package.
The explicit one-shot request raises **EN_GATE**, waking both the gate
driver and current amplifiers. The six static low inputs rely on the
device's reset-default 6-PWM mode (Table 1). No phase pin receives PWM.

The original offset image measures at nominal reset gain (10 V/V).
The 80× package adds a gate-off `PROBE MISO` check. With all selects high,
it pauses encoder reads and alternates PC11 between floating input and
weak pull-down every five seconds. With a 4.7 kΩ breakout pull-up to
3.27 V and a 30–50 kΩ internal pull-down, expect about 2.83–2.99 V under
load and near 3.27 V unloaded. A line stuck near either rail needs
investigation. This static check cannot rule out contention during clocks.
Keep J4 pin 5 unconnected. End the probe with `END PROBE` and verify live
angles resume before the separate measurement request.

In the 80× test the controller waits 12 ms after enable, checks the
driver's status and control registers and writes only `0x180C` on SPI3.
Each 16-bit response belongs to the previous request. Require verified
control register 2 readback (`0x180C` including the address). A full
EN_GATE reset restores defaults, so configure and verify on every wake.

Both versions allow 20 ms for startup, collect 4,096 pairs over 204.8 ms
and lower EN_GATE. Require a retained `ADC_OFFSET state=COMPLETE` and
gate-off confirmation. Check mean/min/max in ADC counts against half
scale for B and C and compare bus voltage with a meter. The nominal scale
at 80 V/V is 20.1 mA/count with a 3.3 V reference. Zero-current data
alone cannot establish actual gain, polarity or closed-loop performance.

### SimpleFOC current calculation with phase outputs disabled

The separate shadow package uses the offset updater path and a different
one-shot command. Keep all three motor leads disconnected and insulated.
Its only SimpleFOC driver stores three computed voltages in RAM. TIM1
outputs stay disabled and all six phase inputs stay low. No alignment,
shaft motion or web control is available. Keep the same supply, cutoff,
shared-bus and SH_X checks as for the offset measurement.

At boot, `FOC_DRY` uses 2,048 synthetic current pairs and four electrical
angles with EN_GATE low. Check timing and the expected d/q components
before requesting live measurements. During the single 224.8 ms wake,
20 ms covers startup and verified 80× gain. The first 2,048 ADC pairs
establish fresh offsets. The next 2,048 run SimpleFOC 2.4.0 `loopFOC()`
at 20 kHz with zero d/q targets. The estimator assumes positive B and C
polarity, reconstructs A as −B−C and assumes 21 pole pairs with positive
direction and arbitrary electrical zero. These conventions are unverified.

`FOC_STAT` reports mean, RMS and absolute peak in A or V. Use phase values
to assess zero-current noise. The unaligned d/q frame cannot establish
torque. The PI gains use a provisional 300 Hz bandwidth and half the
line-to-line R and L. Check both `FOC_SHADOW` and `ADC_RUN` against
50 µs and require a completed run with repeated gate-off confirmation.
This tests computation time and noise with no switching or current load.

## Phase identification

The separate pulse package boots with EN_GATE low. Use the
[USB updater](../src/robot/xdrive.md) with `--pulse`. Keep motor leads
disconnected and insulated during DFU. First test TIM1 and the injected
ADC trigger with the driver disabled. Repeat those checks after a power
cycle. They exercise MCU inputs to the driver and cannot verify the FET
waveforms, current magnitude or phase wiring.

The live test requires separate authorization per path. Start with the
motor secured and unloaded, a stationary rotor, fused current-limited
supply and independent cutoff. Remove USB and 24 V and wait for discharge
before handling leads. Verify the phase connections, insulation and
resistance before restoring power. Verify each SH_X is below 8.5 V
before enabling and remove probes. Keep clear of the rotor.

The test uses A high and either B or C low. TIM1 one-pulse mode limits
the high-side request to 8 µs. This is full bus voltage for that interval.
The rev 1.4 manual gives 403 µH and 0.439 Ω line-to-line. The bench
motor's sheet lists 450 µH and 0.67 Ω as phase values. Each terminal
pair measured roughly 0.7 Ω after subtracting 0.2 Ω of lead resistance.
That measurement does not establish the inductance convention. Assuming
450 µH and 0.7 Ω across the pair gives about 0.42 A at the end of 8 µs
at 24 V. Inductance varies and an incorrect connection
can produce much more. Neither software nor supply limiting can interrupt
a winding short within the pulse. The bridge capacitors can source current
independently of the supply.

Recheck 80× gain and measure fresh offsets before each path. Sample both
shunts during conduction. The schematic places SN1 above R17 on B and SN2
above R16 on C with SP on the ground side. Expect the selected return
channel to fall. Check sign and separation from noise before proceeding.
These checks cannot identify electrical zero or establish closed-loop
stability. No automatic alignment or continuous drive is part of this test.

## Bounded PWM current test

Use the separate PWM package only after both phase checks. The bench
A→B and A→C samples fell by 15.75 and 24.89 counts on the respective
return channels. The other channel changed by less than three counts.
This supports using B as negative feedback and monitoring C independently.
The two samples cannot calibrate the current scale or predict peak current.

Use the [USB updater](../src/robot/xdrive.md) with `--pwm` and isolated
phases. The first test exercises TIM1, the ADCs, encoder and controller
with EN_GATE held low and synthetic feedback. Require a complete
44-frame trace, clean timing, a stationary encoder and repeated gate-off
reports. Repeat the rehearsal after reconnecting with both supplies off
and restarting normally. The same powered-test precautions and phase
voltage checks as for phase identification apply before a live request.

The live test is a separate, single-use A→B request. It rechecks 80×
gain and averages 2048 fresh offset pairs before any PWM. At 20 kHz a
fixed-point PI controller targets 12 ADC counts (nominally 0.242 A).
Each of 32 frames permits at most one TIM1 hardware pulse of 1–3 µs.
The B return remains on for another 12 frames with A off to check decay.
Compare measured B current to the target during the final 12 driven
frames and inspect C throughout. The sample starts about 6 µs after
the falling edge. Switching transients, settling and diode conduction
can bias it. The target and software stops cannot bound peak current.
This test uses no electrical angle, alignment or torque control.

## Hand-turn electrical alignment

The 24 V bench A→B run averaged 254 mA over the last twelve driven
samples for a 242 mA target. The unused C channel measured 98 mA RMS
during drive and 44 mA during decay. A single trace cannot distinguish
switching noise from other causes. Measure bias and noise again before
trusting the currents for electrical alignment.

The alignment image keeps all high-side inputs low and the TIM1 phase
outputs disconnected. It estimates rotor flux direction from current
generated by slow hand rotation. Each 4 ms window briefly connects all
three low sides for 200 µs, then opens them for 3.8 ms. This produces
braking torque. The firmware monitors the three logic inputs, timing,
encoder, shunts, supply and driver fault signal. Software limits do not
replace an independent cutoff. Do not drive the shaft with another motor.

Use the [updater](../src/robot/xdrive.md#hand-turn-alignment) with
the phases isolated for flashing and the first gate-off check. Reconnect
in the verified phase order with power removed and the bus discharged.
Repeat the disabled check, observe the same pre-enable voltage and
bench precautions as for phase identification and follow the package
procedure. A separate authorized brake capture records eight seconds
at 250 Hz. Hold still for the first second after calibration, then turn
the bare output slowly about 45° each way. At 8:1 this gives about one
rotor turn per direction. Do not force the gearbox.

The offline fit uses B and C after subtracting their stationary means.
The Clarke vector is (−B−C, (B−C)/√3). At the beginning of a short,
generated current opposes the change in magnet flux. Fit this vector
against signed speed and rotor angle for both directions and 1–32 pole
pairs. Require a distinct 21-pair match and forward and reverse offsets
within 10 electrical degrees. The SimpleFOC convention is
`direction × 21 × rotor_angle − zero_electric_rad`, wrapped to one turn.
The result is provisional. Changing phase order, sensor position or
magnet orientation invalidates it. Check independently before torque
control. No calibration is stored in flash.

## Fixed-vector polarity check

Use the [polarity image](../src/robot/xdrive.md#polarity-check) only on
the secured, unloaded bench with an unchanged phase order and a valid
hand-turn estimate. Check the supply, cutoff, phase voltages and gate-off
rehearsal as above. Keep hands and probes clear. This test can move the
motor. Each live request requires specific authorization.

Only A can source current. B and C sink it together. Individual TIM1
one-shots drive up to 80 frames at 20 kHz. The sum of the two return
currents closes the loop at a nominal 0.242 A. Sixteen additional frames
allow decay. The target and sampled limits cannot bound within-pulse
peaks. The rotor angle never selects the driven phase.

For positive return readings b and c, the current vector is
`(b+c, (c-b)/√3)`. Project it onto the q axis at the candidate
electrical angle. The expected sign of the raw encoder displacement
is the sign of this projection times the fitted sensor direction.
Choose a starting angle with a substantial predicted response. Compare
the observed movement with the pre-drive noise and check the decay and
gate-off reports. Static friction, cogging, backlash and measurement
noise may obscure a response. A signed response can screen for reversed
polarity. It cannot certify the exact zero, torque scale or stability of
a rotating field controller.

## Optional unloaded test (separate bench firmware)

Only after clean feedback, a shared-bus check and independent confirmation of
the V1.0 phase mapping, shunts and supply, build explicitly with
`pio run -e bench`. Upload in DFU with `pio run -e bench -t upload`. Disconnect
power to connect the phases. Secure the motor and keep clear of the output.
Use a fused, current-limited 24 V supply with a regeneration plan. A 350 W
rating supplies no phase-current protection.

Check for `BENCH GATE_OFF`. A single line `UNLOADED TEST` terminated by LF
starts one attempt per reset. **Alignment moves the shaft** and uses voltage
control before the current loop starts. The 0.25 A command limit does not
limit alignment current. Software checks cannot replace the hardware cutoff.
SimpleFOC's blocking alignment delays can delay a cancellation. Cut motor
power immediately on unexpected motion or noise.

- The input check accepts 21–26 V and requires a second of valid feedback.
  The DRV8301 gain is written and read back before shunt calibration.
  [TI sections 7.5 and 7.6](https://www.ti.com/lit/ds/symlink/drv8301.pdf)
  specify address 3 at bits 14–11 and gain 3 at bits 3–2, giving 0x180C.
- The GIM8108-8 manual rev 1.4 p. 6 gives 21 rotor pole pairs. Initial PI
  gains estimate per-phase resistance and inductance at half the line-to-line
  values of 0.439 Ω and 403 µH. These are provisional. Alignment uses 0.30 V.
- After alignment and phase checks, the foreground loop requests zero for
  100 ms, 0.15 A for 100 ms and zero for 50 ms. TIM8 supervises a 14 s
  total attempt timeout. This is not a verified loop rate or a hardware trip.
  The final print gives the outcome and loop statistics for the pulse window.
  Inspect failures before resetting. Do not increase limits to force a pass.

## Printed sensor bracket

Run `mise run encoder-mount` for the MT6701 plate in `build/encoder`.
Use the combined STL on a 180 mm bed, flat faces down. It places two
alternatives side by side, with the shorter feet on the left. The separate
STLs and SolidCraft script use the same geometry. PETG, 0.2 mm layers,
six walls, six top and bottom layers and 45% gyroid need no supports.

With power disconnected, leave the four stationary brass posts installed.
The outer mounting square is 31 mm and the inner PCB square is 17 mm.
The design assumes the chip is centred on that square, the board fits
within 25 × 25 mm and the hardware accepts M2. All bores are Ø2.4 mm.
Check threads and available depth before fitting screws. Do not force them.

1. Start with the taller right-hand part (6.2 mm total). Put the **back**
   of the PCB against the four small pads, chip facing the magnet. Use four
   low-profile M2 screws from the chip side into nuts on the flat back.
   M2 × 8 is a starting point for a 1.6 mm PCB. Insulate exposed pads and
   secure the new CSN wire to the board. Route wires out a scallop, away
   from the rotor, without tension on pin 8.
2. Seat the four taller feet on the brass posts. Check that the feet seat
   evenly and the chip is concentric. If the threads are M2, M2 × 8 projects
   1.8 mm from this carrier or 2.6 mm from the shorter one before washers.
3. Check that the board, chip, screw heads and wires clear moving parts
   through a full hand rotation before power. Measure the actual gap.
   With the reported 2.2 mm from post tops to magnet, an assumed 1.6 mm
   PCB and 1.75 mm chip height, estimated face gaps are 2.05 mm on the
   taller part and 1.25 mm on the shorter part (5.4 mm total).
   If the encoder reports weak field after centring, power down and try
   the shorter part only if it still clears. Never stack the brackets.

## Bounded three-phase current check

This experiment follows the fixed-vector check. It uses the candidate
direction, pole count and offset from this bench's hand-turn capture.
Changing the motor, phase order, magnet or encoder mounting invalidates
that estimate. Keep the output bare and the motor secured. See the
[updater](../src/robot/xdrive.md#software-dfu-on-the-paired-unloaded-bench)
for phase isolation and the specific supervised software transitions.

A disabled rehearsal exercises both signs with synthetic feedback.
Verify six timer outputs, sampling, encoder status and gate-off before
requesting power. Check the phase voltages and clear the area before
each separately authorized test. Keep the fused current-limited 24 V
supply and independent cutoff in reach. A request can move the motor.
Never queue commands or automatically retry. Stop on a fault or
inconclusive result.

SimpleFOC computes d and q currents from the two shunts and rotor angle.
The phase voltage differences determine the widths of three complementary
one-shots per frame. The timer supplies dead time and stops at each frame.
A stationary low-side interval lets the current decay before shutdown.
The signed q target is a sampled current setpoint. Pulse peaks can exceed
it. Compare measured current, motion, timing and shutdown independently
for each sign. These tests cannot certify sustained operation, torque
calibration or safe operation with a lever attached.

## Supervised servo control

The dashboard and direct USB clients use the same [servo commands](../src/robot/dashboard/motor.md#one-servo-command-set).
SERVO3 makes voltage budgets, tracking tolerances, velocity ramp and
relative position travel per-run settings. It keeps the existing shunt
sampling window and derives the combined voltage budget from the bus.
Validate actual PWM timing, tracking and decay before increasing settings.
The optional USB auto-stop timer leaves every other limit unchanged.
Every start requires the same gate-off rehearsal result, stationary
shaft, offset calibration and fresh hold signals. Reset never starts motion.

At 60 output rpm, 8:1 gearing gives 480 rotor rpm, 131.072 encoder counts
per millisecond and 6.55 counts per current loop. The feedback check allows
12 counts per loop and tolerates one lost sample. Loss of two consecutive
samples while driving trips FEEDBACK_LOST. The 142-count raw speed trip
is about 65 rpm. The filtered trip is 63 rpm. Both use the rotor encoder.
Relative output position wraps after each estimated turn. These limits
do not establish achievable speed or stability at 24 V.

The 7 A ceiling applies to the q current request and sampled current
protection. The two 0.5 mΩ shunts at 80× give about 40 mV/A. At 7 A
the expected change is 280 mV, about 347 ADC counts at 3.3 V. Verify
the actual scale, direction, tracking and decay at low current first.
Sampled limits cannot guarantee instantaneous peaks or physical speed.
The firmware does not measure winding temperature. Verify heating, supply
and cutoff independently before sustained operation on the bare fixture.

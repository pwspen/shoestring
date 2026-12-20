# Servo USB protocol

115200 CDC, DTR asserted, ASCII lines terminated with LF. The foreground
accepts one packet at a time. No commands are persisted. No automatic
retries or restart after a fault. The idle DFU marker ends in servo.
The updater alone uses ENTER DFU when the gate and phase pins are low.

The common 50 Hz SERVO6 and SERVO7 report fields, in order, are device tick, state, ready,
checked, raw 14-bit angle, relative output millidegrees, output milli-rpm,
filtered q and d mA, q target mA, raw bus ADC counts, worst loop cycles,
run ID, decimal warning mask, d and q PI voltage outputs (mV), q and d
tracking warning thresholds (mA), signed bridge DC input estimate (mA) and signed
disturbance acceleration (output mrad/s²), then version-specific fields and the fault label. Disturbance
is zero outside velocity and position drive. SERVO5 omits this last number.

SERVO7 inserts nine integers between disturbance and fault. SERVO6
has no additional fields. In order they are

1. Predicted filtered q (mA) at the current sample.
2. RMS of measured minus predicted q (mA) since the last report.
3. Remaining q PI voltage margin (mV) after bus scaling.
4. Excess current exposure (parts per thousand of 1 A²s, may overshoot on trip).
5. Constraint mask for the last motion update. Bits 1, 2, 4, 8, 16 and 32
   mean current clamp, q voltage saturation, blocked hold, exposure
   derating, speed clamp and slew limiting respectively.
6. Velocity ramp (output milli-rpm), zero outside velocity drive.
7. Signed mean q request in the failing Q_RESPONSE block (mA).
8. Signed mean measured q in that block (mA).
9. Number of the 200 cycles in that block with under 1 mV q margin.

The last three fields are zero except on Q_RESPONSE. Means truncate
toward zero after testing the unrounded sums. Fault reports freeze
the first snapshot. Only interpret electrical readings in drive,
stopping and faults taken after current calculation.

The DC estimate averages (DB − DA) IB + (DC − DA) IC over active
cycles in each 20 ms report interval, using the active PWM duties and
measured phase currents. Positive values draw from the bus. Negative
values suggest regeneration. This excludes controller idle draw and
switching and conduction losses. Disregard outside drive and stopping.
States 0 to 5 mean idle, rehearsal, measuring
offsets, drive, stopping and halt. The tick runs at 20 kHz modulo 2^32.
The 168 MHz core has 8400 cycles per tick. Use 3.3 × 19 / 4095 V per
bus count. The rehearsal uses synthetic feedback. Only use current and PI readings during drive, stop or a tracking halt.
Other failures may occur before current is calculated. A run resets output displacement.

The server issues TEST SERVO7 with a fresh tick for a disabled rehearsal.
RUN SERVO7 takes a fresh tick, mode (0 torque, 1 velocity, 2 position),
target (mA, milli-rpm or millidegrees), mA limit, milli-rpm limit, mV
q-axis limit, duration in ms, current P ×1000, current I, d-axis limit (mV),
q error tolerance (mA), d tolerance (mA), travel stop (millidegrees),
velocity ramp (milli-rpm/s), response (ms), observer bandwidth (Hz)
followed by b0 (output rad/s² per A ×100) and the sustained current
limit (1 mA through the requested peak current, integer mA).
All fields are required in every mode. SERVO6 omits the sustained limit.
SERVO6 drops the four mechanical PID fields used by SERVO5. KEEP takes a newer
device tick and the original run tick. STOP takes no arguments. Each
change of mode or gains requires a new physical hold from rest.

The measured electrical angle uses −21 times rotor angle minus
4.14355119 rad. TIM1 is center aligned with 84 ticks of dead time.
The injected ADC trigger occurs on the rising count at 3600 of 4200.
Preloaded commands latch once per period. Gate-off rehearsal checks the
low sampling aperture, observes a common high interval, exercises LADRC and
the current loops and rejects missed deadlines. SimpleFOC receives the
already sampled rotor angle and shunt currents. Signed speeds
and relative position use 8:1 gearing. There is no output encoder.

The driver configuration uses the DRV8301 latched overcurrent mode
with the lowest VDS threshold, 60 mV (TI SLOS719F tables 11 and 13).
Readback of 0x1010 and 80× gain is mandatory before PWM. The physical
trip current depends on the MOSFETs and temperature. The independent
watchdog reloads from the ADC interrupt. Its nominal timeout is 4 ms,
subject to LSI tolerance. A watchdog reset boots gate-off and requires
a new rehearsal. Verify these behaviors on the bench.


## Shared limits and diagnostics

All clients use the same command, stationary start, disabled check and
supervision. No legacy commands are accepted. Each report echoes the
tick used for the last check or start as its run ID. A fresh command
may be at most 2400 ticks old. A run expires after 4000 ticks without
a newer hold timestamp, including the offset acquisition. Release sends
STOP immediately. Reconnect never resumes motion.

Use integer wire units. The target is bounded by the configured current
or velocity in those controls, or strictly inside the travel stop for position. Travel accepts 100–360000
millidegrees, up to one output turn. Ramp accepts 100–60000 milli-rpm/s.
Current accepts 50–7000 mA, speed 100–60000 milli-rpm and voltage
100–5560 mV per axis. For each pair the current PI outputs and integrators
share a scale of min(1, Vbus × 779/4200 × 2/√3 / hypot(dLimit,qLimit)).
This reserves a timer count for rounding, with the existing independent
output checks at ±780 counts. The preview is approximate. Firmware uses
each ADC sample. The 5.56 V input bound derives from the maximum valid
bus sample and is not available at 24 V.

Tracking warnings accept 1–250 mA per axis. These values remain in
effect during drive and stopping. See [current supervision](../../src/robot/dashboard/motor.md#servo5-current-supervision) for the
independent TRACK_D, Q_RESPONSE, Q_EXCESS and DECAY stop conditions.
Set duration to zero for hold until release or
100–3600000 ms for earlier auto-stop. Current P accepts 100–800 and
I accepts 0–1500.

## Mechanical LADRC

Response accepts 100–2000 ms and observer frequency 2–50 Hz. Torque
requires b0 = 0 and bypasses motion control. Velocity and position require
an explicit b0 from 10 to 100000 in wire units. These are input bounds.
There is no calibrated gain or established safe tuning for this fixture.

With response T in seconds, controller bandwidth w in rad/s is 3.912/T
for velocity and 5.834/T for position (ideal 2% settling). Require observer
bandwidth at least twice w, rounded conservatively. Response in ms times
observer Hz must reach 1246 for velocity or 1858 for position.

Every millisecond the observer predicts displacement and speed under
constant acceleration b0 × mean measured q + estimated disturbance.
Use the preceding twenty filtered q samples in amperes. Unwrap the
negative rotor counts at 20 kHz, then convert differences to output
radians using 8:1. Store estimated angle relative to the latest measurement
so telemetry wrap does not inject a step. Reset on every run.

For sample interval h = 0.001 s and pole p = exp(−2π × observer Hz × h),
correct predicted angle, speed and disturbance by displacement innovation
times (1−p³), 1.5(1−p)²(1+p)/h and (1−p)³/h² respectively.
Velocity requests ramp slope + w × speed error. Position requests
2w × (clamp(w × position error / 2, ±speed limit) − estimated speed).
Subtract estimated disturbance and divide by b0 for the q request.
Clamp to the selected current and slew by at most 4 A/s in drive.
On Stop, bypass the observer and slew to zero at 400 A/s under
independent decay supervision. Both d/q current PI loops stay at 20 kHz.

## SERVO7 constraints and diagnostics

The independent current and decay checks remain active. The 1 kHz
governor counts a block when a nonzero velocity target or position error
over four counts persists for 100 ms with net rotor motion under four
counts and same-direction mean q above 25% of the request. Movement of
four counts or removal of motion demand exits blocked hold. This can
also detect stiction or very slow motion.

On a block, rebase the velocity ramp to zero without differentiating
the reset. Bound the continuing effort by sustained current. With speed
v (absolute velocity goal or position speed limit), observer frequency
f in Hz and gain b, also cap at min(πfv/(3b), √(4v/b)) A. This allocates
half the speed budget to three observer time constants and half to
shedding current at 4 A/s, assuming a rigid unloaded model. Allow at
most half of that cap for disturbance compensation. Continue observing
the actual q current. Position retains its target with bounded approach
speed. Sudden release can still overshoot, particularly during detection.

Omit velocity acceleration feedforward when already ahead of the ramp.
At the selected speed ceiling suppress further outward drive. If q PI
saturates in at least ten of twenty cycles with at least 25% same-sign
current delivery, inhibit further same-direction demand growth and pause
a ramp into that rail when current falls short. Missing response still
has its own independent trip. All drive limits precede current slew.

Every 20 active samples add max(0, mean(d² + q²) − sustained²) × 1 ms
to a persistent counter. Idle gate-off time removes at most 1 A²s/min.
A reset loses the counter. Reserve the excess needed to ramp down at
4 A/s from the next possible request. At 80% including this reserve,
derate to 90% of sustained for the rest of the run, including torque mode.
Measured exposure reaching 1 A²s latches I2T even during Stop. These
provisional bench limits do not establish a thermal rating.

The shadow model projects the rounded PWM compares and bus measurement
to q voltage for the next 50 µs step. It uses provisional 0.35 Ω and
225 µH per phase, 21 pole pairs and 1 N·m/A at the 8:1 output. It predicts
q from the previous reconstructed unfiltered q, filtered d, rotor speed,
back EMF and cross coupling, then applies the 100 µs current filter.
It omits inverter losses, dead time, gearing losses and magnetic saturation.
Neither predictions nor residuals enter control or protection.

Warnings accumulate by bitwise OR until the next accepted check or start.

| Value | Meaning |
| --- | --- |
| 1 | Encoder frame failed CRC or all bits high |
| 2 | Magnetic status outside normal range or loss of tracking |
| 4 | Implausible rotor step |
| 8 | Movement during setup or unsteady start |
| 16 | Reverse excursion in velocity control |
| 32 | Insufficient forward progress over 500 ms |
| 64 | Either current PI output saturated at least once during drive or stop |
| 128 | Absolute q error exceeded the selected threshold continuously for 10 ms |
| 256 | Absolute d exceeded the selected threshold continuously for 10 ms |
| 512 | Stop met the final 2 ms RMS criterion at the 30 ms deadline |

Read the fault field even when warnings are present. See [current supervision](../../src/robot/dashboard/motor.md#servo5-current-supervision)
for thresholds. At 60 output rpm, 21 pole pairs give 168 electrical Hz.
This package was tested with simulated registers and synthetic motion.
Neither actual power-stage timing nor loaded performance is established.

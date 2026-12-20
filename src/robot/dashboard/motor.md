# Supervised XDrive bench control

Open `/motor` from the same robot site as the other tools, using a browser
at the bench. The server owns the paired USB port. The browser sends
commands to the same site and needs no USB access. Close the angle page
and other serial tools first. The [local updater](../xdrive.md) handles
installation separately. Older images cannot accept motor commands here.

Choose **Connect server USB**. Anyone who can access the robot site can
claim an available controller. Restrict site access to trusted operators.
The server checks the browser origin, opens the paired CDC device
exclusively and checks the firmware marker. The connection identifier
is private to the page and expires on disconnect. It provides session
isolation only. The page never accepts arbitrary serial data or exposes DFU.

## Running the unloaded fixture

Use only the original GIM8108-8 with the unchanged phase order, J4 wiring
and MT6701 mounting from the alignment test. Leave J4 pin 5 free. Bolt
the motor down with nothing on the shaft. Use a fused, current-limited
24 V supply and a separate, reachable cutoff. Keep clear. Use the cutoff
for unexpected movement, heating, sound or loss of supervision.

1. Connect and keep the shaft still. Run the gate-off check. It exercises
   the PWM logic and SimpleFOC with synthetic feedback for half a second.
   Check the timing margin. The check cannot verify the power MOSFETs.
2. Set mode, signed target, duration, limits and gains while stopped.
   Torque uses q current in mA. Velocity uses output rpm. Position uses
   output degrees relative to the start of this run. The rotor encoder
   and nominal 8:1 ratio give an estimate, subject to gearbox backlash.
3. Before each run, verify all three phase voltages below 8.5 V relative
   to DC negative at rest. Remove probes, confirm the setup and hold Run.
   A new enable measures offsets for about 122 ms before applying PWM.
   Release to request zero current and gate-off. Wait for confirmation.
   The Stop button is a software request. It cannot replace the cutoff.
4. Inspect current tracking, speed, direction and shutdown before another
   run. A fault latches off. Investigate before resetting. Disconnect
   the page before using the updater. Remove power and verify discharge
   before touching wiring.

## Diagnosing a stop

The browser receives about 50 samples per second over one telemetry
stream. While Run is held, it echoes a new device timestamp about every
40 ms, starting with the first acknowledged offset or drive sample.
It can send the next echo while the previous HTTP reply is in flight.
Reading telemetry alone cannot keep the motor running. Reconnecting
never starts motion or clears a controller fault.

- **Hold signal delayed** means the server requested Stop. It rejects
  echoes more than 80 ms behind the newest report and accounts for
  serial delay. It also requests Stop when telemetry shows 160 ms
  without a renewed hold. Check for confirmation of gate-off.
- **TIMEOUT** is the controller's 200 ms command deadline, including
  offset measurement. **STALE** means a renewal had the wrong run,
  an old timestamp or a timestamp that failed to advance. The firmware
  accepts commands up to 120 ms old. USB DTR loss during operation trips
  **USB**. A telemetry gap or a controller clock reset is reported separately.
- **LIMIT** combines motion, current, voltage and PWM checks. Only
  continuous velocity has a progress check. The report doesn't reveal
  which check failed. The graph shows filtered, sampled current and can
  miss brief peaks. **TRACK** and **DECAY** are separate faults.

## Servo firmware limits

The page uses timed commands. The continuous velocity build also accepts
a separate USB command with its own gate-off rehearsal. Settings apply
to one run and never write calibration. Speed and travel refer to the
estimated gearbox output. Current PI gains are shared by d and q.
Velocity PID and position P use rotor radians, seconds and amps internally.

| Check | Timed commands on the page | Continuous velocity over USB |
| --- | --- | --- |
| Duration and travel | 100–5000 ms, position target ±6°, trip beyond about 10° | No fixed duration or travel cap |
| Speed | Up to 1 rpm commanded, trips above 2.5 rpm or the selected torque-mode speed limit | 0.1–9 rpm magnitude, trips above 9.5 rpm filtered |
| Encoder change in 1 ms | Trips above 9 counts | Trips at 21 counts or more |
| Progress | No progress check | Trips above 91 counts of reverse travel or below 4 net forward counts per 500 ms |
| q current setting | 0.05–0.30 A | 0.05–7 A |
| Sampled phase trip | 0.75 A | Setting + 0.45 A, capped at 7 A |
| Filtered d or q trip | 0.55 A | Setting + 0.25 A, capped at 7 A |
| Current vector magnitude | Individual checks above | 7 A before and after filtering |
| Voltage per axis | 0.10–0.48 V | 0.10–3 V |
| PWM bounds | Under 0.6 V from midpoint, timer 2100 ±120 counts | Under 3.75 V from midpoint, timer 2100 ±780 counts |

Both modes require a stationary shaft within 16 encoder counts for one
second, valid encoder feedback and a successful rehearsal. A step above
four counts per 50 µs trips the motion check. Offset calibration verifies
80× gain and 2048 samples for mean and spread. The firmware checks bus
ADC counts 1372–1698 (about 21–26 V). The page requires 23–25 V to start.

Current control runs at 20 kHz, motion control at 1 kHz. Tracking trips
after 10 ms continuously outside either tolerance (160 mA q error,
180 mA absolute d). A normal stop ramps q to zero and requires 2 ms
with absolute d plus absolute q below 150 mA within 30 ms. The firmware
checks ADC phase, PWM timing and gate state. It trips on calculations
later than 43 µs or total work reaching 46 µs in a 50 µs cycle.
An independent hardware watchdog covers a stalled control interrupt.

The DRV8301 uses latched overcurrent protection with a 60 mV MOSFET
voltage threshold. The corresponding current depends on the MOSFETs and
temperature. SimpleFOC limits the q current request. PWM can circulate
substantial winding current at low supply current, and braking can return
energy to the bus. The supply limit alone cannot protect the motor or
bridge. These checks do not measure winding temperature.

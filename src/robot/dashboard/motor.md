# Supervised XDrive bench control

Open `/motor` from the same robot site as the other tools, using a browser
at the bench. The server owns the paired USB port. The browser sends
commands to the same site and needs no USB access. Close the angle page
and other serial tools first. The [local updater](../xdrive.md) handles
installation separately. Older images cannot accept motor commands here.

On the server, run `mise run motor-key`. Enter the displayed code within
five minutes. Each connection consumes one code. The server opens the
paired CDC device exclusively and checks the firmware marker before
accepting any typed command. Keep the machine and browser session trusted.
The page never accepts arbitrary serial data or exposes DFU.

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

## Limits and feedback

Settings apply to one run and never write calibration. The current PI
gains are shared by d and q. Velocity PID and position P use rotor radians,
seconds and amps internally. The current setpoint is bounded to 300 mA,
each voltage axis to 0.48 V, output speed commands to 1 rpm and relative
position commands to ±6°. Duration is 100–5000 ms. Hard travel and speed
checks are 10° and 2.5 rpm. In torque mode the chosen speed limit also
trips the drive. Sampled limits cannot cap instantaneous switching peaks.

The controller uses a 20 kHz current loop and 1 kHz motion loop. The
browser receives roughly 50 samples per second. Current traces are
filtered and only valid while driving or stopping. The graph cannot
resolve switching peaks. Holding Run echoes fresh device timestamps.
The server waits up to 40 ms for the first run report so the browser
can echo it immediately while Run is held. A TIMEOUT means the device
timestamp expired, including time spent in transit and measuring offsets.
Polling alone cannot extend a run. The MCU cuts drive on stale commands
after 200 ms, on loss of USB DTR or on a protection fault. A separate
independent watchdog resets a stalled MCU. Normal stops retain active
zero-current regulation until feedback settles or a 30 ms deadline trips.

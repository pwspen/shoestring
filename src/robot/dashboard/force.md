# Force bench

Open **Force bench** at `/motor/force` from Motor control or the homepage.
Use a trusted network. Any user of the site can claim an available bench.
Connect server USB opens the [KB2040](../../../firmware/kb2040/bench.md)
on the service host exclusively and watches servo ID 1. Close the CLI first.
A page without a connection can still inspect saved calibration points.

## Motion

Support the mechanism, keep clear and have a physical cutoff in reach.
Hold Left to decrease encoder position or Right to increase it. The slider
sets the servo profile speed, 10–100 encoder ticks/s (about 0.9–8.8°/s).
The KB2040 keeps the position goal at most 40 ticks ahead so the servo
can move through its deadband. Actual speed depends on load and friction.
The encoder range does not account for mechanical stops.

Release or focus loss asks the servo to hold its measured position.
The board also requests a hold on USB loss or 250 ms without renewal.
A failed stop can leave the last goal active. Allow at least 3.5° extra
clearance plus mechanical overshoot. Torque remains enabled. Choose
**Release torque** before disconnecting if safe to do so. Check feedback
and cut power if release cannot be confirmed. There is no force cutoff.

Only one request can be in flight from the panel. Each step requires
a current session, matching sequence and recent fault-free servo reading.
The server closes the port after three seconds of inactivity. Freezing
the plot leaves the controls and live numerical readings active.

## Servo torque estimate

The middle trace uses the STS3215 internal load register, signed by direction
in percent of maximum. It is an estimate, independent of HX711 calibration.
All traces use the same conversion timestamps. Update the KB2040 firmware
if jogging is disabled and the torque trace is missing. A jog that makes
less than two ticks of forward progress in 1.5 seconds stops renewing.
Check for a jam or an endpoint before trying again.

## Calibration

1. Mount the load cell. Once unloaded readings settle, enter 0 g and save.
2. Hang a known weight at the intended load point. Wait for a full second
   of stable counts at 10 Hz, enter grams, then press Enter or Save point.
3. Repeat at several weights across the range. Remove mistakes in the table.
   Check the result with a weight you left out of the fit.

Each point stores median counts, grams and peak-to-peak noise over the last
ten valid samples. The graph plots grams against counts. A least-squares
line with a free intercept needs two distinct weights and a count span
greater than five times the largest noise range. Check that the points
follow the line before relying on the fit. The plot uses raw counts until
a scale exists, then converts grams to newtons at 9.80665 m/s².

The service saves the points and fit in `~/.kb2040-force.json` on the USB
host. CLI tare and calibration override the active scale. Editing points
refits the stored measurements. Remove old points if you change hardware.

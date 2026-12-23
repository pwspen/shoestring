# Force bench

Open **Force bench** at `/motor/force` from Motor control or the homepage.
Use a trusted network. Any user of the site can claim an available bench.
Connect server USB opens the [KB2040](../../../firmware/kb2040/bench.md)
on the service host exclusively and watches servo ID 1. Close the CLI first.
A page without a connection can still inspect saved calibration points.

## Motion

Support the mechanism, keep clear and have a physical cutoff in reach.
Hold Left to decrease encoder position or Right to increase it. The slider
selects 1–10 ticks per step. The panel sends up to ten steps per second
while held. The servo uses its existing 100 ticks/s setting for each
individual jog. Network delay, acceleration, deadband and load affect
actual speed. The encoder range does not account for mechanical stops.

Releasing, losing focus or leaving the page ends new requests. A pending
step can finish. The servo holds position, even after disconnect. Choose
**Release torque** before disconnecting if safe to do so. Check feedback
and cut power if release cannot be confirmed. There is no force cutoff.

Only one request can be in flight from the panel. Each step requires
a current session, matching sequence and recent fault-free servo reading.
The server closes the port after three seconds of inactivity. Freezing
the plot leaves the controls and live numerical readings active.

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

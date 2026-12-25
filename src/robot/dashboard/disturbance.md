# Disturbance split

In Velocity and Position the firmware reports the total disturbance.
It adds the model contribution back to the residual observer estimate
with the observer's lag. This keeps the total comparable across runs. Motor control and
Recent runs draw that estimate with the parts the recorded
[hardware](hardware.md) predicts for the same motion.

| Line | What it is |
| --- | --- |
| Estimate | The firmware's own number |
| Gravity | Weight on the shaft, from its angle |
| Upper link | Swing, weight and hinge damping of the free link, felt through the hinge |
| Friction | **Motor drag** and any fitted viscous or low-speed drag |
| Constant bias | Torque bias, hidden when zero |
| Unexplained | Estimate minus all of the above |

All three plots show torque in mN·m. Select **Current** to switch all three
to mA. Click a name to hide its line. RMS covers the time in view. In mA, each line
is the motor current that would cancel it. The tags on the right are the
current readings.

**Log** draws the size of each line on a fixed scale, 10¹ to 10⁵
in the selected unit. Anything smaller rests on the bottom line. The sign is lost
in the plot, so read it from the tag.

## Spectrum

The plot below the estimate shows the peak amplitude of each visible line
by frequency. The tags default to the frequency with the largest amplitude
across those lines. Hover to read a different frequency. The time window,
freeze, component buttons and units apply to both plots. **Log** extends
three decades lower here to show smaller peaks.

The spectrum uses the device times in view. It interpolates each continuous
stretch onto a uniform grid at the slowest average sample rate in view,
removes the mean, applies a Hann window and computes a one-sided FFT.
Stretches need at least eight samples. Gaps and separate runs split the
data into independent spectra whose powers are averaged by duration.

**Max Hz** sets the right edge of the spectrum on both the live and history
pages. It starts at 2.5 Hz. Clear it to show the full range. The peak,
hover readings and automatic amplitude scale use only frequencies in view.
If the first frequency is above the maximum, increase Max Hz or choose a
longer time window.

The upper limit is half the measured sample rate, about 25 Hz for 50 Hz reports.
Faster vibrations can appear as lower frequencies. A longer window helps
separate nearby frequencies but cannot raise this limit.

## Unexplained disturbance

The **RMS** line shows how much torque remains after subtracting the model.
The unit selector switches this chart between mN·m and equivalent mA.
The chart stays linear and includes small disturbances even when the
estimate is zero. Hiding a part does not change the calculation.

The tag shows the root mean square of the residual over the last 2 seconds
at the cursor or latest report. **Mean** is the signed average and **SD**
is the population standard deviation around that mean. A steady −4 mN·m
offset gives RMS 4, mean −4 and SD 0. Alternating equally between −4 and
+4 gives the same RMS, mean 0 and SD 4.

Each report counts equally. The window uses device time and starts fresh
at the first valid report after a gap, a missing split or a new run.
**In view** uses all valid reports on screen, even across separate runs.
It computes all three statistics directly from the residual samples.

## How the parts are computed

`disturbance.py` runs inside the 1 ms steps of `mechanism.py`, on the server.
The torques come from the [shared physics](../../../firmware/python/README.md).
Each is divided by the inertia the controller assumes, the shaft with
the upper link hanging free. It then passes the three equal poles of the
firmware observer, about 48 ms late at 10 Hz, so that lines compare at the
same instant. Runs recorded before the split get it when opened.

## Reading it

- Values you have not measured are guesses, and so is their part. Too much
  assumed friction appears as negative unexplained friction. The
  [fit workspace](fitting.md) estimates them from saved runs.
- Gravity needs the true angle. Without **Mark hanging**, a wrong zero gives
  a steady offset between Gravity and Unexplained.
- A stuck shaft shows no friction here, since only sliding friction is
  modeled. Whatever holds it then appears in Unexplained.
- The upper link has no sensor. Its part inherits the estimated swing.
- The other modes do not estimate a disturbance, so there is nothing to split.

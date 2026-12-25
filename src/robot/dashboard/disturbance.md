# Disturbance split

In Velocity and Position the firmware estimates one disturbance: every
acceleration that its motor current does not explain. Motor control and
Recent runs draw that estimate with the parts the recorded
[hardware](hardware.md) predicts for the same motion.

| Line | What it is |
| --- | --- |
| Estimate | The firmware's own number |
| Gravity | Weight on the shaft, from its angle |
| Upper link | Swing, weight and hinge damping of the free link, felt through the hinge |
| Friction | **Motor drag** against the direction of motion |
| Motor mismatch | Torque bias, and the gap between the installed N·m/A and inertia and the gain the run used. Hidden when there is none |
| Unexplained | Estimate minus all of the above |

Click a name to hide its line. RMS covers the time in view. In mA, each line
is the motor current that would cancel it. **Model explains** is the share of
the estimate's variation in view that the parts reproduce. A constant offset
does not lower it, so check the Unexplained RMS too.

## How the parts are computed

`disturbance.py` runs inside the 1 ms steps of `mechanism.py`, on the server.
Each torque is divided by the inertia the controller assumes, the shaft with
the upper link hanging free. It then passes the three equal poles of the
firmware observer, about 48 ms late at 10 Hz, so that lines compare at the
same instant. Runs recorded before the split get it when opened.

## Reading it

- Values you have not measured are guesses, and so is their part. Too much
  assumed friction appears as negative unexplained friction.
- Gravity needs the true angle. Without **Mark hanging**, a wrong zero gives
  a steady offset between Gravity and Unexplained.
- A stuck shaft shows no friction here, since only sliding friction is
  modeled. Whatever holds it then appears in Unexplained.
- The upper link has no sensor. Its part inherits the estimated swing.
- The other modes do not estimate a disturbance, so there is nothing to split.

# Turret motor control

The simulated arm runs position and velocity feedback at every physics step.
Feedback uses output-referred angles pan, lift and **fold minus half lift**.
The actual motor output angles are pan, twice lift and twice fold minus lift.
The elbow pinion turns relative to the moving upper arm. Map drive effort
back by the transpose so elbow effort also contributes minus half its value
at lift. The ideal drive assumes taut cables with no slip or lost motion.
The wrist and fingers use independent series springs.

## Damping from the model

`Inertia` projects the Newton bodies' kinetic energy into these three motor
coordinates. A unit speed of each drive gives a rate at each hinge.
Sum the contributions along each
body's tree path to get its linear and angular velocity Jacobians. Count
each body once and add reflected joint armatures. The wrist and fingers
are held at their current angles in this calculation. Newton includes a
configured payload in the thumb mass, centre and inertia. Playground objects
are external loads.

At roughly 10 ms intervals the controller recomputes the 3×3 mass matrix
M from the current pose. With equal motor stiffness K (the existing
`sim.KP`), each eigenvector of M is a mode. A mode with inertia m gets
damping 2ζ√(Km), with one damping ratio ζ = 1. Rotating those gains back
gives a symmetric damping matrix D. A change of length, weight or payload
therefore changes the gains when the simulation loads the new model.

## Following a moving goal

For measured motor angles q and limited targets r, the torque request is

    K (r − q) + D (ṙ − q̇) + M r̈ + gravity hold − spring assistance

The same center-of-mass Jacobians used for inertia give the gravity hold
torque by summing −Jᵀmg in motor coordinates every 10 ms. This follows
the three-finger pose, actuator bank and configured payload. Spring
assistance on the [split arm](../../../hardware/split.md#fixed-gravity-springs)
subtracts lift plus half the forearm assistance from lift demand and adds
forearm assistance to the positive-fold motor request. Standard parks the
crank guide and uses lift alone.
Gravity compensation stays active when motion samples expire.
See [balance](../../../hardware/balance.md#automatic-adjustment-in-the-simulator).

Only the derivative estimates are filtered. The position goal goes straight
to feedback. At each send, the controller rejects above-speed slopes, takes
the median of three slopes to ignore isolated steps and smooths velocity
with a 40 ms time constant. Acceleration comes from the change in smoothed
velocity. Intervals use simulation time. Duplicate timestamps or gaps of
100 ms reset the estimate, and a held sample expires after 100 ms.

Acceleration feedforward is bounded by each motor's continuous torque.
The complete request still passes through the usual peak and speed limits.
Damping targets the small-motion modes near a fixed pose. Wrist sag, changing inertia during
motion, contact, saturation and elastic wrist motion can all affect tracking.

## Available torque

The [turret motor curve](../../../hardware/arm.md#turret-motors) limits
driving torque by linear interpolation at the absolute motor speed. For
example, 90 rpm allows 20 N·m and 101 rpm allows 19 N·m. At 204 rpm and
above the motor can no longer drive in that direction. Braking still
allows 22 N·m. External forces can carry the motor past 204 rpm.

The same 204 rpm endpoint sets the command slope filter. The published
320 rpm maximum is reference data. Neither speed caps position steps.

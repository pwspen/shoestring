# Designing a wrist tool

The robot ends at the moving plate. It carries the universal joint, two
reader keep-outs, a 6 mm D-shaft hub, three Bowden seats and three pull-only
lines. A tool supplies its own return mechanism, guides beyond the outlets,
and any tool angle readers. The [jointed hand](fingers.md) and [rotor reference](tripod.md) use this face.
This is a trial interface. Keep the mounting and release hardware off orders.

![Mounting pattern and three cable outlets in mm](tool.svg)

## Start with the blank

Run `mise run wrist` and copy `build/wrist/blank.dxf` into a millimetre
sketch or run `blank.json` in an empty SolidCraft document. Both templates
stand alone. Preserve the five holes and the mating plane. Extend the outline
as needed. Use `receiver.glb` or `receiver.json` to inspect the bare wrist.
The drawing, CAD and Newton bodies share the same parameters.

Looking at the robot from the tool, +Y points right, +Z up and +X toward
you. DXF coordinates are (Y, Z). Set X = 0 at the tool face of the spacers,
32 mm forward of the joint centre. The 1 mm blank extends toward +X.

- Four Ø3.4 through holes at (±16, ±16) take ordinary M3 × 12 socket
  screws. From the head inward the stack is a 1 mm tool, a **loose plain
  spacer** (6 mm long, Ø6 outside, Ø3.2 bore), the 1.5 mm wrist plate and
  a standard 2.4 mm hex nut. This leaves 1.1 mm of thread beyond the nut.
  Use four equal-length stock spacers. No threaded inserts, swaging or
  tapping sheet edges. Recheck screw length if you change the stack.
- Install one M3 × 10 from the rear at (0, −16), with the nut tight
  against the front of the wrist plate. The exposed screw end keys the
  Ø3.2 hole in the tool. Clear its full 2.5 mm projection from the mating
  plane. The threads give coarse orientation only. Rely on clamp friction
  for shear and verify alignment, slip and hole wear over repeated swaps.
- Keep the area behind the mating face clear. The central Ø25.4 thrust disk
  and three M3 screw heads end 1.5 mm behind the tool face.
- Reserve R10.5 mm around each of the three wrist stopper centres at
  (0, 40) and (±34.64, −20) through X +5.8 mm. This allows the balls
  and knots to follow the wrist tendons. Check the actual tails too.
- Leave the upper edge accessible from +Z for optional power and CAN.
  The board allowance spans X −6 to −4, Y ±11 and Z 13.2 to 27.2 mm.
  Connector, harness bend, voltage, pinout and protocol remain open.

## Terminate the lines

The drawing, table below and 6.98 mm stroke describe the rotor reference.
Each printed stop is independently replaceable. Outlet coordinates
are relative to the tool face. Angles run clockwise from +X toward −Y,
in the plane at the specified Z. The last column is exposed straight cord
between the printed face and the R8 drum tangent.

| Bank | Digit | X, Y, Z (mm) | Angle | Span (mm) |
|---|---|---|---:|---:|
| 2 | Thumb | +0.9, +36.282, 0 | +67° | 25.43 |
| 6 | Index | +0.9, −36.282, 0 | −67° | 25.43 |
| 4 | Lower | +4.2, +4.060, −28 | +36° | 23.12 |

The [jointed hand](fingers.md) supplies its own three printed stops,
included in `hand.json`. They bolt to the same wrist holes. Change them
when switching tool families. Its R6 tangents run to the thumb groove
and nominal pair and splay transfer guides. The latter two are routing
targets. The downstream turns to the floating sheave and return tails
still need physical guides.

| Bank | Pull | X, Y, Z (mm) | Angle | Span (mm) |
|---|---|---|---:|---:|
| 2 | Thumb | +6.559, +36.861, −4.25 | +46.66° | 21.97 |
| 6 | Pair | +6.559, −36.861, 0 | −46.66° | 21.97 |
| 4 | Splay | +4.428, +4.062, −28 | +35.96° | 31.00 |

The curl leads allow 13 + 8.38 mm before the tangents. The lower
housing reaches a sampled minimum radius of 22.01 mm against a trial
22 mm limit. Measure bend and friction at the wrist extremes before use.

For a different pull direction, design a stop matching the two Ø2.4
through holes per foot in `profiles/anchor.dxf`. The pair centres (Y, Z)
are (+39.043, 0), (−39.043, 0) and (+5.823, −28) mm, with each hole
6 mm above or below its centre. The base seats at X = −6. Two M2 × 8
screws pass through the 2.8 mm base and the wrist plate into rear nuts.
The Ø3.4 socket is 3 mm deep with a Ø2.6 through bore. The shoulder
takes housing compression. Check seating during release and reversal.
Changing a closed stop requires unthreading the cord or removing the
terminal. Check the housing path and full [wrist envelope](wide-wrist.md) again for any new stop.

The Ø4 × 6 coupling centre is 13 mm along the tangent from the outlet
at full opening. The rotor tool takes up 6.98 mm to close. The swept envelope
extends from 3.02 to 16 mm along each lead. Allow room for the collar
to be removed with the fingers restrained closed.

The proposed release traps a Ø3 × 3 terminal on the Ø2 cord in a removable
split collar on the tool lead. CAD reserves the outer envelope. Latch,
crimp, service slack and access for fingers or pliers still need a prototype.
Prove retention under repeated pulls before powering the drives. Park unused
outputs clear of motion and disable their drives.

## Change tools with the rotor reference

1. Unload and support the hand at neutral wrist tilt. Isolate power, restrain
   the bank and return springs, hold the fingers closed and slacken all three
   tool lines. Leave the wrist lines connected.
2. Disconnect the harness. Lift the upper two collars toward +Z and
   withdraw the third toward −Z. Park each terminal 5 mm along the tangent
   from the outlet to its tip. There is no automatic retractor.
3. Hold the nuts with a thin 5.5 mm open-end wrench from above or below.
   On the lower +Y nut, approach from below at 45° outward to clear the
   housing. Turn the screws from the tool side. Leave the indexing screw,
   stop screws, central hub screws and all hand rib screws in place.
4. Hold the screws in the shoe and pull straight along +X. Catch the four
   loose spacers as the screws clear the plate. Work over a tray.
5. To mount, slip a spacer onto each screw and align the key. Start all
   four nuts before tightening diagonally. Check face seating, cable order,
   free return, reader zero and line travel before introducing preload.

The fit study checks the closed-hand collar paths with 0.5 mm extra radial
clearance, a Ø3 straight driver, an 8.8 mm wide rear wrench path and
25 withdrawal positions through 40 mm with screws, spacers and parked
leads. Check the actual tools, connector access, spacer handling and
tightening preload on a sample assembly.

## What the bank can tell you

Only the [actuator bank](bank.md) senses tension. In the ideal Bowden model
the housing keeps constant length as the wrist bends, so tilt alone takes
up no finger stroke. Housing compression, seat motion, line stretch and
friction can still change both the opening and the force at the tool.

During sliding closure a first estimate is
`T_tool ≈ T_bank × exp(−μθ)`, with cumulative bend θ in radians and
trial μ = 0.08. Reversal changes the friction direction. Static friction
makes a single reading ambiguous. For the hand, subtract the estimated
13.5 N equivalent return from tool tension, multiply by the 8 mm drum
radius and divide by the perpendicular contact lever arm for an ideal
single contact force. The three finger angle readers measure shaft rotation.
They cannot resolve TPU bend, contact location or load sharing.

Newton uses independent joint drives and estimates bank loads. The model
doesn't implement closed-loop grip force control. Calibrate opening,
closing and reversal with known loads at several wrist tilts before using
bank feedback for a tool. Budget drum travel for spring motion as well as
tool motion, then check slack and stops under load.

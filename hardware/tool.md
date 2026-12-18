# Designing a wrist tool

The robot ends at the moving plate. It carries the universal joint, two
wrist angle readers, structural ribs, three Bowden seats and three pull-only
lines. A tool supplies its own return mechanism, guides beyond the outlets,
and any tool angle readers. The [opposing hand](tripod.md) is one example.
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
37.8 mm forward of the joint centre. The 1 mm blank extends toward +X.

- Four Ø3.4 through holes at (±16, ±16) take ordinary M3 × 12 socket
  screws. From the head inward the stack is a 1 mm tool, a **loose plain
  spacer** (6 mm long, Ø6 outside, Ø3.2 bore), the 0.8 mm wrist plate and
  a standard 2.4 mm hex nut. This leaves 1.8 mm of thread beyond the nut.
  Use four equal-length stock spacers. No threaded inserts, swaging or
  tapping sheet edges. Recheck screw length if you change the stack.
- Install one M3 × 10 from the rear at (0, −16), with the nut tight
  against the front of the wrist plate. The exposed screw end keys the
  Ø3.2 hole in the tool. Clear its full 3.2 mm projection from the mating
  plane. The threads give coarse orientation only. Rely on clamp friction
  for shear and verify alignment, slip and hole wear over repeated swaps.
- Leave the upper edge accessible from +Z for optional power and CAN.
  The board allowance spans X −6 to −4, Y ±11 and Z 10.65 to 24.65 mm.
  Connector, harness bend, voltage, pinout and protocol remain open.

## Terminate the lines

| Bank | Seat centre (Y, Z) mm | First tool | Open coupling centre along lead (mm) |
|---|---|---|---:|
| 2 | +42.435, +24.5 | Thumb | 24 |
| 6 | −42.435, +24.5 | Index | 24 |
| 4 | 0, −49 | Lower finger | 22 |

Each Ø12 socket ends flush at X = 0. For routing, take the virtual swivel
point at X = −3 on its outer rim (radius 55). Measure the coupling centre
from that point along the straight run to the tool guide. The hand pulls
6.98 mm toward the socket to close. Keep the entire Ø4 × 6 release clear
of guide bends throughout the stroke. Recheck all departure angles and
the full tilt sweep for a new tool.

The proposed release traps a Ø3 × 3 terminal on the Ø2 cord in a removable
split collar on the tool lead. CAD reserves the outer envelope. Latch,
crimp, service slack and access for fingers or pliers still need a prototype.
Prove retention under repeated pulls before powering the drives. Park unused
outputs clear of motion and disable their drives.

## Change tools

1. Unload and support the hand at neutral wrist tilt. Isolate power, restrain
   the bank and return springs, hold the fingers closed and slacken all three
   tool lines. Leave the wrist lines connected.
2. Disconnect the tool harness and three collars. Secure each free end
   straight ahead, 25 mm from the socket face to the end of the terminal.
   This is a temporary setup position. There is no automatic retractor.
3. Hold each rear nut with a thin 5.5 mm open-end wrench from above or
   below. Turn the corresponding screw from the tool side. Remove the four
   nuts, leaving the lower indexing screw and all rib screws in place.
4. Hold the screws in the shoe and pull straight along +X. Catch the four
   loose spacers as the screws clear the plate. Work over a tray.
5. To mount, slip a spacer onto each screw and align the key. Start all
   four nuts before tightening diagonally. Check face seating, cable order,
   free return, reader zero and line travel before introducing preload.

The fit study checks a Ø3 straight driver, an 11 mm wide rear wrench path
and 25 withdrawal positions through 49 mm with screws, spacers and parked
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

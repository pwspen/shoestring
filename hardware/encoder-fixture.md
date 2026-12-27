# XDrive Mini encoder fixture · hand rotation only

Bench fixture for the 55 × 50 mm Mini on the driverless GIM8108-8.
Keep the stock magnet, AS5047, thermal pads, heatsink and six board fasteners.
Remove the four stationary brass posts and store them. The rails use four
M3 holes on the housing's Ø92 circle. The center stays open. This fixture
replaces no structural arm parts. Do not drive the motor with it installed.

Run `mise run xdrive-bracket` for `build/xdrive-bracket/fixture.zip`.
Each spacer folder has an independent native SolidCraft assembly script.
The reference cylinder represents the motor's rear face, tapped holes
and a swept boss. It omits the output, wires, spoke detail and post bases.
The right rail is +1 viewed from the component side with terminals up.
Use the catalog and regenerate when correcting board geometry. Changing a
board parameter in SolidCraft alone does not recalculate the printed pieces.

## Before printing

Measure the longest projection of any of the six screw ends or nuts below
the plate. It is estimated at 2.9 mm. Allow at least 0.5 mm above the
actual motor surface everywhere, including the wire exit and any remaining
post bases. Verify all four corner screw heads can carry soft pads centered
at ±24.5 × ±22 mm, with tops about 7.6 mm above the heatsink underside.
The pattern and head height are photo estimates. Do not drill the board.
The keepers have 7 mm tips. Aim each one over its head before tightening.

| Matched shoe thickness | Plate above housing | Screw tip clearance | Sensor to magnet | M3 engagement |
|---|---:|---:|---:|---:|
| 3.0 mm | 4.60 | 1.70 | 7.04 | 3.10 |
| 2.4 mm | 4.00 | 1.10 | 6.44 | 3.70 |
| 1.8 mm | 3.40 | 0.50 | 5.84 | 4.30 |

All distances in mm. Sensor gap is housing to plate plus the 3.50 mm
package setback minus the 1.06 mm magnet height. The magnet sits 0.44 mm
below the rotating boss. The gap is to the package face, not the die.
Actual flatness, runout and field are unverified. The stops allow 0.25 mm
per side. Bolt clearance and print shrinkage also affect centering.

## Assembly

1. Print `start.stl` once, as laid out in mm. It contains both rails,
   both 3.0 mm shoes and four keepers. The flat tops of the keepers sit
   on the bed. Trial PETG, 0.2 mm layers, four walls, solid fill, no supports.
   Remove any elephant foot and check the 3.4 mm holes. Use `adjust.stl`
   for the two thinner pairs. Measure the shoes and keep pairs together.
   Individual files duplicate these parts.
2. Disconnect USB and DC, discharge and isolate each motor phase separately.
   Secure the bare motor rear face up with no arm attached. Check the
   exposed housing has the four unobstructed M3 holes, 6 mm nominal depth,
   at X ±17.60, Y ±42.50. Keep the phase leads in the central opening.
3. Place one matched pair of shoes flat on the rim with the curved cuts
   inward. Lay the rails flat side down, fences up. Start with the thickest
   pair. The 1.6 mm shelves bear on the aluminum between fasteners.
   Lower the Mini into the fences with the encoder facing the motor.
   Verify it sits flat without touching any rotating part.
4. Fit four nonconductive soft pads about Ø5 mm on the keeper tips.
   Aim for 0.6 mm compressed thickness, adjusting to actual head height.
   Use four M3 × 20 socket screws with one Ø7 × 0.5 mm washer each.
   Pass through keeper heel, rail and shoe into the motor. Start all four
   loosely, center the sensor, then snug evenly. Verify thread depth first.
   The heels must seat flat, with very light pad contact only on the screw
   heads. Stop for any board bow, rocking or contact with components.
5. Rotate the output slowly by hand with power disconnected. Check the full
   rotor sweep and cable clearance. Stop for rubbing or loose parts.
   To change gap, remove all four keepers and exchange both shoes.
   Never stack shoes or use unmatched thicknesses.

## Magnetic check still required

The existing firmware polls the external MT6701 and deselects the onboard
AS5047. It cannot validate this setup. A separate read-only sensor test
must verify field diagnostics, errors and angle continuity through a full
rotor turn with motor drive disabled. Even 5.84 mm may be too far.
Do not infer FOC readiness from a plausible angle or from CAD clearance.

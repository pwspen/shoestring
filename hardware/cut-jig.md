# Tube length jig

Use the short gauge for the eleven tube clamp sleeves and the long one
for all six elbow sleeves. They share the force rods' 5/16 in OD
× 0.065 in wall 6061-T6 stock. Keep the clamp and M3 core bores as supplied.
Mark two long blanks for the M6 fork ties. Fixture them concentrically,
drill through to Ø6.2 mm before final facing and check for drift and burrs.
Only the [four rods](elbow.md#buying-and-assembly) get tapped.

| Part | Count | Gauge setting, rough (mm) | Finished length (mm) |
|---|---:|---:|---:|
| Clamp sleeve | 11 | 35.7 | 35.4 nominal, verify on offcut |
| Core sleeve | 4 | 54.3 | 54.0, match all six long sleeves |
| Fork tie sleeve | 2 | 54.3 | 54.0, drill Ø6.2 mm |
| Force rod | 4 | Measure separately | 468 nominal |

Net length is 2,585.4 mm. For example, buy three 2 ft lengths and one
3 ft length. From each short length allow one rod, one core sleeve and
two clamp sleeves (593.7 mm before rod finishing allowance). Use the
long length for the remaining rod, one core sleeve, both fork ties and
five clamp sleeves (809.4 mm before rod finishing allowance), plus trial
cuts. Check actual rod ends and cutting losses before dividing stock.

## Print and assemble

Check the cutter first. It must handle this diameter, alloy and wall,
with a flat stationary side facing the short offcut. Measure from that
face to the wheel's cutting plane along the tube. The gauges assume
3–15 mm and need room for the 18 mm wide channel to sit flush without
touching the rollers. The cutter stays in your hand.

Run `uv run main cad` and slice `build/prints/cut_jig.stl` in mm at
100% scale. Both cradles and both round pads are oriented for the bed.
PETG, 0.2 mm layers and four walls are starting estimates. Keep support
out of the nut slots and pilots. The separate `build/cut_jig.json` is
the same geometry as a SolidCraft script for an empty document.

For each gauge use one fully threaded M3 × 30 socket screw and two
ordinary M3 hex nuts (5.5 mm across flats, 2.4 mm thick).

1. Drop a nut point down into the top slot. Put the other nut on the
   screw as a locknut. Thread the screw from behind the gauge through
   the captured nut. Clear the Ø3.4 mm passage if needed.
2. Fit the pad's blind Ø2.5 mm pilot to the tip. Form the thread gently
   or use an M3 bottoming tap. Engage about 4 mm without breaking through
   the flat contact face. Check that the pad rotates freely with the screw
   and covers the tube rim. Keep the pad attached when adjusting.
3. Set the distance from the open end to the pad to **rough length minus
   wheel offset**. For a 10 mm offset, start at 25.7 and 44.3 mm. Hold
   the screw still and lock the rear nut against the gauge.

## Calibrate and cut

Seat a square, deburred stock end against the pad. Hold the open end flush
to the cutter cheek. Bring the wheel down just enough to mark the tube.
Lift the gauge away before rotating the cutter or tube. Finish with light
passes following the cutter instructions. A wheel cutter can roll a lip
into the bore and flare the OD.

Deburr both ends, measure at several points with calipers and correct the
stop on scrap. A clockwise turn viewed from the screw head shortens the
cut by 0.5 mm. For a cut 0.10 mm long, advance one fifth turn and relock.
Check repeated cuts before batching. Square and finish each sleeve on
a flat abrasive surface. Verify the [tube fit](arm.md#tube-clamp-fit) and
[core clearance](elbow.md#axle-and-core) after finishing. The printed
stop sets rough length only. Its fit to a real cutter remains untested.

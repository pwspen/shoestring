# GIM8108-8 torque bench

Standalone low-load experiment for a 38.1 mm OD round tube. No drilling the tube.
The print has no verified torque or lifting rating. Keep suspended loads close to
a catch surface and out of reach of people.

Run `mise run bench` to regenerate `build/bench/gim8108.zip`. Open
`assembly.glb` to see the arrangement with a shortened tube, simplified motor
and fasteners omitted. The teal clamp goes on the output, the orange one carries
the cord. Run `fixture.json` in an empty SolidCraft document to rebuild the
five solids side by side. Use the individual STLs for slicing.

## Buy and print

Use fully threaded M3 socket heads, 5.5 mm head diameter, 3 mm head height.
All lengths below are measured under the head. Use one 7 mm OD × 0.5 mm flat
washer under each head. The trapped nuts go straight into the printed hexes.

| Joint | Screws | Nuts | Nominal fit |
|---|---|---|---|
| Rear housing to stand | 8 × M3×16 | motor threads | 11 mm plate, 4.5 mm engagement in 6 mm holes |
| Saddle to output | 6 × M3×12 | motor threads | 7.5 mm seat, 4 mm engagement in 5 mm holes |
| Cap to saddle | 4 × M3×40 | 4 | 1.6 mm past nut |
| Tie eye to tie base | 2 × M3×20 | 2 | 1.1 mm past nut |

Total 20 washers and six ordinary M3 hex nuts (5.5 across flats × 2.4 mm).
Also get a long straight 2.5 mm hex key, soft cord, and two sturdy bench clamps.
For a bolted base instead, the four Ø3.4 holes on a 138 × 38 mm rectangle
accept M3 through-bolts with washers on both sides and nuts. Choose length
for the 12 mm foot plus your bench, hardware and two exposed threads.

Print **one of each STL**, mm, 100% scale, as supplied. Try PETG, 0.2 mm
layers, six perimeters, six solid top and bottom layers, 40–50% infill.
These are starting settings. Inspect the sliced layers before printing.

- Start with `tie-base` and `tie-eye`. Both are 18 mm tall on the bed,
  below the 19.05 mm half-diameter limit. Try them on the actual tube first.
- `saddle` and `cap` stand 100 mm tall on their ends. Use a brim for stability.
  Printing along the tube keeps the clamp arcs and eye continuous in each layer.
  Support the overhanging motor pad locally as needed. Keep supports removable
  in the horizontal bores and nut pockets.
- `stand` prints motor face down with the gussets up. Keep this face flat.
- Remove brim, support and high spots. Check the Ø3.4 screw holes and flat
  washer seats. Smooth both bevels of the single Ø8 cord hole until snag-free.
  Reject cracked, warped or poorly bonded parts.

## Fit and assembly

1. Disconnect power. Check your motor against the SteadyWin GIM8108-8
   July 2025 mounting drawing and rev 1.4 manual p. 5. Confirm the actual
   screw protrusions with washers installed and check usable thread depths.
   Stop if a screw bottoms, the face rocks or a connector is obstructed.
2. Place the stand at the bench edge with the shaft horizontal and the arm
   clearing the edge. Secure both foot wings. The shaft sits 80 mm above
   the bench. Check the entire intended arc, including the rear tube end.
   Pass wiring through the Ø78 opening and strain-relieve clear of motion.
   Bolt through the back into the eight rear M3 holes on the Ø92 circle.
3. Seat the four saddle nuts in the back before mounting. A dab of removable
   putty on the outer nut edges can hold them temporarily. Align the three
   smaller reliefs with the Ø4 pins on the Ø20.4 circle and the larger
   reliefs with the existing screw heads. Rotate by 60° if swapped. Leave
   the factory screws alone. Check that the raised pad seats flush and clears
   the centre and outer hardware. The pockets provide clearance, not a drive fit.
4. With the tube out, fit all six output screws and washers down through
   the saddle on the Ø25 circle. Start by hand, then snug evenly in opposing
   pairs. Check that heads sit below the tube seat and nothing rubs as you
   slowly turn the unpowered output. Do motor calibration and first unloaded
   commissioning **before fitting the lever**, with the sweep clear.
5. Power off again. Seat the tube across the full saddle, add the cap and
   tighten gradually in a cross pattern. The Ø38.2 bore has a nominal 1 mm
   split. Leave a visible even gap on both sides. Stop if the halves touch,
   the tube dents or the print yields. Mark the tube and both clamps to show slip.
6. Install the short clamp with its eye down, thread cord through the eye
   parallel to the tube, and centre a short loop under the eye. Keep the load
   vertical and centred. Support the tube before loosening or moving either clamp.

## First checks

With power disconnected and the lever supported, tug the cord lightly and
inspect the witness marks, nut traps and stand. Use independent padded
travel stops and a weight catch. Keep hands, cables and bystanders outside
the sweep. Provide an accessible drive cutoff and verify the XDrive's current
limit, low speed limit, watchdog and regenerative energy handling before
powered tests. A 24 V supply may be unable to absorb braking energy.

Start unloaded with the tube balanced about the shaft. Limit travel and
current conservatively. Tare the entire assembly at the test angle, including
the tie clamp and cord. Start with e.g. 50 g at 100 mm horizontal offset
(0.049 N·m additional torque). Added static torque in N·m is mass in kg ×
9.81 × horizontal distance in metres from shaft centre to the hanging line.
Measure the actual line, especially with the arm tilted. Inspect after each
reversal and dwell for slip, creep or heat. Stop on any change. Never use
the motor's stall rating as a test target for this fixture.

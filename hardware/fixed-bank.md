# Fixed servos and sliding return pulleys

**Comparison only. Hold fabrication.** The [installed bank](bank.md), its spring
search, the simulator and the order list are unchanged. Run `mise run bank-compare`
to write `build/fixed/compare.zip`. Run its `compare.json` in a new SolidCraft
design. The installed bank is on the left. Both plate faces are at Z = 0.
The file uses simple spring and line envelopes. The three GLBs show detailed
grooves, lines and schematic coils. The left bank stays at mid stroke while
the right shows example combinations of compression and payout. The grey
blocks on the servo ends reserve plug space. Dimensions are mm in CAD and
metres in GLB.

## Comparison at the installed pitches

| Bank only | Sliding servos | Fixed servos |
|---|---:|---:|
| Clearance diameter × axial allocation, mm | 167 × 135 | 159 × 127 |
| Estimated mass, g | 1043.1 | 861.6 |
| Modeled pieces | 137 | 99 |
| Centre aft of elbow, mm | 139.1 | 124.2 |
| Shoulder inertia at 90° lift and fold, kg·m² | 0.42376 | 0.34600 |
| Elbow inertia, kg·m² | 0.03125 | 0.02179 |
| Roll inertia, kg·m² | 0.002682 | 0.001866 |

At 60 N the new axle carries up to 120 N. The guide sees up to 3.66 N
sideways, down from 27.82 N at the motor slide. With 1 mm spring offset
and a friction coefficient of 0.15, the friction estimate reaches 2.25 N
of one-way tension error. Prioritize testing the plain key before adding
a rail. The two straps, printed bridge and magnet calibration still need
proof on one cartridge. The Ø34 gauge clears the full 586.6 mm bore.
Neighboring swept parts clear by 2.41 mm and the closest drum lip clears
the stationary saddle by 1.00 mm.

## Mechanical arrangement

Keep the same Ø95 × 5 through-cut plate, printed split tube clamp and band.
Leave the old rail holes vacant for this comparison. Each pair of M3 screws
now holds a printed tower with an integral servo shelf. Two strap loops
retain the case. They represent trial polymer bands at the print density.
Check the actual case, lock heads, cable bends, fastener access and shelf
stiffness. Straps, joints and print fits are provisional.

The spindle sits 51 mm from the bank axis. A 2 mm line runs from the
inboard drum tangent up to a Ø24 pitch pulley at radius 26.5 and returns
at radius 14.5 directly through the plate. A 7 mm square plunger between
the strands carries both fork ears. The spring seats directly under the
axle. A transverse Ø4 pin travels in two slots. Their ends limit both
directions, independent of the sensor. Assemble the cross pin under restraint
before installing the cartridge. Develop positive retention for both pins,
bearing location, and spring centering. Verify overtravel and impact loads.

Use the selector entry **S.310** at [Ashfield Springs](https://www.ashfield-springs.com/shop/compression-springs-11-20mm).
OD 15.9, wire 2.36, free 31.8, solid 18.8, approximately eight coils,
19.61 N/mm. The nominal 1 mm preload leaves 30.8 mm installed. At 10 mm
travel the spring is 20.8 mm long. Check the 11.18 mm ID around the square
key, spring bow, rate and free-length tolerances. Obtain permissible cyclic
load and life before loading. Clearance to solid gives no working rating.

## What the checks cover

`fit.md` reports added inertia at nominal mid travel using the same forearm
datum and mass allowances. The sensor boards count separately from their
chips. Part counts exclude line envelopes, connector space and spline
proxies. Wiring, adapters and missing hardware share the installed 150 g
allowance. The 1 mm bands omit locks. The plate, board and mount are present.
SolidCraft spreads the allowance over physical parts. Its exact cylinders
differ slightly from the polygonal mass model. The 167 × 135 baseline is
the installed clearance allocation. The trial spans clamp to pulley lip
and uses the same 2.5 mm radial allowance per side. Check leads separately.

The swept radius bounds all roll angles. The arm screens sample fold and
balance positions. Independent stations use swept solids at every relative
azimuth. Check same-station interference at both stops and halfway. At both
stroke ends check a modeled line in the relieved drum groove and against
the pulley flanges at both winding limits and midpoint on each drum size.
The 150 mm useful pull assumes no knot, dead wraps or installation reserve.
The pulley takes up nearly 2 mm per mm of travel. It doubles spring load
without doubling motor tension. Calibrate position with twice the slide
motion removed from winding pull.

`stroke.csv` samples the full usable groove walk at each stroke. Pitch,
stroke and signed walk are mm, fleet is degrees. With equal leg tensions,
ratio is axial spring force per unit tendon tension. Tension is ideal spring
force divided by ratio in N. Axial, side and resultant are pulley loads in N
under a separate 60 N line case. Bending is off-plane moment plus the assumed
spring eccentricity in N·mm. Drag is estimated one-way tension error in N.
The two guide reactions oppose the side load and overturning couple over
the engaged length. A couple across the key resists twist. Real contact
spacing can be smaller. At the stops, position cannot resolve further load.

## Before committing to a change

- Measure pin and guide play, alignment and tracking under unequal line
  loads. A 2.8 mm channel leaves only 0.4 mm per side. Guide translation,
  yaw and tolerances can consume that clearance. Test both winding
  directions, particularly as the line climbs off the drum.
- Check the nominal Ø5 axle in double shear and bending, the 625 bearing
  (catalog static rating 670 N), ear bearing stress, tower fasteners and
  the cantilevered shelf. The load table assumes a centred point load,
  excludes shocks and provides no allowable stress for the print.
- The moving Ø5 × 4 magnet faces a stationary Hall package on a bonded
  10 × 18 board at a nominal transverse centre distance of 8.3 mm. Try
  a two-axis Hall reading. With axial magnetization a single transverse
  component can reverse slope near the ends of travel. Measure monotonicity
  over ±5 mm with the steel spring, cross pin and powered servo present.
- On a restrained single station, compare slow pull and release with
  a load cell at multiple drum positions and orientations. Check creep,
  stiction and drag at low preload before increasing the load. No powered
  assembly or stock substitutions are approved by these geometry checks.

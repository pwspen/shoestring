# Fixed servos and sliding return pulleys

**Standard arm in CAD and simulation. Hold fabrication and ordering.**
Newton carries all six stations rigidly at mid stroke on the rolling forearm.
The [three-finger wrist](bank.md#six-line-wrist-and-hand) checks ideal tension
against half the spring force at each stop. The wrist and fingers still use
joint drives. Pulley motion, friction and Hall feedback are outside the simulation.

Run `mise run bank-compare` or `uv run main cad` to write `build/fixed/compare.zip`.
Run `bank.json` in a new SolidCraft design for the installed module alone.
In `compare.json` the sliding reference is on the left and the installed bank
on the right. Both plate faces are at Z = 0.
The file uses simple spring and line envelopes. The three GLBs show detailed
grooves, lines and schematic coils. The left bank stays at mid stroke while
the right shows example combinations of compression and payout. The grey
blocks on the servo ends reserve plug space. Dimensions are mm in CAD and
metres in GLB.

Run `sensing.json` in another new SolidCraft design for the alignment check.
The left section cuts the tower, moving plunger, red magnet, spring envelope
and board through the key centre. The dark Hall package stays whole. On the
right the board faces sensor-side out. This isolated view duplicates parts
for inspection. Use `compare.json` for the assembly and `ring.dxf` for the
mechanical PCB outline.

## Comparison at the installed pitches

| Bank only | Sliding servos | Fixed servos |
|---|---:|---:|
| Clearance diameter × axial allocation, mm | 167 × 135 | 159 × 127 |
| Estimated mass, g | 1043.1 | 863.3 |
| Modeled pieces | 137 | 100 |
| Centre aft of elbow, mm | 139.1 | 124.5 |
| Shoulder inertia at 90° lift and fold, kg·m² | 0.42376 | 0.34675 |
| Elbow inertia, kg·m² | 0.03125 | 0.02188 |
| Roll inertia, kg·m² | 0.002682 | 0.001868 |

At 60 N the new axle carries up to 120 N. The guide sees up to 3.66 N
sideways, down from 27.82 N at the motor slide. With 1 mm spring offset
and a friction coefficient of 0.15, the friction estimate reaches 2.28 N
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
axle. A radial Ø4 pin travels in two slots. Their ends limit both
directions, independent of the sensor. Install the stop pin under restraint
after the board and spring. Develop positive retention for both pins,
bearing location, and spring centering. Verify overtravel and impact loads.

Use the selector entry **S.310** at [Ashfield Springs](https://www.ashfield-springs.com/shop/compression-springs-11-20mm).
OD 15.9, wire 2.36, free 31.8, solid 18.8, approximately eight coils,
19.61 N/mm. The nominal 0.5 mm preload leaves 31.3 mm installed. At 10 mm
travel the spring is 21.3 mm long. Check the 11.18 mm ID around the square
key, spring bow, rate and free-length tolerances. Obtain permissible cyclic
load and life before loading. Clearance to solid gives no working rating.

## Ring and assembly sequence

1. Fit the six towers to the plate. Check coplanarity and centre distances.
   Lower the populated Ø72.6 × 1.6 board over the Ø16.3 printed spring seats
   with the six chips facing the plate. Each Ø17.1 window has 0.40 radial
   clearance. The Ø34.6 ID leaves only 0.65 of board between each opening
   and the bore. Keep loads off these narrow sections.
2. Fasten the board to the printed lugs with six M2 × 6 screws through
   Ø2.4 holes. The fit screen reserves a straight Ø5 driver and 4.4 mm
   thread engagement. Check pilot fit and avoid pulling the board into
   a warped guide. Each spring seat projects 0.5 above FR4 and extends
   only 0.20 radially beyond the nominal spring. Check coil growth, bow
   and local print deformation under sustained load.
3. Side-load the Ø5 × 4 axially magnetized disc into each plunger, align
   its axis with motion and bond it inside the key. Verify polarity,
   retention, remaining key section and clearance to the pin hole. Lower
   each spring and plunger through its window. Restrain the spring, align
   the pin at half stroke and push the Ø4 × 16 pin radially outward from
   the empty bore. Prove the fixture, pin retention and removal sequence.
4. Thread tendons last and repeat the bore check. Unload and restrain the
   spring before disassembly. Board removal requires withdrawing the
   plungers. Keep unverified parts off the purchase list.

The board check reserves two 0.18 wide tracks with 0.18 spacing per face
around the outer rim plus radial corridors toward each sensor. At the
closest window the copper would have 0.41 clearance and the outer track
has 0.30 to the board edge. Check the real package and die location, pads,
vias, return paths, decoupling, power drop, bus addressing, cable exit
and fabricator limits during electrical design. The DXF has no copper.

## Low-force sensitivity

The six-board reference used an 8.3 transverse distance and 1 mm preload
with alignment at 5 mm of motion. The shared board moves the Hall centre
to 9.95 from the key axis. With Z measured from the plate underside,
the die is at 44.9 and the relaxed magnet centre at 45.9. After 1 mm of
motion the two centres line up at about 14.7 N. The trial preload moves
the ideal lower threshold from 9.8 to 4.9 N. Verify each free length
and shim for preload. A half millimetre of stack error can lose all
preload. Check slack and return at the lightest intended tension.

`hall.csv` compares the reference, the ring at the original preload and
the ring at the reduced preload. The calculation integrates both end faces
of a uniformly magnetized disc at a point sensor, with relative permeability
one and two parallel tendon runs. Use the angle of the lateral and axial
field components. Angle sensitivity vanishes against either stop. The last
two columns normalize field strength and the field change perpendicular
to the field vector per newton by magnet remanence.

At 10 N, the trial improves angular slope from 1.10 to 1.75°/N. With the
same field noise the useful perpendicular signal increases more modestly,
from 179 to 195 ppm of remanence per newton. At 20 N that signal decreases
from 233 to 195 ppm/N despite the steeper angle. At 60 N angular slope
falls from 2.11 to 1.12°/N. These are ideal responses. Actual resolution
depends on noise, hysteresis, temperature, mechanical drag and steel nearby.

## What the checks cover

`fit.md` reports added inertia at nominal mid travel using the same forearm
datum and mass allowances. The annular board and its six Hall packages count
separately. Part counts exclude line envelopes, connector space and spline
proxies. Wiring, adapters and missing hardware share the installed 150 g
allowance. The 1 mm bands omit locks. The plate, board and mount are present.
SolidCraft spreads the allowance over physical parts. Its exact cylinders
differ slightly from the polygonal mass model. The 167 × 135 baseline is
the sliding bank clearance allocation. The fixed bank spans clamp to pulley lip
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
- Calibrate over the full stroke with the spring and cross pin installed,
  then repeat with all six magnets present and servos powered. The pin
  surface is only 2.9 mm from the magnet and the spring surrounds its
  path. Check distortion, saturation and angle reversals. Measure noise
  and drift near 5, 10 and 20 N and compare the loading and release curves.
- On a restrained single station, compare slow pull and release with
  a load cell at multiple drum positions and orientations. Check creep,
  stiction and drag at low preload before increasing the load. No powered
  assembly or stock substitutions are approved by these geometry checks.

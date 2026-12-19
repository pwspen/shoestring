# Standard forearm actuators

**Hold fabrication and ordering.** The six fixed servos, moving return
pulleys and common sensor board are part of the rolling forearm. Edit
`[bank]`, `[bank.guide]`, `[bank.cradle]` and `[bank.mount]` in `src/robot/arm/arm.toml`.
Run `uv run main cad` to generate the arm and check the installed guides.
Station 1 is on +Z. The plate underside is 90 mm behind the elbow and
defines Z = 0 in the local dimensions below. Positive local Z is aft.

Newton, the [benchmark](../BENCHMARK.md), the parts explorer and the
fit checks use the same mid-stroke components and inertia tensors.
Newton checks ideal wrist tension against half the spring load at each
stop. The [wrist study](wide-wrist.md) estimates spring travel and housing
friction. The plungers stay at mid travel for dynamics. Hall feedback
and guide friction are outside the joint controller. Disable the bank only
for a bare-arm calculation or a different wrist.

The installed hardware occupies Ø167 × 127 mm including radial reserve.
Its estimated 963 g includes 150 g for wiring and unfinished interfaces.
The centre is 123.4 mm aft of the elbow. At 90° lift and fold it adds
0.38672 kg·m² of shoulder inertia. The printed split clamp sits outside
the [roll tube](roll.md), leaving a Ø34 mm passage up to the
[forkless wrist cap](wide-wrist.md#assembly-concept).

## Inspect the guides

`build/arm.json` is the complete Standard arm. The grey blocks at the
centres of the rear faces reserve connector space. Under `build/forearm/`,
open `cartridge.json` to inspect a single station on the plate. Purple
cylinders show the tool approaches. Use
`sensing.json` in a fresh SolidCraft tab for a section through the
magnet at alignment and a view of the PCB underside. `build/sheet/HOLD_forearm_plate.dxf` and
`build/forearm/ring.dxf` show the flat plate and PCB outline. The STL files are
millimetre fit samples. The three structural prints per station are
`Saddle.stl` (socket and guide), `Servo_clamp.stl` (cap) and `Plunger.stl`
(moving rail with fork). The rotating idler and winder are separate.
Test case fit, guide play, print shrinkage, stiction and wear. Check `fit.md` for the
load estimates and installation gaps.

## Six-line wrist and hand

`uv run main cad` also writes `build/tripod.json` for a six-station bank.
Run `uv run main sim` with an [SO-101 leader](../src/robot/robots/leader.md).
Add `--no-leader` for an automatic sweep. The arm's
separate belt drive still provides forearm roll. Three lines tilt the
wrist about two axes and keep it taut. Three more close the fingers
independently against assumed opening springs. The thumb and index oppose directly, with a third
finger 28 mm below the index. The [tool interface](tool.md) keeps the
Bowden seats and reserved wrist sensor space on the arm during a change.

| Station | Line | Default pitch Ø |
|---|---|---:|
| 1, 3, 5 | Wrist A, B, C at 120° intervals | 20 mm |
| 2, 4, 6 | Thumb, middle, index respectively | 25 mm |

The [wrist study](wide-wrist.md) compares inertia across poses and checks
the routes from the bank outlets to the wrist and finger drums. Run
`mise run wrist` for the SolidCraft inspection script and GLB views.
The command envelope allows ±80° pitch or ±30° deviation, with less
travel when both axes move together. The three wrist lines take
up the tilt while the finger housings maintain their nominal length.
Each finger closes 50° (50° to 0°) with 6.98 mm of geometric pull at
an assumed 8 mm radius. Newton uses independent joint drives. Read
[the simulator signals](../src/robot/robots/leader.md) as estimates.

Deep fold checks, manufacturing BOM and benchmark still use the
two-finger claw. The old three servo boxes are absent from both arms.
Only the separate `--rear` comparison retains them.

## Mechanical arrangement

The Ø95 × 5 aluminium plate has a centre opening and eighteen M3 through
holes. Laser cut all custom metal profiles. Two M3 × 16 screws through
the collar and plate engage each guide. A third M3 × 35 bolt passes
down through the printed gusset and plate to a plain nut below. The
8.6 mm wide web rises 27 mm from the plate into the guide and slopes
down to the inner clamp boss. The socket floor bears directly on the
plate where they overlap.

The rectangular pocket measures 25.1 × 35.4 mm, 8.5 deep with 2 mm
walls and a 5 mm floor. Allow 0.20 per face for a close sliding fit.
The cap supplies the clamping force. The shaft-side wall clears the
drum lip by 1.1 mm with the assumed 3.3 mm horn spacing. The plug
reservation is 16 wide × 14 high, projecting 12 from the centre of the
face opposite the shaft. Measure the case, ears, horn stack and plugged
lead before printing a set. The servo model is a rectangular envelope.

The spindle sits 51 mm from the bank axis. A 2 mm line runs from the
inboard drum tangent up to a Ø24 pitch pulley at radius 26.5 and returns
at radius 14.5 directly through the plate. The fork ears, upper spring seat and rounded rectangular
key form one print. The key measures 7.4 radially and 7.8 along the
axle with R1 corners. The guide has two 4 mm bearing lands at Z 17–21
and 43.7–47.7. Nominal running clearance is 0.15 per face at each land
and 0.50 elsewhere. Both lands stay fully engaged throughout travel.
The key ends 1.5 above the plate at the compressed stop. Check the
thin walls at the foot screw pilots. Each pilot leaves 0.60 mm to the
entry relief before threading. Check for breakout and guide distortion
after driving the screws.

The Ø4 pin travels in radial slots between the lands. The pin centre
moves from Z 35 to 25. Clearance of 0.55 per side lets the flats resist
rotation. Both end stops are independent of the board. Develop positive
retention for the pin and axle and check impact loads before use.

At 60 N line tension, the axle sees up to 120 N and the lateral component
reaches 3.66 N. At an assumed friction coefficient of 0.15 and 1 mm spring
eccentricity the estimated one-way tension error reaches 2.76 N. The
shorter rubbing surfaces may reduce binding from warp. This calculation
does not predict lower dry friction from reduced contact area.

Use the selector entry **S.310** at [Ashfield Springs](https://www.ashfield-springs.com/shop/compression-springs-11-20mm).
OD 15.9, wire 2.36, free 31.8, solid 18.8, approximately eight coils,
19.61 N/mm. The nominal 0.5 mm preload leaves 31.3 mm installed. At 10 mm
travel the spring is 21.3 mm long. Check the 11.18 mm ID around the rounded
key, spring bow, rate and free-length tolerances. Obtain permissible cyclic
load and life before loading. Clearance to solid gives no working rating.

## Ring and assembly sequence

1. Slide plain M3 nuts into the two opposing slots in each holder
   before mounting. Each slot is 5.8 wide by 2.7 high. Hold the nuts
   in place until the screws engage. Fit each holder to the plate,
   tightening the through-bolt with a Ø6 driver and Ø9 nut socket.
   Check coplanarity and centre distances. Seat the servo from above
   before attaching the drum. Secure the 5 mm cap with two M3 × 50
   screws, tightening evenly. Check for case distortion, clamp flex,
   captive nut breakout, thread engagement and guide drag under preload.
   Install the plug from behind and check the wire bend through roll.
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
3. Before installing the pulley, insert the axially magnetized Ø5 × 4
   disc through the 6 mm gap between the ears. The Ø5.2 blind bore runs
   39.1 mm from the fork floor. Bond the disc at the bottom, checking
   seating depth, polarity and glue displacement. This keeps the sliding
   flats intact with a nominal 1.1 mm minimum wall. Fit the pulley, then lower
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
datum and mass allowances. SolidCraft distributes the wiring
allowance over physical parts by mass. Its cylinders differ slightly
from the polygonal mass model. The 2.5 mm radial allowance on each side
excludes unmodeled lead loops. Check leads separately.

For rod clearance, each body contributes its full swept radius from
its nearest axial position aft. The plug sets the largest radius,
starting 25.6 mm behind the plate underside. The sampled rod gap is
2.73 mm before tolerances, flex and wiring. Verify on the assembly.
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
the 26.7 mm centre spacing. A couple across a 5.4 mm flat resists twist.
Real contact spacing can be smaller. At the stops, position cannot resolve further load.

## Before fabrication

- Measure pin and guide play, alignment and tracking under unequal line
  loads. A 2.8 mm channel leaves only 0.4 mm per side. Guide translation,
  yaw and tolerances can consume that clearance. As a screening case,
  opposite clearances at the outer edges of the lands allow a tilt of
  roughly 0.30 / 30.7 radians. The unloaded axle could shift about
  0.63 mm sideways. Check the actual line angle and lip contact under
  load before committing to the print fit. Test both winding
  directions, particularly as the line climbs off the drum.
- Check the nominal Ø5 axle in double shear and bending, the 625 bearing
  (catalog static rating 670 N), ear bearing stress, tower fasteners and
  the socket and gusset under servo torque. The load table assumes a centred point load,
  excludes shocks and provides no allowable stress for the print.
- Calibrate over the full stroke with the spring and cross pin installed,
  then repeat with all six magnets present and servos powered. The pin
  surface is 6.9 mm from the magnet and the spring surrounds its
  path. Check distortion, saturation and angle reversals. Measure noise
  and drift near 5, 10 and 20 N and compare the loading and release curves.
- On a restrained single station, compare slow pull and release with
  a load cell at multiple drum positions and orientations. Check creep,
  stiction and drag at low preload before increasing the load. No powered
  assembly or stock substitutions are approved by these geometry checks.

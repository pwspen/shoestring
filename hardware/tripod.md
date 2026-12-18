# Aluminum wrist and removable opposing hand

**Fit study. Hold fabrication.** The six-line arm keeps the 523 mm wrist
station and 90 mm fingers. Its roll tube, clamp position, yoke and hand differ
from the two-finger reference. Never combine the two cut lists.

Run `mise run wrist` to regenerate the sweep and inspection files under
`build/wrist/`. Open `neutral.json` in a fresh SolidCraft document. The
[tool interface](tool.md) includes the standalone blank and bare receiver.
Compare `neutral.glb` and `tilted.glb` at 45° diagonal tilt. The inspection
models cut away the top of the last 80 mm of tube. Follow the gold runs
and purple housings in the GLBs. Use the study for inertia and mass.

`uv run main cad` generates the articulated `build/tripod.json` including the
tube and bank. Newton uses the same rigid parts, with flexible spans drawn
in [Rerun](../src/robot/robots/leader.md). The order BOM, deep fold check and
benchmark still describe the two-finger reference.

## Inertia first

Locked-axis contributions in kg m², no payload. Include the **entire changed
assembly** from the rolling tube through the tips, including clamp screws,
yoke and lines. Omit the unchanged bank, roll drive and upstream structure.
Take fold and roll at zero. Pitch and deviation act in sequence. Pinch is
zero opening, open is 50° on all three rotors, tilt is 30° pitch and 30°
deviation at zero opening.

| Pose and tool | Lift | Elbow | Roll | Pitch | Deviation |
|---|---:|---:|---:|---:|---:|
| Neutral receiver | .282441 | .054725 | .000231 | .000048 | .000045 |
| Pinch | .359170 | .076049 | .000263 | .000305 | .000298 |
| Open | .359063 | .075990 | .000280 | .000293 | .000303 |
| Tilted receiver | .282042 | .054557 | .000234 | .000046 | .000045 |
| Tilted pinch | .357802 | .075527 | .000332 | .000257 | .000298 |

Compared with the bolted hand at 247ca34, this routing adds about 0.7%
to lift, 0.5% to elbow and deviation, and 0.3–0.5% to pitch. Roll falls 1.5–1.9%.
Compared with the integrated aluminum finger design at b0bf7a4, lift rises
1.3–1.4% and elbow 1.7–1.8%. Roll falls 2.9–4.4%, pitch rises 1.8–6.9%
and deviation rises 0.7–2.4%. The largest relative cost is pitch with
the hand open. Compare new tools against the receiver at each axis.
The 61.8 g hand with loose hardware accounts for about 85% of neutral
pitch inertia and 22% of lift inertia in this grouping.

Use the Newton mass model, rotating each body's tensor and applying the
parallel-axis theorem about each axis it follows. Sheet centroids include
holes and windows. Their local tensors use bounding boxes. Small differences
are within uncertainty. Excluding tube, clamp and yoke, the package is
89.17 g bare or 150.95 g assembled. Allow 1 g per digit for springs and
terminations, 0.35 g per release and 2.5 g for electronics and wiring.
Split flexible housing mass between ends and lump releases at the guides.
Use fixed masses for the idlers and box inertias for small printed parts.
Newton uses ideal joint drives. It omits idler spin and housing elasticity.
Check hardware, print density and cable mass distribution on the bench.

## Joint choice

Keep two 5 × 16 × 5 mm 625s at pitch. The catalog estimates 5 g per bearing
and 670 N static capacity. Their contribution to lift is about .0112 kg m²
and to elbow .00282. They sit on the fixed side of pitch. Another pair
at deviation would add roughly .0112 to lift before subtracting displaced
material and would require wider bearing seats and a new sensor stack.
Six more at the fingers would add roughly .0375 to lift alone. Use plain
liners there. Check the thin aluminum deviation bores for fretting.

| Decision | Custom cross | Stock single Cardan coupling |
|---|---|---|
| Articulation | Sampled to 45° | Require clearance in every direction to at least 45° under load |
| Loads | Pitch bearings and double-sided rib support | Verify end thrust, pin retention and pullout on both shaft adapters |
| Sensing | Both rotating pin ends accessible | Need accessible cross pins or separate two-axis sensing |
| Play | Check reamed fits, preload and reversal | Measure lash and stiction with load reversed at full angle |
| Assembly | Two blind bores and one through bore in a 14 mm block | Replace cross and fork interfaces with two axial shaft mounts |

The two 625s, pitch pin, cross and stubs together are 25.72 g, roughly
.0287 kg m² at lift or .00724 at elbow. A stock unit including adapters
and any extra sensing hardware must beat those contributions for a saving
if the surrounding structure stays equal. For scale, a hypothetical
10 mm OD × 23 mm solid steel cylinder weighs 14.2 g, leaving about 11.5 g
for adapters at the joint centre. This is a packaging comparison only.
No specific vendor joint, load rating or price is verified. Nominal neutral
compression from three 24 N lines alone is 72 N. A shaft torque rating
doesn't establish end thrust capacity. Measure play with a 150 mm pointer.
One degree at the joint is already about 2.6 mm at the tip.

## Trial parts and assembly

The seven DXFs in `profiles/` are millimetre trial profiles. Check slot and
dowel coupons, minimum webs, edge finish and available gauges before cutting.

| File stem | Quantity | Aluminum thickness (mm) |
|---|---:|---:|
| fan_ear | 2 | 6.35 |
| guide, anchor | 1 each | 0.8 |
| wrist_rib, finger_rib, lower | 2 each | 1.5 |
| shoe | 1 | 1 |

The same M2 × 6 socket screw and ordinary 4 mm across-flats hex nut
clamp all twelve rib and ear joints. Drop the nut sideways into a laser-cut
T slot with flats parallel to the walls. Hold it centred while starting
the screw through the face. The nut bears on two shoulders 2.5 mm from
the end. The screw draws the sheet against the rib end. Short tabs locate
the ribs and stop short of the far face so the sheets can seat fully.

**Cut coupons first.** The 2.4 mm throat and 4.2 mm pocket are trial
dimensions, especially through 6.35 mm stock. Check kerf, taper, nut corner
clearance and the small ledges under the nut. Each ledge is only 0.8 mm
wide under a nominal 4 mm flat. Test for crushing and breakout, plate bow,
vibration loosening and reversal before specifying torque. The lengthened
ear windows leave 3 mm rails. Check ear stiffness and bearing alignment
under tendon load. The fit sweep assumes rigid plates.

The four STLs under `prints/` use millimetres. Try one cartridge
and three each of the sheave, fairlead and cup. Finish the contact surfaces
and gauge the small bores before putting cord through them.

1. Cut the through-tube to 504 mm. Check the bore against the cartridge
   pilot. Finish ream the ear seats from Ø15.8 to Ø16 for the 625s.
   Fit the sheaves and pins. Insert the cartridge and bring the ears in
   from the sides to trap its two tabs. Slide the guide over the bare
   bearing ends against the four shoulders. Fit two M2 screws per ear from
   the wrist side and three M3 tube clamp bolts. Check slip, ovality and
   cartridge rocking. Thread the six runs before closing the wrist.
2. Drill and ream the central block for the Ø5 through pin and two opposed
   Ø5 × 3 mm deep sockets. Confirm wall stock, engagement and press fits.
3. Seat both wrist ribs on the rear of the slotted anchor and tighten one
   M2 per rib from the front. Fit the M3 indexing screw and nut before
   adding the board. The metal ribs stay on the wrist for a tool change.
4. Fit cross and stubs between the ribs, then fit the pitch pin through
   the bearings and cross. Fit both wrist readers. Check magnet retention,
   steel interference with the field, runout and CAN flex clearance.
5. Fit the [inserts and terminations](#line-path-and-checks) with the
   hand off. Seat the hand ribs against the shoe. Tighten the six M2
   screws from behind, two per wide rib and one per lower rib. Insert the
   four M3 tool screws from the front before fitting rotors and guides.
6. Sandwich each drum between 1 mm PETG cheeks on a Ø4 × 18 steel pivot
   with two Ø3 polymer drive dowels. Pin each TPU finger between the
   cheeks using spacers and two Ø3 polymer pins 15 and 21 mm from the axis.
   Fit liners, spring returns, retainers and the three finger readers.
   All five readers use Ø6 × 2 diametric magnets and a trial 1.5 mm face
   gap to MT6701 boards. Check indexing, pin tear-out and spring retention.
7. Check the three housing seats and wrist keepers. Mount the
   [tool and connect the leads](tool.md#change-tools). Pull by hand first.
   Check for cuts, rubbing, slack, reversal and housing lift-out.

## Pinch and bending

The thumb and index close in the same plane. The third rotor sits 28 mm
below the index. At 50° the pair opens 149.32 mm at the tips. Vertical rods
of diameter 4, 10 and 20 mm centred 45 mm ahead of the shafts contact at
2.57°, 6.51° and 13.41° respectively. A 10 mm tall rod clears the lower
digit. A 60 mm rod contacts all three. These are rigid tangencies. Test pad
compliance, grip stability, slip and independent force sharing on hardware.

Each printed TPU beam is 4 mm wide. Its free depth tapers from 8 to 4 mm
over the 66 mm beyond the clevis. For a transverse tip load, integrate
`(L−x)² / (E I(x))` along that span with `I = width × depth³ / 12`.
At a trial solid-print modulus of 45 MPa, initial compliance is 20.41 mm/N,
about 2 mm at 0.1 N. Do not extrapolate to full grip. Measure large bends,
print orientation, creep, fatigue and recovery. Newton checks contact at
the unloaded shape and has no distributed flexure model.

## Line path and checks

The six [bank](bank.md) outlets run axially at radius 14.5 mm. The tube
ends 109 mm behind pitch. A printed cartridge registers in its Ø36.322 bore
on a 2 mm pilot with 0.1 mm radial clearance. The 3 mm flange bears against
the end. Two 3 × 5 mm tabs engage 5 mm into closed 3.2 × 5.2 mm windows
in the aluminum ears. Check tab shear, creep and pullout under reversal.

### Wrist lines 1, 3 and 5

Each cord rides a grooved Ø14 × 3.6 PETG sheave at R6 pitch. Its centre
is 12 mm ahead of the lip at radius 20.5 mm. The wheel turns the line
27.63° in a fixed plane, about 11.5 N axle reaction at equal 24 N tension.
Try a Ø2 × 7.2 steel pin, Ø2.2 running bore and two 1.6 mm cheeks. The
pin seats are nominal Ø2. Establish interference and axial retention on
coupons. Check starting friction, side rub and derailment when slack.

At radius 49 mm, fit a D-keyed fairlead from the wrist side with its Ø10
flange against the fixed plate. Fit a 1 mm section elastomer keeper behind
it. The Ø2.6 throat points 10° outwards. R5.5 rounded surfaces accommodate
the remaining inlet turn and changing departure in any plane. The rear
barrel is shorter to preserve wall thickness around the inclined bore.
Never run cord on a cut rim or an unfinished print.

On each moving spoke, thread the rear keeper and cup onto the cord before
tying a stopper. Pass cup and knot toward the tool through the Ø9.2 hole
at radius 38.5 mm. Pull enough slack to slide **only bare cord** along the
2.6 mm slot. Seat the Ø6.8 pilot in the outer Ø7 hole at radius 49 mm.
The Ø8.5 flange takes tension. Roll the keeper into the rear groove to
retain the cup when slack. The Ø6.4 × 3 pocket and Ø5.6 × 4.8 stopper
envelope are assumptions. Proof-test the actual cord and knot for creep,
slip, pull-through and cyclic chafe. Check the lip, keeper and slot edges.

Isolate the drives and unload the springs before threading. Leave tails
for adjustment. Start near mid travel, support the wrist at neutral and
take up slack slowly using the existing bank readings and wrist angles.
Set drum references and repeat after bedding in. Coarse lengths still
need enough travel both ways. The study assumes 24 N mean tension and
does not implement automatic take-up.

### Finger lines 2, 6 and 4

Seat each Ø3 housing 3 mm into its Ø3.2 cartridge stop. Allow 201 mm
**free** length plus insertion at each end. Each housing bypasses the
fixed plate and runs continuously to its moving swivel. Two tangent arcs
model the loop, launching axially at R27. The upper two feed the opposing
drums and the bottom one feeds the lower digit. Each tool lead turns on
its saddle to reach the R8 drum tangentially.

At 45° tilt the loop centrelines reach 110 mm from the forearm axis.
Check snagging, table clearance, folded reach and wiring. The arcs give
one feasible shape. Check housing lift-out, buckling, spring-back and the
22 mm trial minimum bend with actual sheath. The outlet swivel is a
mounting envelope. Check its internal bend and retention at up to 86.5°
turn. Use the [tool instructions](tool.md) for release and force estimates.

### Sweep results

| Tilt | Rigid gap (mm) | Moving line gap (mm) | Housing bend (mm) | Torque disk (N·m) |
|---|---:|---:|---:|---:|
| 40° | 3.311 | 1.569 | 27.00 | .600 |
| 45° | 1.810 | 1.374 | 27.00 | .497 |
| 46° | 1.510 | 1.333 | 27.00 | .476 |

Sample tilt and azimuth every 5°, with 1° azimuth steps at the 45° command
cone and a further ring at 46°. Fixed clearance including the inline release
stroke is 0.655 mm against a 0.5 mm target. Check matched contact regions
separately. At 45° the fixed exit and moving cup have nominal angular
margins of 6.03° and 3.91° using the rounded depth. At 46° the cup has
only 0.96° left. At 50° and azimuth 115° the solver fails to find a common
tangent and stops. Start bench sweeps at 40° or less. Check overshoot.

For a 0.25 N·m test disk, use the length Jacobian at the moving tangency,
a fixed tension sum and bank idler compliance of 4/k. Bound sliding losses
by exp(±μθ) with μ = .08 across the inlet and exit, neglecting wheel
friction. Use both housing arcs, swivel and saddle for each finger.
At 45° a trial 13.5 N return leaves 1.845 N bank tension margin and the
six channels retain at least 34.46 mm travel from the assumed setup.
Measure losses and hysteresis under load before trusting force estimates.

# Trio · unpowered three-axis fit prototype

For the installed arm use [Fork 02](#fork-02-for-the-printed-rotor) with printed rotor 01.

Run `mise run optimize-part` for the full 3D elbow study and use
`build/trio-rotor/trio.zip`. See the [part pipeline](../src/robot/arm/fea/volume.md).
The rotor pack moves the forearm tube 5 mm outboard. It uses two rounded
contact flats and internal knot seats. Print the matching pinion for
the measured Ø2.5 mm line. See [rotor geometry and contact](#rotating-elbow-volume-study)
for the changes from the tangent-tube build described below.

Run `mise run trio` from the repository root. The fit pack is
`build/trio/trio.zip`. Open assembly.glb for the 90° pose, extended.glb
for 0° and folded.glb for 180°. The models flat-contact.glb and
tube-contact.glb show the first nominal tendon contacts. The rotor pack
uses fold-contact.glb for the folded flat. The shaft is flush at 50 mm.
Open stock-shaft.glb for the upright pose with the 100 mm shaft.
These are metre-scale GLBs with named
meshes. STLs and the report use mm. Fasteners, cables, driver boards,
table clamps and knot tails are omitted. The spheres on the ends of
the cord represent Ø7 mm stopper envelopes. Sensor height in the view
is illustrative.

**Disconnect USB and motor power. Support both tubes independently.**
Keep the mechanism over padding and away from people. There are no rigid stops.
A strand can deflect, chafe or leave its groove. Approach the limits
slowly by hand with independent travel restraints. Never drive into
the line or rely on contact to carry a load. The plates, motor output bearings, shaft retention, knots
and clamps are unqualified for dynamic loads or overhead use. This pack
does not enable three-axis control. An encoder at the motor cannot detect
cord or collar slip. Do not reuse single-axis gains or safety limits.

## What to gather

- Three driverless GIM8108-8 units with output bosses, three XDrive Mini
  V1.0 boards and three SSI MT6701 modules. Verify the motor revision,
  cable exits, 35.2 housing length and 4.8 boss height against actual parts.
- Two square-ended 457.2 × Ø38.1 × 0.889 wall aluminum tubes. Deburr.
  Two strong table clamps for the opposite 16 mm base lands, rigid bench
  and independent restraints for the links. Verify clamp throat and turret
  clearance on the actual bench.
- Six M3×12 per output, eight M3×16 for pan, four M3×16 and four M3×40
  per shoulder housing. Totals 18, 16 and 8. One Ø7 × 0.5 washer under
  each head. Expected thread engagement 4 and 4.5 mm. Verify depth with
  the actual hardware first. Replace long screws with M3×16 if omitting
  bridges. Use socket heads throughout.
- Eight M4×25 socket screws, eight standard M4 hex nuts and sixteen
  Ø9 × 0.8 washers. Two pairs for each tube seat and one for each shaft
  clamp. The optimized rotor uses fourteen washers total, omitting both
  forearm nut washers. Keep the nuts accessible for inspection. No set screws on tubes.
- One Ø8 × 100 steel shaft (4138N79), two 608 bearings (5972K91),
  two 2 mm steel inner-ring spacers, Ø8.1 ID × Ø12 OD subject to actual
  inner race land and fine shims. Verify the shaft cannot walk in either
  split clamp. Start with the uncut shaft centered, projecting 25 mm each
  side. Guard exposed ends. Both options grip 13 mm on each cheek.
  Only after measuring the assembled stack consider a flush shaft,
  nominally 50 mm. Allow for end chamfers, shims and actual clamp width.
  A shorter shaft only removes the overhang.
- About 3 m of 2 mm UHMWPE. Approximately 2.075 m follows the nominal path
  between stopper centers before allowing for knots and handling tails.
- For each sensor, four M2 screws for stationary posts and four M2 screws
  and nuts for the PCB. Trial M2×8, verify post depth, PCB and hardware
  clearance first. Insulating backing and two tie straps per driver, plus
  strain relief ties. See the electrical section below.

## Print and assemble

Print base, turret, lift, support, drum and pinion once each. Print bridge
and encoder three times each. The latter is the existing taller 3.2 mm
step on the 31 mm stationary post square and 17 mm PCB square. Check the
chip gap and board fit before duplicating. See hardware/xdrive.md in the
repository for the alternate step, SSI wiring and initial checks.

Start with dry PETG, 0.2 mm layers, six walls and six top/bottom layers,
40% gyroid as a trial. For the optimized rotor use the selected settings
in report.md instead. Slice the actual STLs before committing. Use local
support under the base counterbore roofs, turret arches, cantilevered sockets,
flat webs, ears and the drum recesses. Keep the bearing seats, split
gaps, cable ports and tracks clean. Bridge the horizontal tube crowns
carefully. Print the collar end of a sliced part first as a fit coupon.
Check for separation at the ear roots and around the drum socket where
loads can peel layers. Print both wheels with axes vertical. The drum is
about 146 × 177 mm for the offset rotor. Centered on an A1 mini this
leaves about 1.7 mm per end before brim, supports and printer exclusions.
Use the per-part margins in report.md. Check the sliced footprint on the
180 mm square bed without rotating or tilting the parts to gain space.
Stop if the slicer clips a part. Check dimensions after cooling.

1. Mount the encoder on the rear posts first. Feed the wires sideways
   through the plate channel with strain relief. Check that the motor seats
   flat without loading the carrier. Use the eight recessed holes from
   below. Check the heads with a straightedge before clamping the plate.
   Bolt the turret to pan before fitting shoulder motors. Keep the swing
   over a clear bench edge.
2. With the lift hub and axle support loose, bottom the upper tube in
   both. At the fork, check through the Ø32 opening that the tube end
   sits evenly on the annular shoulder. The fork screws now run parallel
   to the axle. For [Fork 02](#fork-02-for-the-printed-rotor) rest the lift
   and socket flats on one plane and check the installed 430.2 mm spacing.
   Only the original bench pack uses the outer jaw on a 9 mm riser
   and 598.2 mm between axes. Check that the axes are parallel.
   Tighten in small alternating steps. Leave a visible slit. Stop for
   ovalization, cracking, rocking or gap closure. Mark tube and collar
   across every joint.
3. Fit the lift hub and pinion to their motors outside the U. Both output
   screw patterns have recessed tool access. Lower the units separately
   into the turret from above, supporting the upper tube horizontally.
   Fit the rear hardware. Check wires and the nominal 5 mm axial gap between the
   back of the pinion and the lift web through a hand revolution.
4. Press the two 608 bearings into the drum hub from opposite sides,
   loading the outer rings. With the races flush, hold the hub in the
   fork with a spacer against each inner ring. Insert from the open end
   with the socket pointing away from the upper link. The web is midway between bearings. Slide in the shaft by
   hand. The stack is 13 mm cheek, 2 mm spacer, 20 mm hub, 2 mm spacer,
   13 mm cheek. Adjust shims for minimal play without preload or rubbing.
   Pinch the shaft at both ends. Mark it for migration. Check bearing
   motion and fork alignment. Bottom the forearm against the seat.
   Install the two M4 pinch screws across the rounded outer spine
   with washers seated flat under the heads. On the optimized rotor,
   check nut-coupon.stl in the supplied orientation first. Slide
   plain 7 mm AF × 3.2 mm M4 nuts from the free edge toward
   the forearm tube through the 7.3 × 3.6 mm slots. Push each nut to
   its hex stop before inserting screws from −Z. Check for bridge sag
   and clear loose filament from the slots. Verify thread engagement.
   On the tangent rotor use washers under the nuts too. Tighten alternately.
   Check the split stays open and mark the tube for slip.
5. View from the elbow motor side with the upper tube pointing right and
   forearm at 60.5° from straight. Use the matched centered-drive lift hub, support,
   pinion and drum. The two legs straddle the tracks. Pass the cord
   between them where the rim runs under the socket. Do not mix sets. Use midpoint.glb for reeving.
   The assembly view is at 90°.
   With the line slack, tie and dress a stopper outside the wheel.
   Lay the upper strand into the open groove and drop the knot into
   its half-round seat against the raised shoulder. Keep the tail
   clear of the other strand and the fork. Leave the full required
   tail length and check clearance by hand through the entire fold.
   Wrap to the upper tangent, cross to the pinion and wind 2.485 turns
   around its far side, advancing toward the lift motor. Return along
   the lower span to the other groove and repeat at the opposite saddle.
   Each drum strand covers 179.13° at neutral. Start just taut by hand.
   There is no automatic take-up. Check the throat edges for abrasion.
   Reject lifting knots, track jumps or slack and replace damaged cord.
   The simulated 40 N per strand is a load case only.
6. Support the forearm and rotate slowly through the sweep with the
   pinion free. Keep fingers clear of all nip points. Recheck all witness
   marks, retention and gap at both ends. Measure actual slip torque and
   axial pullout on a restrained spare socket, including warm creep and
   repeated loading. Redesign for positive retention if any joint moves.
   Establish independent limits, restraints and a verified load envelope
   before any separate powered commissioning.

## Slip study

15 N m refers to the pinion shaft, about 30 N m at the elbow ideally.
The repository lists a 22 N m peak and 7.5 N m continuous in the vendor
48 V motor column. The available torque on the actual supply and XDrive
has not been established. Treat the slip estimate as a sizing calculation.
A slipping cord loses position registration and can drop the link.

The capstan reference in arm.toml assumes 400 N mean span tension and
μ = 0.10 for a different, metal drive. **Do not apply 400 N or attempt
a 15 N m slip test on these prints.** For fixed total span tension 2T,
pitch radius r in metres, turns N and helix angle α, the tension ratio
at incipient sliding is exp(2πμN cos α). Shaft torque is
`2 T r cos α tanh(π μ N cos α)`. The calculation assumes uniform friction,
constant total tension and line contact without wedging or local slack.

The search ranks 0–8 complete turns plus the tangent arc across seven
2:1 wheel pairs by absolute error to 15 N m, filtering by edge reserve.
The selected 57.5/115 mm pair has 2.4847 turns. Predicted onset varies
from 8.55 to 18.96 N m as μ varies from 0.05 to 0.15 at 400 N mean.
At the separate 40 N bench case the nominal estimate is 1.50 N m.
At this radius, even the friction-independent lower bound on mean tension
for 15 N m exceeds 260 N. Actual winding pressure, pretension drift,
braid finish and wear matter. There is no automatic tension control.

Before relying on traction, independently qualify the shaft, bearings,
motor radial loads, anchors, rope and fork. Characterize a guarded, low-load
sample separately with weights supported, both span tensions measured
and witness marks on line and pinion. Compare both directions over repeated
cycles, temperatures and settling. Fit effective friction from the measured
tension ratio. Maintain independent torque limits and fall restraints.

## Geometry and stress evidence

The two motor outputs share the lift axis. In the upper-link frame
the elbow rotates half as far as the pinion. Relative motor rotation is
elbow motor angle minus lift angle after resolving the opposing shaft
signs and zero offsets. The external tangents incline by ±2.75°.
The motor output faces lie at Z = −28.5 mm (lift) and +28.5 mm
(elbow). The pan axis and both tube centerlines share their halfway
plane at Z = 0. The upper tube runs directly through the lift and
elbow axes. Its socket centers are at Y = 0. In the tangent build the forearm socket
is centered 78.05 mm below the axle when straight. The extended
Ø38.1 tube surface is tangent to the Ø118 running surface. The tube
starts 40 mm out along the tangent, down from 60 mm. The center of
the cut end moves from 98.45 to 87.70 mm from the axle. The two broad webs join the
socket to the rim. The upper cheek of the forearm clamp has a
longitudinal relief for the crossing line. There are no stop blocks.

In the tangent build at −62° the rounded rear face lies against the lower span. At about
182.89° the distal tube edge meets the upper span. Inspect, deburr
and smooth the tube end before hand fitting. Keep the cord off burrs
and do not drag the line across the edge. These are geometric estimates
for a taut strand. Keep powered motion disabled throughout this 244.89° fit study.
Both wheel tracks and knot positions are phased around 60.5°. Use
the matching pinion, drum and fork from one pack. The changed axle
spacing affects the tangencies, groove phase and required line length.
The shorter seat trades 25° of overextension for a shorter load path.

The pinion winding, drum web, paired bearings, spacers, fork and shaft
are centered at Z = 0. The tangent build’s two legs bridge over the rim at
|Z| = 8–20 mm. Their inner faces leave a 16 mm channel for both
tracks. The rim and hub extend from −10 to +10 mm. The two 7 mm
bearings leave 6 mm between their seats. The stationary fork has paired, mirrored ribs.
Cheek inner faces at ±12 mm give a 24 mm opening and 2 mm nominal
running gaps. The flush shaft ends at ±25 mm. Center the uncut shaft
at Z = 0 for equal overhang. The split tube socket uses two through bolts
across Z. On the tangent build seat washers in both recessed lands.

The following groove and stopper dimensions apply only to the original
tangent build with Ø2 mm line. For the 2.5 mm measured cord use the
[rotating elbow pack](#rotating-elbow-volume-study).

The 2.6 and 5.2 mm leads keep both ends of each free span at the
same Z throughout travel. The strands are 6.460 mm apart at tangency.
Their midpoint moves from −1.77 to +1.77 mm. Each span departs about
0.82° from the local helix. Both grooves have R1.1 floors, 2.2 mm
width at pitch and 2.6 mm depth. The walls flare over the outer
1.5 mm to 2.35 mm at the pinion and 2.56 mm at the drum.

The exit screen samples the axial extent of a round tangent cord
at successive radii and angles against the ideal helical walls.
The minimum nominal gaps are only 0.041 and 0.043 mm respectively.
The pinion crest between turns narrows to 0.25 mm. Inspect sliced
ribs and try pinion-coupon.stl and drum-coupon.stl with the actual
line before printing the set. These narrow sections preserve the
wheel print orientation. Use a brim and check the grooves away
from the cut edges. They test the profile only. Verify tracking on
the assembled wheels by hand.
Reject fused or missing turns, sharp edges, rubbing or binding.
Clear support material from between the legs.
Print anchor-coupon.stl to check one complete termination. The two
Ø7 mm trial knot centers are 180° apart in projection on the drum.
Each shoulder is one knot radius before its center along the tangent.
Over the first 18° past the furthest moving tangency, the helix
gradually becomes a circular groove at |Z| = 5.13 mm. From there the
line stays in that plane and continues straight off the pitch circle
into the knot. The Ø8 mm saddle is open along its outer half. The
knot projects about 2.11 mm beyond the normal rim surface.
The CAD checks 26 mm of straight insertion travel with the forearm
at 60.5°. The sweep encloses the exposed knots and checks both against
both free spans. It excludes fingers, actual knot shapes and tails.

The seats rely on tension. A slack line can lift out. Reject any
sliding, lifting, tail interference or fraying. Test real UHMWPE and
the selected knot on a restrained coupon before assembly. Use an
independent restraint and keep the arm unpowered.

The 3 mm trial margin applies to the moving cord at the rim edges.
Each drum strand needs 301.77° at maximum wrap and retains 56.77° at
minimum wrap. Beyond the extreme tangencies the cuts continue another
27.44° on the pinion and 18.73° on the drum so the cord can leave the
recess. See sweep.csv and report.md for the 1° samples.

The sweep measures the two round free spans against socket and support
solids and solid tube envelopes. It checks moving link clearance against
the fixed link and shoulder envelope. A conservative full cylinder encloses
the drum, shoulders and exposed knots at the axle support. Distances saturate at 10 mm.
The sweep includes Ø10 × 32 mm envelopes around the shaft and both
elbow tube clamps. See the pack report for minimum modeled gaps. Tool checks
use Ø8 at motor screws and Ø11 at jaws before reeving.

The lift axis is 76 mm above the pan output. The 13 mm floor leaves
14.5 mm under the motor housings. Continuous 10 mm inside radii and
21 mm outside radii blend into the cheeks, with 2 mm edge rounds.
The floor narrows to 55 mm across the pan boss. Route each motor lead
sideways between bridge posts. The trial Ø10 channel does not establish
the bend radius or fit of the physical connector.

See lift.csv for the local turret sweep at 1° steps with both spans
at −62°, 60.5° and 183° elbow track angles. Zero lift points horizontally. The
lower strand has 4.09 mm gap at −35° and first intersects the floor at
the −39° sample. The local screen checks at least 2 mm of clearance from −35° to +90°.
This cannot establish a commanded range.
Check the actual table edge, distal link, payload, clamp jaws and cables
first. Neither sweep accounts for sag, tolerances, deflection, complete
tool handles or moving wire loops.

The repository quadratic tetrahedral solver compares isolated solids.
These use estimated isotropic E 1600 MPa and Poisson ratio 0.38, 9 and
5 mm target meshes. See stress.json for loads, reactions and residuals.
The 55 × 14 mm long/deep lift coupon tapers from 56 mm at a fixed root
to the indicated width. Apply 80 N compression, 10 N downward gravity
proxy and 2 N m clockwise end couple. A 36 mm end saves about 18% of
coupon volume versus straight sides while keeping peak stress near half
that of a 24 mm end. It omits holes, pad rounds and socket load transfer.

The turret study uses the tangent cheek outline, 78 mm opening and
eight mounting bores. Clamp the model at floor height and distribute
80 N forward, 10 N down and 2 N m clockwise over the bores. The 64 mm
foot moves 0.305 mm on the fine mesh compared with 0.375 mm for a
52 mm foot. The model excludes the bend, edge rounds, and pan joint.

## Shoulder volume study

Run `mise run optimize-shoulder` for the tangent-drive study. Inspect
`build/trio.shoulder/shoulder.glb`, the two print-oriented STLs,
`summary.json`, `lift.csv` and each part's `comparison.json`. Index zero
means keep the reference. This pack leaves the default assembly unchanged.
**HOLD fabrication and powered use.**

The lift can grow around the boss and tube end. Keep the boss face, seating
depth and split clamp, leaving its jaws free to flex. Clear the tube,
pinch tools, screw and pin patterns, motor housing, descending pinion
unit and both free strands. The turret keeps the pan interface and 11 mm
grip under each rear bolt. Clear the motor insertion paths, rear hardware,
encoder access, Ø10 trial leads, pan housing, tools and moving assembly.
The hulls around the chosen lift and the strands conservatively fill
concavities. Sweep them in 5° intervals with padding and check the finished
solids independently at 1° from −35° to +90° at three winding positions.
The bed trims excess width about each candidate's own midpoint before
remeshing. A result touching a computational boundary is rejected.
The old cheek, arch, floor and web profiles are free to change.

Use 5 mm lift and 7.1 mm turret design cells. The turret starts denser
in the reference solid. Reconstruct connected paths to each bolt by
raising density along the least-cost routes through face-adjacent cells.
High density costs less. Reapply CAD cutouts and reject detached lands.
The output bolt patches are fixed. Apply 80 N compression and 10 N down
through the tube bore with ±2 N m about the lift axis at the tube seat.
Test the turret one housing at a time with 80 N forward, 10 N down and
±2 N m referred to its motor output. Preserve net force and moment on each
mesh. These are screening loads. They omit fastener compliance, preload,
simultaneous motor reactions, shock and creep.

Compare printed PETG to six walls and 40% gyroid using the elbow material
model. Require lower estimated mass and no increase in work, maximum
displacement or peak von Mises stress in any paired case on either grid.
Each row gives the worst case per metric, coarse then fine.

| Part | g | Grid mm | Work N mm | Motion mm | Peak MPa |
|---|---:|---|---|---|---|
| Lift reference | 113.5 | 3.1 / 2.7 | 22.0 / 27.7 | 0.876 / 1.197 | 2.49 / 3.13 |
| Lift 8.5% editable volume target | 99.1 | 3.1 / 2.7 | 18.3 / 20.1 | 0.794 / 0.926 | 2.41 / 2.57 |
| Turret reference | 206.0 | 4.2 / 3.6 | 859 / 517 | 11.05 / 6.59 | 7.25 / 6.82 |

The lift uses five walls and 20% gyroid. Its solid volume grew from 130.2
to 141.6 cm³. With those lighter settings the old shape weighs 88.5 g
but deflects up to 1.64 mm on the fine grid. With the reference settings
the new shape weighs 126.3 g. The mass saving depends on both changes.
Both lighter turret geometries failed the structural comparison. Keep
the original U. Mesh sensitivity is large, especially for the turret.
These results do not establish absolute stiffness or a load rating.

The selected pair has 3.94 mm minimum local turret clearance. Allow for
only 1.98 mm nominal lift-to-pinion clearance and 1.93 mm to the sampled
free strands. The standard build's 5 mm axial gap does not apply here.
Inspect support removal, real wire loops, line sag and tolerances before
drawing conclusions about fit. The local check excludes the distal assembly,
bench and payload.

## Stationary elbow fork

### Fork 02 for the printed rotor

[Bed-oriented STL](../src/robot/arm/fork02.stl) · millimetres · **unpowered
fit trial only**. This is the same fork used by the editable assembly
and the single-file preview. The printed rotor, Ø8 shaft, bearing stack,
tube stop and four M4 clamp positions remain unchanged. The rounded
sleeve has a flat at 34 mm from the tube axis, level with the lift
pinch flat. The flat contains a 20 × 8 mm patch within its 378 mm² footprint.
Rest both on clean flat stock with the motor off the lift.
Remove any brim or high spots. Check for rocking, then snug the clamps
alternately. Recheck after tightening. For the installed upper link the
nominal spacing is 74 + 289.2 + 67 = 430.2 mm.

Use four plain M4 nuts (7 mm across flats, 3.2 mm thick). Slide the
tube pair inward from the free edge beside the split. Slide each axle
nut from the ear tip toward the shaft. Each 7.3 × 3.6 mm slot ends at
the screw axis and has a retaining roof. Seat the nuts against the
closed ends. Start M4 × 25 screws from the opposite side with washers
under the heads only. Check thread engagement and protrusion by hand.

Keep the axle vertical and flat down. The model spans approximately
137.9 × 58.6 × 64.4 mm. The PETG screen assumes 0.2 mm layers, 0.45 mm
lines, six walls, six top and bottom layers and 40% gyroid. Use a brim
and removable supports under the sleeve and both jaws. Inspect the
sliced layers for unsupported starts and trapped support. Keep support out of
the nut slots. Clear splits, bores, washer seats and the inside faces.
Verify the axle and
tube by hand and check free motion with the mechanism unloaded and
disconnected. Reject any rubbing, flex cracks, blocked split or loose seat.
Fabrication release and powered tests remain on hold.

`mise run optimize-part -- trio.installed_fork` writes the candidate
`fork02.stl`, `fit.json`, `clearance.csv` and comparison files in
`build/trio.installed_fork/`. The archived fork seeds editable material.
Minimum seat and alignment coverage constrain the solve. Blend the socket
and fastener seats into the density surface before cutting the functional
faces and holes. Smooth the clearance field around the **frozen** rotor,
fasteners, tube and knots. Allow insertion along X. Check tendons and
screw access separately. The 490 solid checks at 0.5° from −62° to
182.5° gave a 1.68 mm minimum drum gap, 2.72 mm to the knot envelopes
and 2.74 mm minimum moving clearance to fork hardware. Distances cap at
5 mm. Sampling does not cover print error, motion between samples or
deflection under load.

Using the six reference load cases below, the selected 19% editable
volume target estimates 116.8 g against 110.6 g for Fork 01, excluding
support. The target fraction differs from slicer infill. The blend adds
1.43 cm³ inside the throat within 22 mm of its back edge. Compare
peak alternating stresses against Fork 01 in the first 22 mm from the
tube stop toward the shaft. At 2.1 mm the maximum lateral displacement
changed from 0.168 to 0.249 mm and whole-part lateral amplitude from
2.85 to 2.88 MPa. The estimates are grid sensitive. Do not infer a higher
load rating.

| Grid mm | Drive amplitude at root, 01 → 02 MPa | Lateral amplitude at root, 01 → 02 MPa |
|---|---|---|
| 2.9 | 0.512 → 0.459 | 1.049 → 0.951 |
| 2.5 | 0.443 → 0.523 | 0.901 → 1.418 |
| 2.1 | 0.530 → 0.605 | 0.914 → 1.326 |

### Original bench fork

Both builds optimize the fork first. To run just this step, use
`mise run optimize-part -- trio.fork`. Inspect `build/trio.fork/support.stl`
and `result.json`. Use the same horizontal layer planes as the drum,
with the axle vertical. Support the upper jaw and inspect the bore and
both slits after removing support.

The square cut end of the upper tube now sits 67 mm from the axle,
8 mm from the Ø118 running rim. The 3 mm deep annular shoulder extends
to 64 mm radius, leaving 5 mm to the rim and about 2.9 mm radially to
the outermost nominal knot envelope. The tube clamp split runs 1 mm
into the shoulder. The remaining 2 mm ties the socket together.
The Ø32 opening eliminates the end cap. The 457.2 mm tubes, 46 mm
engagement and 50 mm flush axle remain unchanged.

Optimize the complete fork from a filled pair of cheeks and socket.
Retain the shaft seats, minimum tube wall, shoulder and fastener lands.
Exclude the slits, wheel channel, bores and driver approaches. The
fixture restrains the tube bore and distributes reactions near the two
shaft seats. Each side sees 40 N toward the shoulder. Compare separate
reversals of 2 N m divided by drum pitch radius and shared between the
cheeks, 10 N vertical shared equally, and 10 N lateral with the 457.2 mm
lever resolved into opposing cheek forces. This simplified load envelope
excludes grip preload, detailed axle contact, compliance of the tube and
stop impacts. Compare against filled stock, rejecting any case above
1.35 times reference work on either mesh. Use the same print estimates
and reversal scoring as the rotor. Inspect both meshes in fork.json.
These studies cannot qualify fatigue life, clamp retention or slip loads.

## Rotating elbow volume study

Use the rotor pack as a separate unpowered fit experiment. Use its
drum.stl with the 40 mm setback and the pinion from the same pack.
The tube axis is 83.05 mm below the axle when straight, leaving 5 mm
between the extended tube OD and drum OD. The tube stays centered at Z = 0.
For comparison the solver uses the old web and cheeks with the same new
tube position and contact flats. The standalone tangent build retains
the original tube position.

Use both new wheels together. The nominal Ø2 mm cord measures Ø2.5 mm
uncompressed. The running grooves have R1.47 floors and 2.94 mm width
at pitch. Pinion and drum leads are 3.55 and 7.10 mm. The pinion keeps
a 0.415 mm crest. The new cord envelope leaves about 1.42 and 1.92 mm to
the respective edges at the moving tangencies, less than the old 3 mm
trial allowance. The nominal axial exit gaps are about 0.135 mm. Print
the groove coupons, inspect the narrow crests in the slicer, and reject
any tight spots, missing ribs or fraying. Check tracking with the actual
line both slack and tensioned by hand. Its loaded diameter can change
where it rides in the grooves.

The two inner knots are diametrically opposite. The line follows an 8 mm
centerline radius quarter circle into a Ø3.2 mm eye. During optimization,
reserve space for drawing both knots through the web. No access cutter
is applied to the finished surface. Increase the straight length in
0.5 mm steps until both seats and their axial draw paths clear the web
by 0.35 mm. Adjust groove length to maintain opposite knot centers.
Only the two actual passages and running grooves cut the web. Check the
selected length and remaining wrap in the build report. Test
anchor-coupon.stl in the supplied orientation before printing the rotor.
Keep support out of the passage and check the roof for sag. Before fitting
the axle, use a flexible leader to draw slack through from the groove,
pull out through the face opening, tie outside, then pull the knot back
against the inside seat. Check the real knot and tail against both cheeks
through travel. The Ø7 mm knot model omits the tail. Test pull-through,
creep and bend wear under restraint before considering powered use.

The rotating fork contacts the lower strand on the rear flat at −62°.
At 182.5° its other flat contacts the upper strand. The nominal span is
244.5°. The two printed contact surfaces have rounded approaches. Neither
strand should touch the tube. Fit with both links supported and power
disconnected. Stop at first touch. Do not use either cord as a hard stop.

Contact may be useful as a repeatability check. The ideal transverse
reaction of a line with equal tension T on either side of a contact is
2 T sin(θ/2), where θ is the change in line direction. At first touch
the deflection and force are essentially zero. Half a degree before contact
the computed flat gaps are about 0.42 mm at extension and 0.47 mm at
fold. Even a 0.5 mm displacement of the cord can shift the apparent
limit by more than half a degree. Pretension, creep, drag
and slip all affect when a sensor detects contact. Compare repeated
hand approaches against an independent joint angle reference and measure
tension separately before relying on it. There is no automatic homing or
force calibration in this build.

Both faces share the same structural density variables and mirrored
surfaces. Opposite helical tracks and knot openings remain handed. The
bearing seats and running surfaces are restored exactly. The socket exterior
shares a continuous field with the branches. Minimum coverage includes a
2.6 mm bore wall, 3 mm end seat, screw lands and a 13 × 16 mm patch
3 mm deep at each tangent plane. The planes retain flat contact in the central
cord lane. No separate
contact pucks or socket solid are added to the finished shape.
The optimized clamp has a 2 mm split ending in a Ø3.6 mm relief
centered 14 mm behind the tube end. Verify closure with a tube installed
and check the root for cracking before applying working loads.
The bridge, branch roots and exterior between bolt lands are editable.
Two independent normal loads at the stop faces act during density
selection only. The final comparison uses ten operating cases with the
fitted outlets. The design and reconstruction share the same swept
envelope out to the print bounds. Include the full upper tube in the
sweep. The branches can reach the running rim at |Z| ≥ 9.1 mm.
Sample the selected fork, tube, shaft and screw envelopes at 0.5 mm
radial and axial pitch. Sweep through −62° to 182.5° at 0.5° spacing
in rotor coordinates. Include both departing strands at their changing
axial positions. Mirror exclusions to preserve symmetry. Offset by
1.5 mm in the sampled field. Compute distances to the hardware and
strand centerlines separately and apply rope radius only to the strands. This is a design allowance. Interpolation can reduce it, so check
the independent solid sweep in sweep.csv. The two deliberate end
contacts remain tangent to the cords. The 20 mm thickness still applies
at the bearing and tracks. The web can thicken toward the hub wherever
the swept parts permit. A 4 mm smooth blend joins
the roots to the band before restoring the running surfaces. This is a
blend width. The resulting fillet varies along each branch. Print with the wheel axis
vertical and inspect support access under both bridges.

Compare four descending editable fractions in arm.toml. Each uses twelve
relaxed updates at 4.2 mm pitch with an 8.5 mm filter, then fourteen
projected updates. Increase the tanh slope from 2 to 24, solving every
load again as the intermediate densities move toward zero or one. Drive cases
have double weight in the fourth-power objective. During rotor sharpening,
apply a 2.8 mm opening radius and feed the surviving voxel volume back
into the structural solve. By β = 9 the stiffness estimate uses only
reconstructed occupancy in editable cells. Check the [feedback method](../src/robot/arm/fea/volume.md#minimum-member-size-and-reconstruction-feedback)
for limitations. Check rib continuity in the final mesh. After smoothing, prune
small isolated patches of editable material below ten design cells and
seven pitches of span. Reapply the exact surfaces before meshing each
candidate at 3.1 and 2.7 mm.

The mass plot in stiffness.plot.json shows the lowest effective stiffness
relative to the reference rotor across all ten operating loads. At the
same load and mesh pitch, divide reference compliance by candidate
compliance. A point at 90% retains at least 90% of the reference stiffness
in every tested case. The frontier connects the best sampled combinations
as mass increases. It excludes dominated samples. It does not certify
strength or fatigue life. See report.md for each limiting load case.

Model the reference with six 0.45 mm perimeter lines, six 0.2 mm
layers per skin and 40% gyroid. Use 20% gyroid for density updates. During optimization estimate shell coverage
from exposed brick faces. For validation, sample slices of the finished
part at the layer height and line width. Use solid shells and skins around
all faces, including holes. Estimate PETG mass at 1.27 g/cm³ with the
remaining region filled in proportion to infill. This excludes supports,
brim, extrusion overlap and slicer gap filling. Compare against sliced
filament mass before printing.

Assume in-plane E of 1600 MPa and Poisson ratio 0.38, Z modulus 70%
of in-plane and transverse shear modulus 65% of in-plane. Scale core
stiffness by gyroid fraction to power 1.5 and average stiffness by
volume within each brick. These parameters are estimates. For each rotor
geometry and wall count from 4 through 10, fit the highest whole
percentage of gyroid at or above 10% within 200 g estimated part mass.
Rank these settings on the finer mesh and check the coarser mesh in
order until one passes. Validate layer adhesion and cyclic loading
with coupons printed in the same orientation.

After building the rotor, run `mise run trio-torque` to screen the same
geometry and print profile with one slack strand. The tight strand sees
elbow torque divided by drum pitch radius. Apply the opposing torque
through the forearm tube. This idealized load cannot be sustained by a
friction-only pinion with a completely slack return. Keep the rig unpowered.

In `build/torque/sweep.csv`, each metric is its own maximum across both
directions and all sampled poses. Deflection is maximum rotor displacement
in mm. Stress columns are MPa. The 95th percentile is spatial within each
load case. Alternating stress uses half the stress tensor difference on
reversal. The plot files compare grid pitches. In `cases.json` the solver
results include the original bench cases, the full angle sweep at 1 Nm
and direct 30 Nm cross-checks at both contacts and midpoint. Linear
scaling excludes slack transitions, plasticity, creep and fatigue damage.

Both bearing bores are fixed. Apply the following separate load cases
to the closest boundary nodes, with the axle along Z.

- Both directions of 2 N m at the two track limits and midpoint.
  Start at 40 N mean tension. Distribute radial pressure along the active
  helix. Integrate tension times the change in tangent along each bend
  and load the seat along the straight outlet. React torque through the tube.
  The coarse volume mesh cannot resolve local eye stress or abrasion.
- With equal tension at midpoint, apply ±10 N at the end of the
  457.2 mm tube in the arm plane and out of plane. Represent its lever
  by opposite contact forces 6 mm in from each end of the bore.

The screw clearances, split and washer lands are fit constraints.
Clamp tightening is excluded from the study. For each opposite load pair,
take half the difference of the two stress tensors at each element, then
report the maximum von Mises equivalent of that difference amplitude.
This screens for sensitivity to reversals without estimating fatigue life.

Reject if worst work in either group exceeds 1.35 times its reference
maximum on either mesh. Apply the same factor to overall maximum
displacement, peak and P95 equivalent stress, alternating stress,
tensile Z stress, interlayer shear and both Z and shear reversal
amplitudes. Choose the passing rotor with the highest
minimum relative stiffness over the ten finer-mesh load cases.
See topology.json for the individual cases.

The model assumes transversely isotropic linear PETG. The fixture restrains rotation,
and the grid can misrepresent the slit, thin ribs and local contacts.
Results exclude compliance of the tube, bolt preload interaction,
friction, creep, layer failure and stop impacts. Do not load to slip.

At 0.7 mm sampling, erode solid and air by 1.4 mm to screen for thin
connections and regions inaccessible to a round tool. Allow at most
2 mm³ of isolated eroded solid, 1 mm³ enclosed air and 20 mm³ isolated
eroded air for small sampling artifacts. This cannot guarantee a minimum
wall at every point or removable supports. Check the sliced layers, then
fit coupons and inspect the printed bridges and clamp split by hand.

## Forearm clamp comparison

See socket.json for one cheek under 10 N lateral load at Y = −65 mm.
The solver clips each projected outline at the pitch circle and fixes
that cut face. It uses constant 8 mm thickness for both the previous
60 mm seat and the shorter 40 mm seat. The 4 and 2 mm meshes compare load paths.
The coupon omits the edge rounds, thicker socket transition, pinch
bolts, split, tube contact and full lever arm. Check actual tube grip
and warm creep separately. This study cannot establish clamp strength.

## Knot seat comparison

The following coupon comparison applies only to the old external seats.
It does not model the inner eyes. On the original reinforced drum,
the shoulder extends 2.8 mm above pitch on the loaded lane. A 9 mm
arc with 12 mm backing blends into a round end. The opposing lane
keeps its normal running surface. See seat.json for the local
quadratic tetrahedral comparison with the plain 5 mm backing and
1.5 mm crown. Both coupons model the first 6 mm of the loaded lane
with a flared straight slot and curved rim, fixed at the far end.
The solver distributes force over the part of a Ø7 mm circle that
bears on the shoulder. The 57.39 N case combines 40 N mean with a
2 N m elbow couple and gives no credit for friction around the drum.

Compare both mesh targets in report.md. Local peaks are mesh sensitive.
The model omits knot deformation, concentrated edge pressure, the
remaining rim, layers, creep and shock. It compares shapes only.
This does not qualify the parts for the theoretical slip load.

## Drum web optimization

The SIMP optimizer redistributes material in the 7 mm drum web with a
fixed 16 mm inner radius. Linear tetrahedra share a density filter in
the wheel plane to produce printable through openings. The objective is
a fourth-power mean of compliance relative to the solid web across ten
loads. The 60% volume target applies only to the editable region during
density optimization. The hub, rim, knot backing and socket stay solid.

Smooth the field contours into periodic splines and check candidate
openings on fresh 9 and 5 mm quadratic tetrahedral meshes. Require
compliance ≤1.35 times the solid value per case and worst peak stress
≤1.04 times the worst peak of the previous three Ø21 mm openings on
each mesh. The screen uses the largest opening section. The print adds
1.2 mm edge rounds inside it. Check the actual cutters against both knot
lands with a 2 mm minimum gap. See topology.json for the iteration
history, selected contours and comparison. Local peaks depend on mesh.

Apply inward pressure T/R over each active arc and equivalent tangential loads
at the groove ends, opposing the drive torque at the socket. Compare equal tension
and both drive directions at three arm angles using the reference tension.
At bench tension add separate 10 N gravity, lateral and folded-load proxies
at the socket. These are local loads. The screen omits the actual bearing
and socket geometry, full lever moments, groove offsets, knot stresses,
clamp preload, impact and layer adhesion. It cannot certify loaded use.

## Repeatable electronics and motor temperature plan

The sensor mounts to the motor posts independently of the driver. Face the
chip toward the magnet, insulate pads, check the full rotating boss and
secure wires before closing the bridge or seating the plate.
The 16 mm pan plate has a Ø70 × 14 pocket and 18 × 12 exit. Estimated
post tops stand 3.26 mm above the housing. Add 6.2 mm for the carrier
and 2 mm for low-profile hardware, leaving 2.54 mm nominal pocket
clearance. The channel check reserves a straight 16 × 8 mm bundle.
Verify the actual bend radius, side exit position and strain relief,
and never pinch wires between the plate and housing. Each Ø9 × 5 screw
recess leaves 11 mm of plate under the washer and about 1.5 mm below
the head to the table. Check the actual screw and washer stack.

Fit the two shoulder driver bridges to their rear plates. Use the third
as a separate pan driver stand on an insulating board beside the base.
Secure the four feet to that board through the Ø3.4 holes with suitable
M3 hardware and clamp the board clear of motion. The deck stands 20 mm
off its mounting surface with paired 6 × 3 tie slots. Trial fit rigid
insulating backing with the heatsink outward. Strap the backing through
the slots without pressing components. Verify PCB, heatsink, connectors
and cable bends. Keep phase leads separate from the short sensor harness.
Allow a service loop and mechanical pan limits. No PCB pattern is assumed.

The [GIM8108-8 rev 1.4 manual](datasheets/steadywin-gim8108-8-manual-rev1.4-zh.pdf)
§2.4.6 specifies a nonpolar 10 kΩ NTC. Verify the disconnected pair at
known temperature, isolation from phases and case, and actual R(T) curve.
The [Mini V1.0 schematic](datasheets/makerbase-xdrive-mini-schematic-v1.0.pdf)
shows existing dividers on M0_TEMP and AUX_TEMP. Leave these intact.

Proposed harness, pending board continuity and firmware checks, per axis:

- Keyed locking two-pin plug, pin 1 sense and pin 2 signal ground. Connect
  sense to J6 pin 4 (GPIO_3, PA2, ADC3_IN2 candidate), ground to J6 pin 1.
  Leave J6 pin 2 (5 V) disconnected. Verify connector numbering and that
  PA2 is unused on the actual unit. Never connect to a live phase.
- Pull sense to 3.3 V from J4 pin 1 with 10 kΩ 1%, add 100 nF to ground
  near the ADC and use a twisted pair. Verify rail and reference first.
  With equal reference and pull-up supply, compute resistance in ohms as
  `10000 * counts / (4095 - counts)`. Check 10 kΩ substitution near half
  scale and open/short detection with independent test resistors.
- Plan a low-rate regular conversion on ADC3, long sample time, independent
  of the injected current channels. Validate at least three calibrated
  temperature points before fitting coefficients. Report raw counts,
  resistance, temperature and sample age per motor. Inhibit drive on stale,
  implausible or missing readings. Validate timing and protection separately.
  No ADC setup, shutdown behavior or temperature conversion is installed here.

## Printed rotor 01 · 2026-12-26

**Printed**, reported by the builder. Geometry revision `43f4063`, selected
rotor 3, 4.5 mm straight exits and side-entry nuts. The sharp transitions
at the bearing boss remain on this specimen. Fit, strength and actual mass
are unverified.

A1 mini, 0.4 mm nozzle, textured PEI, generic PETG, 0.2 mm layers, eight
0.45 mm walls, six top and six bottom layers, **19% gyroid** (the study
used 21%), two raft layers and snug supports from the plate only.
Slicer estimates are 199.4 g for the rotor and 228.28 g total.

- `drum.stl` SHA-256 `d6f22b86602bb351ac610c4c845dc80e363816ee5a5d9129eba42fcf4fa17e58`
- `Trio-Elbow-PETG.gcode.3mf` SHA-256 `e1eae59893e72cd4e00e0102b5e3ccf151b8e4382da5f533b69a467528b66da8`

## Main arm fit assembly

The simulator and `uv run main cad` use one installed arm. The CAD command
generates `build/arm.json`, an editable SolidCraft command script, and three
GLBs beside it. The selected shoulder lift, elbow fork and printed rotor 01
retain their optimized surfaces. All other bodies use native features.
Use `--no-build` to skip the optional local SolidCraft CLI run. For a single
inspection mesh use `uv run main cad build/arm.glb`. The benchmark and
standalone studies keep their own reference models.

Run the JSON in an empty design. Each `file.insert_mesh` points at an
absolute path on the generating machine. For a remote SolidCraft session,
stage each referenced GLB, replace those three paths with the returned
device paths in a temporary copy, then stage and run that script. Mesh
coordinates are metres, Z up. The script rigidly attaches each mesh to
its link and drives the assembly into the inspection pose. The elbow
pinion follows the joint at twice the angle. Tendon wraps and finger
returns are static at the inspection pose. Regenerate for a changed pose.

The editable model is for fit inspection. It uses faceted sketch outlines,
a swept groove, a square-edged turret without its final print roundover,
and simplified reliefs and camera profiles. Use the study solids for
clearance checks. Keep fabrication and powered use on HOLD.

The [ribbed hand](ribbed.md) replaces the jointed tool on Trio. The CAD
snapshot shows first pinch. The automatic sweep opens and pinches the
thumb and fork together. Standard and Split retain the jointed hand.

The main arm retains the 430.2 and 409.1 mm pivot spacings. The 289.2 and
308.6 mm tube lengths are fit assumptions. The rotor carries the tube
83.05 mm above the axle at zero fold. The bank moves 60 mm toward the
wrist. The forearm roll command is parked, with a zero-travel joint in
Newton to preserve the controller interface. The lift drives directly,
the elbow has 2:1 reduction and [two direct springs](#direct-lift-springs) assist lift.
The elbow telemetry gives tension difference only. At the center pose
a simulated 1 kg fingertip payload on the ribbed hand requires about 6.8 N m at lift. HOLD powered use and fabrication.
The bank, cameras, full fold, cable tracking and tool access still need
clearance checks. Joint travel limits carry over from Split.

`src/robot/arm/trio01.npz` preserves the fitted bench meshes from the
extended GLB in metres, without stock or line. To snapshot another
revision, use `robot.arm.integrated.freeze(source, target)` with the
selected bench's extended GLB and a new archive path. Match the drive
parameters, mass and installation tests before changing the reference.
Newton keeps that reference. CAD uses the selected lift from the shoulder
study in `lift01.npz` (lift mesh from the installed shoulder GLB, metres,
bench axes), and the [installed fork](#fork-02-for-the-printed-rotor). Newton retains
the original lift and fork inertia. The rotor uses slicer mass
distributed uniformly. Other prints use estimates. Some fasteners and
electronics are omitted, and the pinion inertia is lumped on the upper link.

## Direct lift springs

**HOLD fabrication, spring loading and powered use.** Even the shortest
modeled span carries about 81 N per spring. Keep the springs off the fit
assembly. The standalone three-axis bench and Split study are unchanged.

Run `mise run trio-springs` for `build/trio-springs/trio-springs.zip`.
The archive contains the installed GLB with illustrative hooks, four STL
fit solids in mm, travel.csv and HOLD.txt. The editable CAD assembly uses
static coil envelopes at the preview angle. The simulator updates both
springs with lift. See the [parts budget](bom.md#direct-lift-springs).
Dimensions live in `[trio.direct]` in arm.toml.

- Two printed brackets share the two upper housing holes on each turret
  cheek. Replace the four M3 × 16 housing screws there with M3 × 40
  through the 24 mm flanges. Check engagement and bottoming on the actual
  housings. The fixed pins sit 29 mm above the lift axis, 126 mm either
  side of center. Both brackets pan with the arm.
- The split collar centers 154 mm from lift on the Ø38.1 tube. Its rails
  pass outside the folded servo bank and put the pins 225 mm from lift.
  A clamp at 225 mm crossed the bank sensor space. The two M4 × 30 clamp
  screws enter from +Y. The negative half carries both nut slots.
- Use **only plain M4 nuts in side-loading slots** for the four shoulder
  pins and two clamp screws. Slide each 7 mm AF × 3.2 nut from +X into
  its 7.3 × 3.5 slot, flats parallel to the slot walls. No inserts or
  tapped plastic. The Ø8 × 3.5 heads face out. Each Ø5 × 12 shoulder
  spans a 4 mm outer cheek, 4 mm hook gap and 4 mm inner bearing length.
  Beyond the shoulder, 8 mm of M4 × 0.7 thread crosses a 3.2 mm land and
  the nut, leaving 1.6 mm nominal projection.
- The model treats each 5667N15 spring's pin spacing as its working
  length. Verify the actual hook orientation, inside length, shoulder
  fit and clearance to the first winding. The CAD assumes 20 mm from
  pin to coil. Check independent containment, hook retention, screw
  loosening, housing and bearing loads, PETG creep and clamp slip before
  considering a loaded fixture. Peak nominal pull along the tube is
  nearly 295 N combined. No retention or structural test has been made.

Over −29° to 108° lift, nominal lengths are 196–240.4 mm and forces are
81–147.5 N each. With ±10% rate and ±3.05 mm free length at nominal initial
tension, the stiff corner peaks at 165.6 N against 183.3 N catalog maximum.
The pair supplies 7.33 N·m horizontal, zero vertical and −1.71 N·m at 108°.
It cannot independently compensate the forearm. Newton lumps half of each
95 g spring at either anchor. The added moving mass is about 332 g.
At 39.5° lift and 90° fold with 1 kg at the tip, lift demand is about
11.6 N·m before 4.79 N·m assistance. The soft corner can consume nearly
all of the margin to 7.5 N·m continuous. This is a simulated hold only.

The separate 1° sweeps include endpoints and a neutral wrist and bank.
Minimum sampled gaps are 2.91 mm to the tendon, 3 mm to the encoder
bridges and 3.47 mm to the coil envelopes. The collar clears the bank,
forearm and wrist carrier by at least the 10 mm reporting cap. This checks
only the added parts against those neighbors. Existing bank hardware can
still intersect the upper tube at 181° fold. No clearance is established
for the entire assembly, rotating bank, hook bends, leads or deformed parts.

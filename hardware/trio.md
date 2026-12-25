# Trio · unpowered three-axis fit prototype

Run `mise run trio` from the repository root. The fit pack is
`build/trio/trio.zip`. Open assembly.glb for the 90° pose, extended.glb
for 0° and folded.glb for 180°. These are metre-scale GLBs with named
meshes. STLs and the report use mm. Fasteners, cables, driver boards,
table clamps and knots are omitted. Sensor height in the view is illustrative.

**Disconnect USB and motor power. Support both tubes independently.**
Keep the mechanism over padding and away from people. The end poses have
no hard stops. The plates, motor output bearings, shaft retention, knots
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
  Ø9 × 0.8 washers. Two pairs for each tube seat and two for the shaft
  clamp. Keep the nuts accessible for inspection. No set screws on tubes.
- One Ø8 × 100 steel shaft (4138N79), two 608 bearings (5972K91),
  two 2 mm steel inner-ring spacers, Ø8.1 ID × Ø12 OD subject to actual
  inner race land, fine shims, one Ø8 bore × Ø16 OD × 8 shaft collar
  with flush radial set screw. Check spacer contact and collar retention.
- About 5 m of 2 mm UHMWPE. Approximately 4.102 m follows the grooves
  and free spans at nominal dimensions before ports, knots or handling tails.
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
40% gyroid as a trial. Slice the actual STLs before committing. Use local
support under the base counterbore roofs, turret arches, cantilevered sockets,
flat webs, ears and the drum recesses. Keep the bearing seats, split
gaps, cable ports and tracks clean. Bridge the horizontal tube crowns
carefully. Print the collar end of a sliced part first as a fit coupon.
Check for separation at the ear roots and around the drum socket where
loads can peel layers. Print both wheels with axes vertical. The drum is
diagonal at 168 × 168 mm. The 176 mm turret leaves just 2 mm each side
on a 180 bed before brim and exclusions.
Stop if the slicer clips a part. Check dimensions after cooling.

1. Mount the encoder on the rear posts first. Feed the wires sideways
   through the plate channel with strain relief. Check that the motor seats
   flat without loading the carrier. Use the eight recessed holes from
   below. Check the heads with a straightedge before clamping the plate.
   Bolt the turret to pan before fitting shoulder motors. Keep the swing
   over a clear bench edge.
2. With the lift hub and axle support loose, bottom the upper tube in
   both. Set both pinch-ear flats on equal 45 mm or taller parallels
   on a flat table so the webs clear. The flats are 35 mm from the tube
   center. Align the two axes parallel and check their 630.2 mm spacing.
   Tighten in small alternating steps. Leave a visible slit. Stop for
   ovalization, cracking, rocking or gap closure. Mark tube and collar
   across every joint.
3. Fit the lift hub and pinion to their motors outside the U. Both output
   screw patterns have recessed tool access. Lower the units separately
   into the turret from above, supporting the upper tube horizontally.
   Fit the rear hardware. Check wires and the nominal 2 mm gap between the
   back of the pinion and the lift web through a hand revolution.
4. Install the shaft. From the lift side allow 31.5 mm in the clamp,
   2 mm spacer, 56 mm between outer bearing faces, 2 mm spacer, 8 mm
   collar and 0.5 mm projection. Seat the rear 608 flush, the front
   608 on the recessed hub. Load through the correct races, shim to
   eliminate rub and minimize play. Fit the collar inside the dish.
   Align its screw to the Ø6 radial access tunnel and insert a straight
   hex key through the rim before reeving. Secure the shaft clamp and
   collar. Seat and clamp the forearm in its radial socket, ears outward.
5. View from the elbow motor side with the upper tube pointing right and
   forearm upright. Follow assembly.glb. Both Ø11 stopper wells open
   directly onto their respective outside faces. Use a fine leader to
   feed a tail through the short radial throat into the rear well at the
   upper strand's track. Dress and recess a tested stopper knot there.
   Wrap to the upper tangent, cross to the pinion and wind 12.484 turns
   around its far side, advancing toward the elbow motor. Return along
   the lower span to the other groove and finish in the front well.
   Each drum strand covers 129.6° at neutral. Start just taut by hand.
   There is no automatic take-up. Check the throat edges for abrasion.
   Reject proud knots, track jumps or slack and replace damaged cord.
   The simulated 40 N per strand is a load case only.
6. Support the forearm and rotate slowly through the sweep with the
   pinion free. Keep fingers clear of all nip points. Recheck all witness
   marks, retention and gap at both ends. Measure actual slip torque and
   axial pullout on a restrained spare socket, including warm creep and
   repeated loading. Redesign for positive retention if any joint moves.
   Establish independent limits, restraints and a verified load envelope
   before any separate powered commissioning.

## Geometry and stress evidence

The two motor outputs share the lift axis. In the upper-link frame
the elbow rotates half as far as the pinion. Relative motor rotation is
elbow motor angle minus lift angle after resolving the opposing shaft
signs and zero offsets. The external tangents incline by ±2.96°.
The pinion midplane, drum midplane and both tube axes share Z=0.
The upper tube sits 16 mm below the lift-to-elbow line. The forearm
socket exits the rim 36 mm below its axis at full extension. Folding it
up through 180° puts the centers 52 mm apart with 2.8 mm between sockets.
The rear axle support carries the shaft from one side.

The 3.6 mm pinion lead and 7.2 mm drum lead give equal helix slopes.
The span changes Z by 11.10 mm nominally. The wider winding separates
the strands around the centered forearm. Rounded lips flank the tracks.
At 1° increments the generator checks both tangent angles, groove phase,
residual wrap, edge and envelope gaps. See sweep.csv and report.md.
The 3 mm trial margin applies to the
moving cord at the rim edges. The knot approach is fixed and closer.
The 50 mm pinion also has the wrong groove phase for this longer span.
Each drum track needs 219.6° at maximum wrap, 39.6° beyond a semicircle,
plus 10.8° runout allowance. The two tracks together occupy the full
circumference. Two dishes leave a continuous central web.

The sweep measures the two round free spans against socket and support
solids and solid tube envelopes. It checks moving link clearance against
the fixed link and shoulder envelope. A conservative full cylinder encloses
the drum and lips at the axle support. Distances saturate at 10 mm.
Tool checks model Ø8 at motor screws, Ø11 at jaws and Ø4 at the collar
before reeving. These checks exclude tolerances, cable sag, elasticity,
friction, complete handles, moving hardware heads, wire routing, pan/lift
workspace, table collisions and deformation. Confirm physically.

The repository quadratic tetrahedral solver compares two isolated solids.
Both use estimated isotropic E 1600 MPa and Poisson ratio 0.38, 9 and
5 mm target meshes. See stress.json for loads, reactions and residuals.
The 55 × 14 mm long/deep lift coupon offsets 16 mm and tapers from 56 mm at a fixed root
to the indicated width. Apply 80 N compression, 10 N downward gravity
proxy and 2 N m clockwise end couple. A 36 mm end saves about 18% of
coupon volume versus straight sides while keeping peak stress near half
that of a 24 mm end. It omits holes, pad rounds and socket load transfer.

The cheek model uses the tangent outline, 78 mm opening and eight mounting
bores. Clamp it at floor height and distribute 80 N forward, 10 N down and
2 N m clockwise over the bores. Widening the lower diameter from 52 to
64 mm cuts fine-mesh movement from 0.512 to 0.421 mm for about 5% more
cheek volume. Peak stress at 64 mm changes about 29% with refinement.
Use the displacement trend only. The model omits ribs, preload, out-of-plane
loads, contact and the motor's own stiffness. Neither study resolves layer
adhesion, infill, fatigue or creep. These loads do not bound a loaded arm.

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

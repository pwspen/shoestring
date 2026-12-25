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
  Two strong table clamps spanning opposite base runners, rigid bench
  and independent restraints for the links. Check jaw fit on the 11 mm feet.
- Six M3×12 per output, four M3×16 and four M3×40 per housing with driver
  bridge. Totals 18, 12 and 12 respectively. One Ø7 × 0.5 washer under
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
- About 3 m of 2 mm UHMWPE. Approximately 2.418 m follows the grooves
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
support under the base runners, turret arches, cantilevered sockets,
flat webs, ears and the rear drum recess. Keep the bearing seats, split
gaps, cable ports and tracks clean. Bridge the horizontal tube crowns
carefully. Print the collar end of a sliced part first as a fit coupon.
Check for separation at the ear roots and around the drum socket where
loads can peel layers. Print both wheels with axes vertical. The drum is
diagonal with about 5 mm per side on a 180 bed before brim and exclusions.
Stop if the slicer clips a part. Check dimensions after cooling.

1. Fit the pan motor to the base with shaft up. Clamp the base. Fit the
   turret to pan with the motor heads and pins in their reliefs before
   fitting either shoulder motor. Center the swing over a clear bench edge.
2. Fit the lift hub and pinion to their respective motors outside the U.
   The pinion's countersunk access side faces the lift hub. Lower each
   unit into the open U with the socket pointing out horizontally.
   Fit the rear hardware and check the housing cables and turning faces.
   The 66 mm face separation leaves 8.4 mm between the rotating envelopes
   in Z. Check for rub over a hand revolution before adding the tubes.
3. For clocking, use the lift hub loose before installation or temporarily
   remove its motor unit. Bottom the upper tube in lift and support.
   Place the outer flats of both pairs of pinch ears on one flat reference
   surface (35 mm from the tube center). Use a straightedge if the motor
   overhangs. The shaft and lift axes should be parallel. Check both seating
   faces, then tighten in small alternating steps. Leave a visible slit.
   Stop for ovalization, cracking, rocking or gap closure. Mark tube and
   collar across every joint. Check 605.2 mm between axes.
4. Fit the shaft in support. From the lift side along the shaft the nominal
   stack is 47.5 mm inserted, 2 mm spacer, 40 mm drum with a flush 7 mm
   bearing at each end, 2 mm spacer, 8 mm collar and 0.5 mm projection.
   Load bearings through the correct races, shim to eliminate rub and
   minimize play, then secure both clamps. Fit the forearm tube against
   its shoulder. Check collar access and free rotation before reeving.
5. With the upper tube pointing right and viewed from the elbow motor
   side, place the forearm upright. Follow assembly.glb. Thread the upper
   drum port at the negative Z track to its opposite-face stopper pocket
   using a fine leader. Seat a tested stopper knot below the face. Follow
   the groove to the upper tangent, cross to the pinion and wrap around
   its far side for about 4.483 turns, advancing toward the elbow motor.
   Return along the lower span, follow the other drum track and secure the
   other end. Each drum strand covers 129.6° at neutral. Start just taut
   by hand. There is no automatic take-up. Check the 90° port bends for
   abrasion and reject any proud knot, track jump or slack. Replace any
   damaged line. The simulated 40 N per strand is a load case only.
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
signs and zero offsets. The two external tangents incline by ±3.08°.
The opposite tube planes are 96 mm apart. This avoids having to squeeze
both tubes between coplanar strands, at the cost of bearing bending load.

The 2.7 mm pinion lead and 5.4 mm drum lead give equal helix slopes.
The span changes Z by 7.99 mm nominally. At 1° increments the generator
checks both tangent angles, groove phase, residual wrap, edge and envelope
gaps. See sweep.csv and report.md. The 3 mm trial margin applies to the
moving cord at the rim edges. The knot approach is fixed and closer.
The 50 mm pinion also has the wrong groove phase for this longer span.
Each drum track needs 219.6° at maximum wrap, 39.6° beyond a semicircle,
plus 10.8° runout allowance. The two tracks together occupy the full
circumference. The rear recess retains a continuous front web.

Checks use nominal axial bounds, tube distances and tool cylinders
(Ø8 at motor screws, Ø11 at clamp jaws). They exclude tolerances, cable
sag, elasticity, friction, complete tool handles, wire routing, pan/lift
workspace, table collisions and moving deformations. Confirm physically.

The repository quadratic tetrahedral solver compares two isolated solids.
Both use estimated isotropic E 1600 MPa and Poisson ratio 0.38, 9 and
5 mm target meshes. See stress.json for loads, reactions and residuals.
The 55 × 27 mm long/deep lift coupon tapers from 56 mm at a fixed root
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
secure wires before closing the bridge. Rotate the pan bridge a quarter
turn relative to the two others to clear its supports. The deck stands
20 mm off the rear plate with paired 6 × 3 tie slots. Trial fit a rigid
insulating backing with the heatsink outward. Restrain the backing with
straps through the slots, keeping pressure off components. Verify the
actual PCB, standoffs, heatsink, connector and bend envelopes, especially
the 50 mm below the pan deck to the bench before screw heads. Keep phase
leads separate from the short sensor harness. Allow a service loop and
mechanical pan travel limits. No board-hole pattern is assumed.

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

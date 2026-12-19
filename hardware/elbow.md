# Four-rod elbow

**Design under review.** The dimensions below are nominal. Resolve the pin
and clearance checks below before ordering production parts.

## Layout

The 530 mm shoulder-to-elbow line stays on the upper-arm tube. In the
extended datum the forearm roll axis runs parallel to it, 90 mm higher.
Positive flexion q folds the forearm down. The virtual stops allow 16° to 176°.
Commands stay within 18° to 174° and the crank stop further restricts
low lifts. See [cushion travel and impact loads](balance.md#independent-stops).
The CAD script assembles the joints at zero
flexion first to establish their axes. That construction pose can intersect
the shoulder spool and is outside the operating range.

The 63.5 mm crank and fork holes are identical in side view. From the ray
pointing back along the forearm, measure 18° toward +z for A and 108° for B.
Each has a left and a right rod. Their signed moment arms are
63.5 sin(q + 18°) and 63.5 cos(q + 18°) mm. B crosses dead centre at 72°
flexion, A at 162°. The other pair has full leverage at each crossing.
Symmetry cancels side moments only when opposite sides share load equally.

The shoulder plates have one rod on each face. At the elbow **both rods
must be outside each ear**. A rod between the ears would pass through
the elbow axle at dead centre. The rear lug and the raised lug share one
ear profile. The inner rod misses the outer lug spacer on the return
stroke. Nominal transverse centres from the midplane are

| Pair | Crank (mm) | Fork (mm) | Crank pin faces |
|---|---:|---:|---|
| A | 41.500 | 41.350 | inward |
| B | 62.850 | 62.850 | outward |

The CAD and solver place the balls at their individual centres and
approximate the tube as parallel to the upper arm. The largest lateral
offset is 0.150 mm over 530 mm (≈ 0.016°). The clearance sweep bounds
the tube across that entire offset. Check the physical ball travel,
shoulder stack tolerances and jam nut clearance.

## Axle and core

**Hold fabrication and ordering.** The candidate uses a centred Ø8 g6 × 70 mm
ground steel shaft with two turned grooves. Check machinability, strength
at the grooves and measured sliding fit through both 688 bores. A hardened
m6 dowel can jam. The installed model uses finished holes. The REAM layer
keeps Ø7.8 mm pilots in the fixed ears and Ø15.8 mm pilots in the fork.

| Feature on either side | Distance from midplane (mm) |
|---|---:|
| Fixed ear, match ream Ø8 H7 | 19.050–25.400 |
| Moving fork ear, finish Ø16 H7 | 27.000–33.350 |
| Centred unflanged 688, Ø8 × Ø16 × 5 | 27.675–32.675 |
| Steel shim, Ø8 × Ø10 × 0.5 | 32.675–33.175 |
| Ø7.6 groove, 0.9 wide | 33.200–34.100 |
| DIN 471 A8, pushed outward | 33.300–34.100 |
| Full diameter end land | 34.100–35.000 |

[SEEGER A8 data](https://www.seeger-orbis.com/fileadmin/assets/pdf_datenblaetter/datenblatt_seeger-ringe_471.pdf)
give 0.80 mm ring thickness (−0.05), Ø7.60 mm groove (−0.06), minimum
0.6 mm land and 0.158 g per clip. Check groove width tolerance and corner
radius with the chosen supplier. CAD approximates lug shape and eye position.
The sweep allows the lugs to turn anywhere inside Ø14 mm. Opening the ring
over Ø8 gives an estimated Ø14.4 mm envelope. Verify on the actual ring.

Only **0.025 mm per side** remains to expose each full groove with the
fork centred. The two 0.10 mm ring clearances bring total axial travel to
0.25 mm, or 0.35 mm with two 0.75 mm rings and other sizes nominal.
These figures exclude bearing play, machining variation and deflection.
Measure the actual shoulder span minus both ring thicknesses, the outside
inner-race span and both shims. Select shim thickness to keep both grooves
accessible without preload. Reject binding or excess motion. Verify
allowable play and axial loads before release.

1. Dry-fit the shaft in the aligned fixed ears. Check equal projection and
   the 2 mm gap to the tube end. Trial 641 retaining compound in **one**
   fixed ear to prevent drift and rotation. Prove retention and supported
   removal on a coupon first. Keep compound off the sliding fits.
2. Fixture each bearing centrally in its fork plate with 641 on the outer
   race. Let it cure. Fit the fork plates over the clean shaft ends and
   assemble the core before attaching rods. Verify parallelism and free
   motion. The model assigns the inner annulus to the shaft and the rest
   of the catalogue bearing mass to the fork.
3. Fit shims against inner races. The assumed Ø10.5 mm usable face leaves
   0.25 mm radial margin. The shield bore is estimated at Ø10.7 mm,
   leaving a 0.10 mm radial gap to the inner race. Check corner relief,
   shim eccentricity and shield height. A Ø12 shim exceeds that assumed
   land. Verify no drag under sideways load through full travel.
4. With rods off, approach axially from each side. Trial straight external
   pliers (SEEGER lists ZGA-0). The assumed Ø1 mm tips fit Ø1.2 mm eyes.
   Allow 2 mm free tip length to reach 1.8 mm past the shaft end.
   The assumed Ø15 mm working envelope leaves 0.5 mm radial clearance in
   the recessed seat. Verify tool travel, full seating and extraction on
   both sides before fitting the rods.
5. For removal, unload and support the fork, remove rods and ties blocking
   access, then the clips and shims. Release the core and slide each fork
   plate off sideways. Support the bonded fixed ear directly for shaft
   removal. Never drive removal loads through the balls.

Use one [54 mm sleeve](cut-jig.md) per core bolt. Match all four lengths
and check end squareness. These tie the slotted ears around the two
[tabbed roll support plates](roll.md). Check parallelism and clamp slip.
The stock sleeve bore leaves about 0.82 mm radial clearance around M3.

Each M3 core sleeve has a 1.651 mm wall and 32.61 mm² section. At an illustrative
500 N per screw, average compression is about 15 MPa and elastic shortening
about 0.012 mm over 54 mm assuming E = 69 GPa. Verify thread strength,
actual material, seating and local indentation before choosing a torque.

## Fork through-bolts

Each pair of rod ends shares one M6 bolt. Both ears have Ø6.6 mm clearance
holes. The head sits on +y and a 6 mm tall locknut sits on −y. Match two
more 54 mm sleeves to the four core sleeves and [drill only these two](cut-jig.md)
to Ø6.2 mm. Seat the ends on the flat ears. Check that all six sleeves
bear evenly and the ears stay parallel with the balls clamped.

The drilled sleeves have 0.869 mm walls and 19.29 mm² of section. The
concentric land at each Ø6.6 mm hole is only 0.669 mm wide (15.27 mm²).
At an illustrative 500 N each, expect 26 MPa bulk compression, 33 MPa
average face pressure and 0.020 mm shortening. Offset, burrs and drill
wander can reduce contact. Check actual preload and indentation.

**Hold both bolts for McMaster verification.** Dimensions below are mm
from under the head. The smooth portion must reach through the far ball
and the thread runout must end before the locknut. Verify actual shank fit,
strength grade, thread length, nut height and end clearance before ordering.

| Pair | Smooth through | Full thread by | Finished length | Beyond locknut |
|---|---:|---:|---:|---:|
| A | 95.2 | 98.7 | 107 | 2.3 |
| B | 140.7 | 146.7 | 155 | 2.3 |

A 110 mm finished A bolt would overlap the B rod by 1.77 mm. Check the
assembled stack for at least two exposed pitches and sweep both ends.
The nominal lengths leave only 0.3 mm beyond that engagement allowance.

The [tapered upper ears](roll.md#rear-servo-study) have no physical elbow
stops. The simulator retains virtual travel limits. Resolve mechanical
overtravel before use.

## Buying and assembly

1. Check the actual [mixed-hand pack](https://vxb.com/products/4-pack-6mm-male-rod-end-bearings-heim-joint-style)
   against the [POS6 dimension table](https://vxb.com/products/pos6-male-rod-end-6mm-right-hand-bearing).
   Confirm **male** M6 × 1 threads, 6 mm bore, 9 mm ball width, 18 mm
   head OD, 36 mm centre to tip and 22 mm threaded length on both hands.
   Weigh a sample. The model assumes 27 g per end.
2. Make four identical 5/16 in OD × 0.065 in wall 6061-T6 tubes. For 15 mm
   nominal engagement per end cut 530 − 2(36 − 15) = **488 mm**. Recalculate
   from measured eye lengths before cutting. Drill both ends to Ø5 mm
   deep enough for adjustment and tap lead. Tap RH at the shoulder, LH at
   the elbow, mark the LH end and fit matching thin jam nuts. Check thread
   runout, available depth and engagement at both adjustment extremes.
3. Assemble the boss stacks with both crank plates parallel and concentric.
   Fit inward-facing pins before closing the crank around the lift arm.
   Face 1.5 mm off each end of three 100 mm M6 standoffs. Check equal
   97 mm lengths and enough usable thread for 5.65 mm engagement after
   trimming. Tie the plates together at 220°, 265° and 310°
   from forward in side view, with 12 mm countersunk screws flush in the
   plates' outer faces: proud heads would hit the motor screw heads as the
   crank turns. The 6708 must run freely on the Ø40 journal.
   Only the six crank screws use 1.5 mm counterbores. The lift screw
   heads clear the tube through the [strap geometry](arm.md#brackets-and-assembly).
   The 16 mm crank and 40 mm lift screws engage 4.0 and 3.45 mm respectively.
   Check actual lengths and usable thread depth before tightening. The
   nominal 5 mm blind hole leaves 1.0 mm on the crank and 1.55 mm on the lift.
4. Fit the fork and offset core. Use the stacks below on **each** side.
   Fork A uses the crank B stack. Cut all 14 rod-end spacers from one
   Ø10 OD × Ø6.2 ID aluminium tube using the cut list in `build/bom.md`.
   Allow 94.2 mm plus kerf and end trim for 90 mm of finished parts.
   Verify the bore and use a fixture for the short pieces. Keep both
   faces square and match each pair.
   Stack lengths are in millimetres. Put the half-millimetre
   shims against the ball. The 9 mm inner ball is clamped between the two
   stacks. Check that tightening clamps the ball without binding the housing.
5. Fixture the crank parallel to the forearm at mid travel. Set all four
   eye distances to 530 mm. Turn each tube until its last pin slides in
   freely, then hold the tube and tighten both jam nuts. One revolution
   changes the span by 2 mm. Recheck each pin for preload and sweep by
   hand unloaded through both crossings. Binding or a pin that needs force
   means the linkage needs adjustment.

| Position | Plate to ball | Ball to head or nut | Crank shoulder length |
|---|---:|---:|---:|
| Crank A | 2 + 0.5 | 0.5 | 12 |
| Crank B | 3 + 0.5 | 3 + 0.5 | 16 |
| Fork A | 3 + 0.5 | 3 + 0.5 | — |
| Fork B | 25 | 6 | — |

**Crank thread tips must finish flush** where they face a passing rod. The
catalogue shoulder bolt has 9.5 mm of M5 thread in 6.35 mm plate.
Source a suitable short thread or finish it flush and check engagement.
The nominal 3.15 mm protrusion can foul the A rod at the B crank pin.
CAD shows the pin shanks as cylinders with flush ends. The crank
journal still shows the as-cut pilot diameter. Finish the seats before
assembly as described in [arm.md](arm.md).

## Load and cost estimates

At equal stiffness and no preload the largest individual axial load is
|τ|/(2r), about 118 N at 15 N·m transmitted torque or 173 N at 22 N·m.
The ideal pinned Euler load is ≈ 418 N (69 GPa, 530 mm column). Include
spring and dynamic torque, misalignment and preload when sizing. Motor
torque alone does not bound the internal load.

**The fork B bolt needs a strength check.** A 29.5 mm cantilever carrying
118 N gives 3.48 N·m at the ear, about 164 MPa nominal bending on a bare
6 mm shank. The through-bolt still carries that outboard load. Check
sleeve clamping, preload, fatigue and bending under reversal before
powered testing. Do not assume the sleeve carries the moment without testing. The solver has rigid pins.

One rod including ends and nuts is ≈ 98 g. Four use 1.872 m of tube before
kerf. Two VXB packs at the observed $19.99 price total **$39.98** before
shipping and tax. The second pair adds one pack and 0.936 m of tube at
this cut length. Budget separately for four crank shoulder bolts, two M6
fork bolts, locknuts, sleeves, shims, jam nuts, LH tap, bridge and sheet
work. The [shoulder stacks](arm.md#brackets-and-assembly)
use six journal discs and two crank discs including the shim. At the
rough $3–15 per flat part these eight pieces could cost $24–120. Confirm
pricing and availability for the 4 mm and 0.8 mm stock separately.

## Verification and limits

Run `uv run main cad` to check local clearances at 0.25° steps and regenerate
the BOM, CAD script and DXFs. The check uses separating axes, a full-roll
envelope for the yoke and tube, and the mirrored side of the linkage.
The CAD command also screens the full-roll envelope against the balance
routes at 1° lift and flexion intervals, enclosing the independent slide
ranges. See [drive packaging and close-in reach](roll.md).

The outer (B) rod eyes lie in the plane of the turret's side plates: each
eye's ball spans 58.35 to 67.35 mm from the midplane, the −y plate 62.04 to
66.80 mm and the +y plate 61.99 to 66.75 mm. The eye clears the plate by radius alone, 63.5 − 9 − 52.7 = 1.8 mm
to the circular motor pad, so the 63.5 mm crank radius is what keeps the
stack short. Below the motor the pad narrows to the 76 mm leg, and the
eye runs into that neck when B points more than about 42° below
horizontal. B points `lift − flexion + 72°`. The simulator limits crank
elevation to −98° (B at −26°), and the sweep checks this boundary.
The bridge screws are countersunk
so the crank's flush outer faces pass at least 4.1 mm under the motor screw heads;
proud heads would collide. On the lift side the 6708 stops 7.45 mm short
of the motor boss. This leaves room for bend error, disc thickness
variation, runout or flexure, but check the actual gaps on both sides
through travel.

| Nominal sampled check | Gap (mm) |
|---|---:|
| Rod hardware to crank plate | 1.23 |
| A eye to base over lift travel | 3.70 |
| B eye to turret side | 1.80 |
| Fork to fixed ear | 1.60 |
| Fork to elbow clamp hardware | 2.30 |
| A / B rods to elbow axle assembly | 2.38 / 23.88 |
| A / B rods allowing ±0.175 mm fork travel | 2.21 / 23.70 |
| Fork to fixed ear allowing ±0.175 mm fork travel | 1.43 |
| B rod to turret side | 3.14 |
| Rod to opposite pins | 1.23 |
| Fork tie sleeve to metal core | 4.15 |
| Inner roll drive to upper arm | 1.80 |
| Rod to roll mount through slot travel | 1.03 |
| Rod to roll mount including elbow float | 1.006 |
| Rod to forearm at full roll | 25.99 |
| Rod to stepped bank envelope | 2.73 |
| Fork tie sleeves to upper arm and clamp hardware | 12.49 |
| Crank outline to base | 6.10 |
| Bridge to shoulder mounts | 4.14 |
| Rod to lift clamp bolts | 6.98 |
| Bridge to lift clamp hardware | 14.27 |
| Bridge to lift parts | 6.95 |
| A pin to lift clamp bolts | 10.44 |
| Bridge to U base | 15.99 |

These are bounds on selected nominal envelopes. The local checks use
vertical lift for the returning forearm. See the [combined fold and slide
screen](balance.md#scope-of-checks) for the new frame. The B rod clearance at the 18° pin phase still
needs a tolerance and deflection budget.
Check fasteners, horn and cable paths, wrist articulation and installation
height. The hand guide assumes tracking. Moving a wrist independently
beside the base can cause contact. The [roll drive](roll.md) still
needs physical interfaces and retention verified.

`uv run main sim --robot arm` defaults to Kamino's LOX backend, which
closes all four rod bodies on the fork in real time; `--solver kamino` is
its exact but slow PADMM backend. Read the rods' summed torque and its
lever-arm split in [rerun](../src/robot/viewer.md). A single rod load
cannot measure elbow torque across this range. Check aggregate torque near
72° and 162° flexion. Individual reactions in redundant rigid constraints
depend on the solver, so the split shown is the minimum-norm one, not a
solver's. The optional Featherstone tree uses lumped masses and the same
split of its crank torque. Neither simulation tests physical interference.

# Four-rod elbow

**Design under review.** The dimensions below are nominal. Resolve the pin
and clearance checks below before ordering production parts.

## Layout

The 510 mm shoulder-to-elbow line stays on the upper-arm tube. In the
extended datum the forearm roll axis runs parallel to it, 60 mm higher.
Positive flexion q folds the forearm down. Opening is 180° − q. Operate
between 5° and 165° opening. The CAD script assembles the joints at zero
flexion first to establish their axes. That construction pose can intersect
the shoulder spool and is outside the operating range.

The 63.5 mm crank and fork holes are identical in side view. From the ray
pointing back along the forearm, measure 20° toward +z for A and 110° for B.
Each has a left and a right rod. Their signed moment arms are
63.5 sin(q + 20°) and 63.5 cos(q + 20°) mm. B crosses dead centre at 70°
flexion, A at 160°. The other pair has full leverage at each crossing.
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
offset is 0.150 mm over 510 mm (≈ 0.017°). The clearance sweep bounds
the tube across that entire offset. Check the physical ball travel,
shoulder stack tolerances and jam nut clearance.

## Axle and core

**Hold fabrication and ordering.** The fixed upper-arm ears support an
8 mm axle alongside the two moving fork bearings. No McMaster-Carr axle
or retention set has been verified. The model reserves 70 mm overall
centred on the joint with Ø13 mm maximum ends. The fork spans 66.7 mm,
leaving only 1.65 mm at each end for retention. The 5.5 mm shoulder bolt
head plus shim would enter the inner rod path. Both ends pass the rods
at dead centre, so include clips, washers, axial float and tolerance in
the envelope. Confirm shaft fit, anti-rotation, race location, endplay
and removal access before finishing the Ø7.8 mm pilots together. CAD uses
pilot diameters and estimates the envelope mass as steel.

Use one [54 mm sleeve](cut-jig.md) per core bolt. Match all four lengths
and check end squareness. Finish the PETG passages to Ø8.14 mm nominal.
Centre the 53.5 mm print between the ears. The 0.25 mm nominal relief
per face keeps preload on the metal. Check for clearance after tightening,
fork parallelism, bearing alignment and core movement under reversal.
The rod stock bore gives M3 about 0.82 mm radial play. Fixture the ears
while tightening and verify the joint resists shear without slip. Resolve
lateral location and roll bearing seats before loading the core.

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

Each ear has a Ø35 mm through-cut centred 34 mm above the pivot. Together
they save about 33 g, keeping the bare lift moment below 7.5 N·m.
The web to the finished Ø16 bearing seat is 8.5 mm. Verify ear stiffness
and fatigue at the cutout and bolt holes before loading.

## Buying and assembly

1. Check the actual [mixed-hand pack](https://vxb.com/products/4-pack-6mm-male-rod-end-bearings-heim-joint-style)
   against the [POS6 dimension table](https://vxb.com/products/pos6-male-rod-end-6mm-right-hand-bearing).
   Confirm **male** M6 × 1 threads, 6 mm bore, 9 mm ball width, 18 mm
   head OD, 36 mm centre to tip and 22 mm threaded length on both hands.
   Weigh a sample. The model assumes 27 g per end.
2. Make four identical 5/16 in OD × 0.065 in wall 6061-T6 tubes. For 15 mm
   nominal engagement per end cut 510 − 2(36 − 15) = **468 mm**. Recalculate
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
   crank turns. The 6808 must run freely on the Ø40 journal.
   Only the six crank screws use 1.5 mm counterbores. The lift screw
   heads clear the tube through the [strap geometry](arm.md#brackets-and-assembly).
   The 16 mm crank and 40 mm lift screws engage 4.0 and 3.45 mm respectively.
   Check actual lengths and usable thread depth before tightening. The
   nominal 5 mm blind hole leaves 1.0 mm on the crank and 1.55 mm on the lift.
4. Fit the fork and offset core. Use the stacks below on **each** side.
   Fork A uses the crank B stack. For fork B trim the plate-side
   sleeve from 30 to 25 mm and the outer sleeve from 9 to 6 mm.
   Keep both faces square and match each pair.
   Stack lengths are in millimetres. Put the half-millimetre
   shims against the ball. The 9 mm inner ball is clamped between the two
   stacks. Check that tightening clamps the ball without binding the housing.
5. Fixture the crank parallel to the forearm at mid travel. Set all four
   eye distances to 510 mm. Turn each tube until its last pin slides in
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
CAD shows the pin shanks as cylinders with flush ends. The elbow axle
and journal bearing envelopes fit the as-cut pilot diameters. Finish the
seats before assembly as described in [arm.md](arm.md).

## Load and cost estimates

At equal stiffness and no preload the largest individual axial load is
|τ|/(2r), about 118 N at 15 N·m transmitted torque or 173 N at 22 N·m.
The ideal pinned Euler load is ≈ 451 N (69 GPa, 510 mm column). Include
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
envelope for the yoke and servo boxes, and the mirrored side of the linkage.
The servo faces are 56.1 mm from the tube axis and 250 mm from the elbow
along the forearm. A closer station can hit the upper arm at full fold.

The outer (B) rod eyes lie in the plane of the turret's side plates: each
eye's ball spans 58.35 to 67.35 mm from the midplane, the −y plate 62.04 to
66.80 mm and the +y plate 61.99 to 66.75 mm. The eye clears the plate by radius alone, 63.5 − 9 − 52.7 = 1.8 mm
to the circular motor pad, so the 63.5 mm crank radius is what keeps the
stack short. Below the motor the pad narrows to the 76 mm leg, and the
eye runs into that neck when B points more than about 42° below
horizontal. B points `lift − flexion + 70°`, so the spec stops the crank
at a forearm elevation of −108° (B at −38°, 3.0 mm from the leg); the
simulator enforces it as a stop and the sweep checks it. Straight down
and 18° past it are still reachable. The bridge screws are countersunk
so the crank's flush outer faces pass at least 4.1 mm under the motor screw heads;
proud heads would collide. On the lift side the 6808 stops 6.45 mm short
of the motor boss. This leaves room for bend error, disc thickness
variation, runout or flexure, but check the actual gaps on both sides
through travel.

| Nominal sampled check | Gap (mm) |
|---|---:|
| Rod hardware to crank plate | 1.23 |
| Rod to rolling forearm | 1.44 |
| Rod eye to base at 120° lift | 1.48 |
| Rolled yoke to pan at 67° lift | 1.58 |
| B eye to turret side | 1.80 |
| Fork to fixed ear | 1.60 |
| Fork to elbow clamp hardware | 7.98 |
| Rod to elbow axle ends | 2.38 |
| Servo body to forearm tube | 2.05 |
| B rod to turret side | 2.86 |
| Rod to opposite pins | 1.23 |
| Fork tie sleeve to printed core | 1.03 |
| Fork tie sleeves to upper arm and clamp hardware | 13.40 |
| Servo roll envelope to upper arm | 3.32 |
| Crank outline to base, lowest pad over travel | 3.88 |
| Bridge to shoulder mounts | 4.14 |
| Rod to lift clamp bolts | 6.98 |
| Bridge to lift clamp hardware | 14.27 |
| Bridge to lift parts | 7.59 |
| A pin to lift clamp bolts | 10.16 |
| Bridge to U base | 15.99 |

At 120° lift and 15° flexion the A eye hangs below the bridge and
crank. The hinge is 73.737 mm above the U floor and the eye needs
63.5 cos(5°) + 9 ≈ 72.26 mm. Its clearance sets the height of the U.

At 67° lift the crank stop first allows 175° flexion. The yoke's rounded
tip can pass the pan at any roll. Its wrist centre is 79.08 mm forward,
the tip fits within a 29.00 mm radius, and the motor radius is 48.5 mm.
A square box around the tip overstates its reach in this pose.

These are bounds on selected nominal envelopes. Check actual fasteners,
housing details, tolerances, horn and cable paths and flexure. The CAD
command checks returning forearm clearance at vertical lift. A separate
sweep at 1° lift increments from −47° to 120° and 0.25° flexion steps
gave at least 1.22 mm for all checked pairs. Wrist articulation,
hand, work surface and combinations of shoulder and wrist angles still
need a workspace review. The prototype hand housing overlaps the wrist carrier and both
yoke ears. **Do not fold at arbitrary lift angles.** Without the crank
stop, the rods cross the turret base at −20° lift and 160° flexion.
At 175° flexion and 36° lift the returning forearm reaches the pan motor
and the base. The local checks do not enforce workspace limits.
The printed core and sockets are mass and envelope models. Verify bearing pockets and mounting details separately.

`uv run main sim --robot arm` defaults to Kamino's LOX backend, which
closes all four rod bodies on the fork in real time; `--solver kamino` is
its exact but slow PADMM backend. Read the rods' summed torque and its
lever-arm split in [rerun](../src/robot/viewer.md). A single rod load
cannot measure elbow torque across this range. Check aggregate torque near
70° and 160° flexion. Individual reactions in redundant rigid constraints
depend on the solver, so the split shown is the minimum-norm one, not a
solver's. The optional Featherstone tree uses lumped masses and the same
split of its crank torque. Neither simulation tests physical interference.

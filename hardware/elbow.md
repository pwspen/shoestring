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

The 65 mm crank and fork holes are identical in side view. From the ray
pointing back along the forearm, measure 20° toward +z for A and 110° for B.
Each has a left and a right rod. Their signed moment arms are
65 sin(q + 20°) and 65 cos(q + 20°) mm. B crosses dead centre at 70°
flexion, A at 160°. The other pair has full leverage at each crossing.
Symmetry cancels side moments only when opposite sides share load equally.

The shoulder plates have one rod on each face. At the elbow **both rods
must be outside each ear**. A rod between the ears would pass through
the elbow axle at dead centre. The rear lug and the raised lug share one
ear profile. The inner rod misses the outer lug spacer on the return
stroke. Nominal transverse centres from the midplane are

| Pair | Crank (mm) | Fork (mm) | Crank pin faces |
|---|---:|---:|---|
| A | 43.000 | 43.025 | inward |
| B | 64.350 | 64.525 | outward |

The CAD and solver place the balls at their individual centres and
approximate the tube as parallel to the upper arm. The largest lateral
offset is 0.175 mm over 510 mm (≈ 0.020°). Check the
physical ball travel, shoulder stack tolerances and jam nut clearance.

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
   Tie the plates with three 100 mm M6 standoffs at 220°, 265° and 310°
   from forward in side view, with 12 mm countersunk screws flush in the
   plates' outer faces: proud heads would hit the motor screw heads as the
   crank turns. The 6808 must run freely on the Ø40 journal.
   The twelve output screw heads sit in 1.5 mm counterbores in the crank
   and the +y shoulder plate, no spacers. The 16 mm crank and 40 mm lift
   screws engage 4.0 and 3.4 mm respectively. Check the actual lengths and
   usable thread depth before tightening. The nominal 5 mm blind hole
   leaves 1.0 mm on the crank and 1.6 mm on the lift.
4. Fit the fork and offset core. Use the stacks below on **each** side.
   Values are millimetres along the 6 mm shoulder. Put the half-millimetre
   shims against the ball. The 9 mm inner ball is clamped between the two
   stacks. Check that tightening clamps the ball without binding the housing.
5. Fixture the crank parallel to the forearm at mid travel. Set all four
   eye distances to 510 mm. Turn each tube until its last pin slides in
   freely, then hold the tube and tighten both jam nuts. One revolution
   changes the span by 2 mm. Recheck each pin for preload and sweep by
   hand unloaded through both crossings. Binding or a pin that needs force
   means the linkage needs adjustment.

| Position | Plate to ball | Ball to head | Shoulder length |
|---|---:|---:|---:|
| Crank A | 2 + 0.5 | 0.5 | 12 |
| Crank B | 3 + 0.5 | 3 + 0.5 | 16 |
| Fork A | 9 | 2 | 20 |
| Fork B | 30 + 0.5 | 0.5 | 40 |

**Thread tips must finish flush** where they face a passing rod. The
catalogue shoulder bolt has 9.5 mm of M5 thread in 6.35 mm plate.
Source a suitable short thread or finish it flush and check engagement.
The nominal 3.15 mm protrusion can foul the A rod at the B crank pin.
CAD shows the pin shanks as cylinders with flush ends. The elbow axle
and journal bearing envelopes fit the as-cut pilot diameters. Finish the
seats before assembly as described in [arm.md](arm.md).

## Load and cost estimates

At equal stiffness and no preload the largest individual axial load is
|τ|/(2r), about 115 N at 15 N·m transmitted torque or 169 N at 22 N·m.
The ideal pinned Euler load is ≈ 451 N (69 GPa, 510 mm column). Include
spring and dynamic torque, misalignment and preload when sizing. Motor
torque alone does not bound the internal load.

**The long fork B pin needs a strength check.** A 35 mm cantilever carrying
115 N gives 4.04 N·m at the ear, about 190 MPa nominal bending on a bare
6 mm shank. At an unsupported 4 mm thread root the same calculation gives
≈ 640 MPa. Verify sleeve clamping, preload, aluminium thread strength,
fatigue and bending under reversal before powered testing. Do not assume
the sleeve carries the moment without testing. The solver has rigid pins.

One rod including ends and nuts is ≈ 98 g. Four use 1.872 m of tube before
kerf. Two VXB packs at the observed $19.99 price total **$39.98** before
shipping and tax. The second pair adds one pack and 0.936 m of tube at
this cut length. Budget separately for eight shoulder bolts, sleeves,
shims, jam nuts, LH tap, bridge and sheet work. The [shoulder stacks](arm.md#brackets-and-assembly)
use five journal discs and two crank discs including the shim. At the
rough $3–15 per flat part these seven pieces could cost $21–105. Confirm
pricing and availability for the 0.8 mm shim stock separately.

## Verification and limits

Run `uv run main cad` to check local clearances at 0.25° steps and regenerate
the BOM, CAD script and DXFs. The check uses separating axes, a full-roll
envelope for the yoke and servo boxes, and the mirrored side of the linkage.
The servo faces are 56.1 mm from the tube axis and 250 mm from the elbow
along the forearm. A closer station can hit the upper arm at full fold.

The outer (B) rod eyes lie in the plane of the turret's side plates: each
eye's ball spans 59.85 to 68.85 mm from the midplane, the plate 63.54 to
68.3 mm. The eye clears the plate by radius alone, 65 − 9 − 52.7 = 3.3 mm
to the circular motor pad, so the 65 mm crank radius is what keeps the
stack short. Below the motor the pad narrows to the 76 mm leg, and the
eye runs into that neck when B points more than about 44° below
horizontal. B points `lift − flexion + 70°`, so the spec stops the crank
at a forearm elevation of −108° (B at −38°, 4.2 mm from the leg); the
simulator enforces it as a stop and the sweep checks it. Straight down
and 18° past it are still reachable. The bridge screws are countersunk
so the crank's flush outer faces pass 4.2 mm under the motor screw heads;
proud heads would collide. On the lift side the 6808 stops 6.5 mm short
of the motor boss. This leaves room for bend error, disc thickness
variation, runout or flexure, but check the actual gaps on both sides
through travel.

| Nominal sampled check | Gap (mm) |
|---|---:|
| Rod hardware to crank plate | 1.23 |
| Rod eye to base at 120° lift | 1.48 |
| Crank outline to base, lowest vertex over travel | 1.52 |
| Fork edge to strap | 1.55 |
| Rod to rolling forearm | 1.57 |
| Servo body to forearm tube | 2.05 |
| Rod to opposite pins | 3.03 |
| B eye to turret side | 3.30 |
| Servo roll envelope to upper arm | 3.32 |
| Rod to elbow through-pin | 3.51 |
| Bridge to shoulder mounts | 4.19 |
| B rod to turret side | 4.31 |
| Bridge to lift parts | 6.28 |

These are bounds on selected nominal envelopes. Check actual fasteners,
housing details, tolerances, horn and cable paths and flexure. The base
check for the returning forearm uses vertical lift. Wrist articulation,
hand, work surface and combinations of shoulder and wrist angles still
need a workspace review. SolidCraft spot checks at 120° lift and 70°, 120°,
160° and 175° flexion found no elbow drive collisions with the U or motor housings.
The hand placeholder overlaps the wrist carrier and both yoke ears.
**Do not fold at arbitrary lift angles.** SolidCraft confirmed both B tubes
cross the horizontal turret base at −20° lift and 160° flexion.
With 175° flexion and about
36° lift the returning forearm intersected the pan motor and the wrist
intersected the base. The local checks do not enforce workspace limits.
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

# Two-joint bench finger

**HOLD fabrication and powered closure.** This is an isolated thumb mechanism.
The installed [split-pad hand](fingers.md), pads, simulation and BOM stay unchanged.

Run `mise run hand` and inspect `build/hand/finger/report.md`. The fixture
uses the active arm for upstream losses (default split, `ROBOT_SPLIT=0` for
Standard). The original hand study keeps its existing baseline.

- Start with `section.glb` viewed from +Z. The upper structure is removed
  to show the yellow cord, teal saddles and orange wire. Both springs
  are retained for context. The yellow cylinder reserves knot space.
- `root-stack.glb` separates the pivot components along the axle for
  inspection. The two red dowels stay with the outer fork plates.
- `open.glb`, `pinch.glb`, `fist.glb`, `root-blocked-open.glb` and
  `tip-blocked-straight.glb` are assembled poses in metres. The bench
  frame has X along the straight finger and Y toward the grasp. The
  root runs from −50° to +45° in this frame and the bend from 0° to 75°.

## Why paired springs

The original 1 mm wire gives about 1.98 and 2.38 GPa estimated peak
bending stress at thumb preload. Larger single coils reduce stress,
but overrun the original 8.5 mm recess by 3.55 and 1.15 mm and exceed
its 9 mm bore. Two mirrored coils let the cord run on centre and share
the torque. Each side gets a new 7.5 mm bay. The trade is **28.2 mm**
across the head and collar against **21.6 mm** finger spacing. This
would overlap an adjacent finger by 6.6 mm at aligned pins.

Each spring takes half the joint rate and preload. Estimate active turns
from E d⁴/(64 D k) per spring. Add preload and travel in revolutions,
hold circumferential wire length constant and estimate packed length as
one more wire diameter than the wound turns occupy. The displayed helix
spreads the turns over the available axial span. Peak stress uses inner
fibre correction (4C²−C−1)/(4C(C−1)) at the contracted spring index C.
The paired root and tip reach about 1.49 and 1.38 GPa. These are demands.
Supplier fatigue data, tolerances, end bend radii, leg compliance and
residual stress remain unresolved. The legs have idealized axial bends.

## Tendon and load screen

A straight bore connects two reverse saddles between the joints. Each
saddle and drum has a 5 mm working radius plus 1 mm to the cord centre.
Internal common tangents set the contact points. Each hinge retains wrap
of twice the guide angle minus the local curl. The tightest case leaves
about 6° at the distal drum. The constant 6 mm moment arms follow from
differentiating these lengths. Test the proposed minimum bend with actual
cord, especially for reverse bending and unseating under slack.

The extra arcs cost friction. The report applies exp(μ × absolute wrap)
to the whole internal path and the worst sampled housing multiplier.
It uses the larger spring-equivalent tension for winding and the smaller
for release. This brackets the sliding demand conservatively under the
assumed coefficient. Actual slip depends on where the load acts.
The pair extrapolates two equal branches at the existing lower preload.
Blocked cases impose the pose and exclude object loads. The screen
omits seating, knots, stretch, bearing losses and the transition from
the hand outlet to the straight bench inlet.

With μ = 0.08 the split pair pinch estimate reaches 90 N against 78.5 N
available. Both channels can fall below the sensing floor on release.
Measure losses and consider rolling guides or reduced wrap before
selecting springs. Do not use this estimate as a grasp rating.

The 1° grid checks opposite end envelopes for every angle pair and
local guide separation at each joint independently. Round envelopes
include the guard and cord radius. Other rows bound the fixed stack
and worst wound state. Each hinge also sweeps the actual solids every
degree on one mirrored side, including the wire, guide surfaces, curved
stop slot and local cord. The five named poses check all solid pairs
by intersection volume. These nominal checks omit tolerances, deflection,
assembly paths, pads, neighboring fingers and intermediate whole-finger mesh collisions.

## Proposed dry assembly and bench checks

1. Confirm wire hand, allowable stress, seating and preload with a
   supplier. Resolve plate and guide bonding, stop dowel fits and
   retention forces first. The collar represents a push-on retainer.
   The model gives its occupied space and nominal bore only.
2. Lay the cord between the side plates before closing the guides.
   Feed it through the central bridge and anchor bore. Seat a stopper
   in the open Ø5 mm nose pocket. Verify pull-through resistance,
   edge finish and access for replacement.
3. On a captive mandrel, fit the drum, inner cheeks, spacer bosses and
   opposite-hand coils. Engage each inner leg in its radial slot.
   Hold both links at the opening stop. Wind each spring in its
   tightening direction by the report preload angle and capture the
   outer leg in its fork slot. Fit the dowels through the curved tracks.
4. Exchange mandrel for headed pin and secure the collar. Verify free
   rotation without axial clamp, leg engagement at both limits and
   stop contact before any coil bind. Check the 0.7 mm stop slot rim
   and thin tunnel walls for load capacity.
5. After review, use a guarded manual fixture and spring scale. Measure
   torque versus angle on each hinge, then pull and release through
   all five poses. Record hysteresis, slack, spring set, wear and
   passive return. Repeat with the wrist housing at its worst bends
   and check both sensing and continuous load margins before integration.

# Metal elbow and forearm roll

**Hold ordering and fabrication.** The roll axis is 90 mm above the
elbow pivot. Keep the 63.5 mm crank radius and 54 mm fork spacing.
Mount the rear transverse plate with its long end up. The pinion runs
55.82 mm above the shaft, with the servo case above the fork ears.
The same saddle below the axis would overlap the upper-arm envelope by
15.18 mm. Check connector access, belt support and the free length of
this projecting plate before loading.

The fork with drive weighs an estimated 754 g. The saddle reaches 185.1 mm
above the pivot. The rotating [bank](bank.md) is bounded at 167 mm before the radial reserve.
The [balance](balance.md) remains essential even for unloaded holds.

## Metal load path

The rotating forearm tube runs from the base of the six-station bank
at −90 mm to the wrist entrance at +496.6 mm. The tube bears on two
0.95 mm thick, 6 mm wide wraps of steel shim stock in 6708 bearings
(40 × 50 × 6 mm). Use laser through-cuts only in the two 6.35 mm tabbed
fork plates. The Ø50 openings are centred 6.675 and 37.325 mm forward
of the elbow. Use clearance holes with through-bolts and locknuts for the
servo straps. The M4 × 55 target leaves 0.9 mm total for pads after
35 mm of case, two 6.35 mm plates, a 5 mm nyloc and two projecting threads.
Check the actual stack, nut space and socket head access on a mockup.
The wraps and inner races rotate with the tube. The mass estimate lumps
each complete bearing on the fork. Verify shim stock, seam, bonding,
laser tolerance, axial retention, runout and the thin lands (1 mm minimum).
If the laser fit fails, develop a separate stock or printed carrier.

A 1 kg payload 150 mm beyond the wrist with a horizontal forearm adds
6.39 N·m about the bearing midpoint. At 30.65 mm spacing this alone
adds about 208 N of opposing reaction at each bearing, before direct
shear, self-weight, belt tension or shock. Verify the plate lands,
bearings and tube with those loads combined.

The two wrist ears pinch the outside of the tube. Their three M3 × 55
bolt axes alternate 22.2 mm above and below the centre. Use no transverse
sleeves or holes in this tube. Verify slip, wall buckling and local
contact stress before selecting preload. The bank fit check passes a
coaxial Ø34 mm gauge through the outlet, tube and all surrounding hardware
to the wrist entrance. The gauge is rotationally symmetric, so the same
result holds throughout ±76°. The tube ID is nominally 36.322 mm. Check
the physical bore under clamp load and develop the guides beyond it.

## Drive and sensing

The C047 [12 V datasheet](datasheets/sts3215-c047-12v-feetech.pdf) pp. 3–4
gives 0.981 N·m rated, 2.94 stall, 45 rpm unloaded and 360° command span.
Page 6 puts the 25T spline 12.5 from the end. Verify the case and connector
against the two saddle straps. The model uses the nominal case box.
The nominal 24/48 tooth 3M pair and 222 × 9 belt need 55.82 centre spacing
and wrap 10.4 teeth on the pinion. This gives 135°/s unloaded and about
1.77 N·m rated at an assumed 90% efficiency. At 82° wrist bend, a kilogram
150 mm from the wrist costs up to 1.46 N·m plus hand weight and friction.
Verify thermals and holding current. Stall torque is brief.

Reserve ±12° output spring deflection and 2° additional margin per end.
The commanded range is **±76°**. The horn needs at most 176° each way.
At 24 N·m/rad the simulated torque cap is 5.03 N·m at the mechanical stop.
The elastic element acts only in torsion. Bending bypasses the belt.
Target a floating output pulley with opposing preloaded steel springs
against a tube-mounted dog with separate stops. The 10 mm annular
cassette reserves space for compliance and relative sensing. Develop
the springs, lever arms, stops and off-axis sensor together. Nothing may
project into the tube.

### Stock transmission candidates

- One [B&B 24-3M09M6FA6](https://www.bbman.com/catalog/product/24-3m09m6fa6)
  flanged pinion, Ø6 finished bore, 12.8 face and Ø26 flange.
- One [B&B 222-3M-09](https://www.bbman.com/catalog/product/222-3m-09)
  HTD belt, 74 teeth, 9 wide. Keep the pitch family matched.
- The C047's matching horn drives a Ø6 round shaft via a coupling.
  Two 626 bearings (6 × 19 × 6) carry belt load in an outboard carrier.
  CAD reserves a 36 mm shaft, both bearings and an estimated 8 mm hub
  depth. Verify the actual hub, shaft retention and set-screw grip.
  Only 6.5 mm separates the servo case from the pinion flange. Check the
  spline projection, coupling and connectors before designing the carrier.
- The default bank needs an annular 48T output with Ø40 clearance.
  The printed pulley and spring carrier are provisional. Check tooth
  strength, bearing support and torque transfer before selecting parts.
  Even with the bank hidden, keep that envelope for mass comparisons.
  For a bare-arm study only, set `[bank] enabled = false` and
  `[arm] roll_stub = true` to try the [B&B 48-3M09M6A8](https://www.bbman.com/catalog/product/48-3m09m6a8)
  with Ø8 finished bore and 12.7 face on its own floating stub.
  That legacy shaft and plug assembly blocks the tendon path.

**Hold fabrication.** Check the carrier-to-fork attachment, coupling,
axial retention, bearing loads and belt tension adjustment. The 10 mm
spring cassette, stops and sensor are envelopes. The coupling, carrier
and output bearing are absent from the mass model. Rerun the sweep with
these parts before cutting plates. Only 2.92 mm remains radially from
the driven bore to the pitch circle before tooth depth and support.

## Close-in work

Keep the 523 mm wrist station. The through-tube cut is 586.6 mm.
The [fit report](bank.md#what-the-checks-cover) screens the rear bank
through full roll. The wiring loops, fabrication errors and deflection
need separate clearance checks.

The two-finger claw can reach a vertical closed grasp 143.3 mm from
the pan axis at ground disc height. The sampled solution uses 92.34°
lift, 174° fold and −8.34° wrist pitch. At 25 mm higher the closest
radius is 136.5 mm. The tripod wrist has a separate, shorter sweep.

**Deep fold is a guided pose.** The [crank stop](balance.md#independent-stops)
requires at least 79° lift for a 174° command. From 139° to 154° of fold
the simulator progressively narrows both roll ranges to zero and the wrist
pitch range to the downward angle (fold − lift − 90°). The gripper stays
independent. The unrestricted hand envelope overlaps the base on deep
folds. The [clearance checks](elbow.md#verification-and-limits) assume
tracking, with no allowance for lag, spring deflection or a held object.
Folding at lower lift can put fingertips below bench level. Establish
table clearance, verify actual wrist alignment before entering the fold
and brake before the cushions. A command limit alone cannot enforce these
conditions on hardware.

The housing starts 18 mm past the pitch centre and has 22 mm available.
Verify its attachment, the pitch carrier and jaw travel before fabrication.


## Rear servo study

Run `uv run main cad --rear` to compare the two roll motor locations and
generate `build/rear.json` for SolidCraft. Dimensions are in the
`[rear]` table of arm.toml. **Packaging only.** The study has a 180° CAD
limit and omits the two small stop ties, dogs, pads and flared stop faces.
All four drive rods remain. The standard CAD and simulator use the same
tapered upper-arm ears and omit the same stop hardware. The comparison keeps its original 510 mm upper link and
15–180° study limits.

| Nominal model | Standard | Rear, motor inside | Rear, motor above |
|---|---:|---:|---:|
| Axis separation (mm) | 90 | 117 | 117 |
| Fixed height above pivot (mm) | 185.1 | 153.6 | 212.1 |
| Ear length × height (mm) | 125 × 134 | 93 × 165 | 93 × 165 |
| Both moving ears (g) | 360 | 358 | 358 |
| Fork assembly (g) | 754 | 749 | 749 |
| Drive to upper arm (mm) | 40.83 | 2.68 | 63.83 |
| Drive to rod cross-sleeve (mm) | 5.80 | 3.30 | 18.67 |

The inside position fits below the tube between the bearings and avoids
the extra height above. The 523 mm wrist station stays put. A single
676.6 mm tube starts 180 mm behind the pivot. The three rotating servos
sit 150 mm behind it with outward Ø40 × 24 mm drum and support envelopes
at 30 g each. The [benchmark](../BENCHMARK.md) counts these mockups in Rear and the
six-station bank in Standard, giving 7.73 and 8.34 kg of moving mass respectively.
The pack sweeps an 82.6 mm radius, reaching 199.6 mm above the pivot.
The highest point of the complete sweep barely changes. The gain is in
the fork and the space along the working side of the tube.

**Upper-arm clamp.** Cut the study tube to 537 mm or the standard tube to 557 mm. Its end is 6 mm from
the hinge centre, leaving 2 mm to the finished Ø8 shaft. Both fixed
6.35 mm ears taper on common tangents from a Ø38.1 boss at the axle
to a Ø13.2 pad around the last bolt. This removes the narrow neck at
the hinge. The wider ears and tube extension add about 45 g together.
Check the shaft fit, hole bearing stress and fatigue before fabrication.

Drill 21, 39 and 57 mm from this end (27, 45 and 63 mm from the pivot).
Keep the same three through-bolts and crush sleeves. The wrist jig's
9 mm first station would foul the moving fork. The nearest nut now has
1.93 mm nominal clearance in the study through the fold. Allow for cut and hole
tolerances, fastener projection and flex under load.

**What limits the fold.** Centre the rolls and guide the hand down over
140–155° of fold in the study, with its historical guide. At 180° the guided hand to deck bound is −0.50 mm at
112 mm offset, +0.49 at 113, +2.47 at 115 and +4.45 at 117. Choose 117
to keep about 4 mm nominal. A 0.25° lift/fold sweep with the servo pack
bounded at all rolls leaves 31.56 mm to the return axle, including high
reach. The local rod to forearm bound is 9.0 mm.

Both motor placements give the same hand path. At 180.5° the guided
deck bound drops to 0.04 mm. With the crank at −98° and the fingers
closed, the jaw mesh clears the ground disc at 180.57° and intersects
it at 180.58°. This is a contact example, not allowable overtravel.
A wider work surface can meet the fingers sooner. Restore stops, allow
for braking and compliance, and verify the guide before hardware use.

**Unresolved interfaces**

- The 40 × 52 × 7 mm 6808s sit 45.175 mm apart in tabbed plates.
  The 0.95 mm radial sleeves represent the fit to the 38.1 mm tube.
  Prove the seats, retention, concentricity and tube resistance to crushing.
  The thin stock and narrow lands around the bearings need review.
- The 48T annular pulley has only 3.87 mm between the tube and pitch
  circle before teeth and support. The spring ring, relative sensing,
  independent pinion support and axial capture are envelope reservations.
- The collar represents the saddle interface. Fastening and connector
  access are open. A 36.3 mm bore cannot directly admit the two parallel
  tangents of a 40 mm capstan. Design the redirects and check the wrist
  clamp sleeves before counting on internal tendon routing.
- At neutral wrist the mounted lift amplitude drops to 9.73 N·m and the
  crank terms to 1.09 cos(φ) − 1.58 sin(φ) N·m with the motor inside.
  Retune the springs and eye phase before adopting the layout.

# Metal elbow and forearm roll

**Hold orders, cutting and powered use.** The compact CAD trial moves the
C047 sideways between the 54 mm fork ears. It keeps the 90 mm axis offset,
63.5 mm crank and the through-tube. Run `uv run main cad` for the fit and
load report in `build/roll.md`, shopping targets in `build/fasteners.md`,
plate DXFs and five **HOLD** fit samples in `build/prints`. Dimensions below
are in mm. Set `[compact] enabled = false` to reproduce the raised reference.

| Drive | Centres | Root wall outside Ø40 | Consequence |
|---|---:|---:|---|
| Raised 24/48, 222 belt | 55.82 | 1.29 | High straps and an unresolved bearing carrier |
| Inner 25/50, 216 belt | 50.33 | 2.24 | Same 2:1 ratio, 10.59 teeth engaged and room for the web |

Walls assume 1.63 from pitch to root. The old saddle would overlap the
upper arm by 15.18 if simply flipped. The new web shares one printed cradle
with the case and tension mount. Fixed height drops from 185.1 to 122.6
above the elbow. The rotating [bank](bank.md) still reaches 167 before
reserve. The fork weighs 713 g. Fork and forearm together save 27.8 g
despite adding the coupling and carrier omitted from the raised model.

The mount goes from 16 pieces to 11, dropping the straps, pads, M4 × 55
bolts and nuts. Count 40 vs 35 pieces for the drive with common functions
included and the coupling as one assembly. Budget $113.49 vs $104.72,
using the same print allowance, belt allowance and output hardware. The
raised carrier has no separate price or count. Only pulley and belt have
supplier price references. Edit the estimates in `catalog.toml`. These
exclude finishing, tools, labour, shipping and tax. A special coupling or
spring order could erase the savings.

## Metal load path

The two-finger reference tube runs from −90 at the bank to +496.6 at the wrist entrance.
Two 6708s (40 × 50 × 6) sit at +6.675 and +37.325 in identical tabbed
6.35 transverse plates. Cut Ø49.8 pilots, fixture together and finish
to the proposed Ø50 H7 seats. Check the 1 mm minimum lands, tab fit,
coaxiality and race distortion. Each centred bearing is recessed 0.175.
Trial a removable retaining compound on the outer rings. Verify bond gaps,
strength and release method before selecting a compound.

Wrap two 0.95 × 6 steel strips around the Ø38.1 tube to reach nominal Ø40.
Fit to the measured tube and races. Allow for seams, bondline, roundness
and thermal growth. Bond the wraps and inner races. Two bonded Ø42 × 3
collars between the plates back up the inner races with 0.25 clearance
each. Check that they bear only on the inner rings and miss the shields.
There is no positive mechanical backup for a failed outer bond. Test axial
pullout and drift in both directions. CAD assigns bearing mass to the fork.

A horizontal 1 kg load 150 beyond the wrist adds 6.39 N·m about the
bearing midpoint. At 30.65 spacing that is a 208 N reaction couple.
The belt can add about 266 N at the rear bearing before direct shear,
self-weight and impact. Check static rating, plate flex and local tube
stress. Bending goes through the tube and seats.

The two-finger wrist ears pinch the tube with three alternating
M3 × 55 axes at ±22.2. Keep fasteners outside the tube. Check slip, local contact stress,
buckling and ovalisation under clamp load before selecting preload.

For the two-finger reference, a coaxial Ø34 gauge passes from the bank
through the nominal Ø36.322 bore to the wrist entrance throughout ±76°
by symmetry. Verify the bore under load. The [six-line wrist](wide-wrist.md)
uses a 552.5 mm tube ending 60.5 mm behind pitch. A split collar clamps
the end cap to the tube. Check the six line passages separately with
the cap installed.

## Drive and sensing

The [C047 data](datasheets/sts3215-c047-12v-feetech.pdf) give 0.981 N·m
rated, 2.94 stall, 45 rpm unloaded and 360° command span. At 90% efficiency
the drive gives 1.77 N·m rated and 135°/s unloaded. A kilogram 150 beyond
an 82° bent wrist can demand 1.46 N·m before hand weight and friction.
Allow ±76° commanded roll, ±12° spring travel and 2° output reserve.
The motor needs ±176°. Verify current and temperature under sustained load.

### Stock transmission candidates

- B&B 25-3M09M8FA6, the 8 mm bore of the
  [25-3M09M6FA6](https://www.bbman.com/catalog/product/25-3m09m6fa6)
  flanged pinion (**HOLD** verify B&B's bore code and price), with
  [216-3M-09](https://www.bbman.com/catalog/product/216-3m-09)
  72-tooth, 9 wide belt. Check the assumed hub length, flange spacing,
  tooth form and retention against samples. Qualify torque transfer on the
  round shaft independently of any supplied set screws.
- A ground Ø8 × 38 jackshaft runs in two adjacent 688s in the rear web,
  cut from the same Ø8 g6 bar as the elbow shaft, so the arm has one
  small-shaft bearing beside the 625 (same 16 mm housing) and no 626.
  The 25T spline to Ø8 flexible coupling should transmit torque while
  the two bearings take radial load. Its halves and spider are envelopes.
  6.5 shaft engagement is available. A cylindrical bond would need
  4.5 MPa mean shear at stall. The narrower pair raises the near bearing
  reaction to 445 N at 100 N belt pull against the 688's estimated 600 N
  static rating, while shaft bending falls to 34 MPa. Qualify the hub,
  shaft retention, coupling misalignment, spline screw and extraction
  method on the bench.
- The 50T output has a trial rounded tooth profile. Check mesh with a
  belt coupon, print shrinkage, tooth shear and the thin root before loading.
  A split Ø38.3 × Ø40 × 12.7 liner bonded in the wheel runs on the tube
  with 0.10 radial clearance. Select a low-friction grade and check wear
  and bearing pressure. Mass uses a urethane proxy. A third identical
  collar and the cage bound the wheel with 0.35 end play each side.
  Check rubbing, runout and bond slip under combined belt and spring load.

**Belt limit.** At 50 N initial tension per span, rated torque leaves
8.9 N slack-side tension. Stall and the 5.03 N·m spring target exceed
this model. Keeping both spans taut at the target could put over 1041 N
on the nearer 688. Do not increase pretension based on this estimate.
Measure tension and slip, confirm belt and bearing ratings, web stiffness
and shaft bending, then establish a safe current limit. At 100 N radial
load even sliding alone needs 125 N per mounting screw at friction 0.2.
Verify moments, creep and tapped thread pullout separately.

### Spring pack and sensor

On the bank side of the belt, two integral paddles load opposing pairs
of steel compression springs at radius 25. The Ø73.4 × 10 cage and lid
are fixed to the tube. Target four Ø8.5 springs with 1.25 wire, 24 free
length, 18 installed, 10.9 maximum solid height and 9.6 N/mm each.
This gives 24 N·m/rad near zero. At ±12° the centreline moves 5.31,
leaving 0.69 compression and 1.79 to solid. The paddles clear the pockets
by 0.69 in the sampled sweep. These are guided spring envelopes. Check
tilted end contact, rubbing, buckling, the thin pocket corners, preload
fixture and lid retention. Peak force is 109 N per loaded spring and
estimated corrected shear is 1.30 GPa. Require supplier fatigue and set
data. The cage bond needs 0.22 MPa average torsional shear at target.
Prove peel and slip resistance on coupons. No overload stop is qualified.

The wheel flag carries a Ø5 × 4 axial magnet at radius 27.5. The lid
carries a 10 × 20 × 1.6 differential Hall board. Check a monotonic
11.44 sweep at 1.50 ± 0.35 face gap, including radial play, field range,
temperature, bank interference and calibration under known torque.
CAD reserves the servo plug and a short reader tail. Mock up strain relief,
the flex route to the rotating bank and the stationary lead across full
elbow motion before freezing either board.

### Bench assembly and removal

1. Dry-fit the seats, wraps and collars on a gauge tube. Stage the collars
   between plates before closing the ears. Check axial float and hand
   rotation before bonding. Keep both tube ends accessible.
2. Load the servo into the cradle. Verify the estimated 40 × 20 cover
   pattern and PA2 screw lengths on a sample. A Ø4 bit reaches through
   the web before the shaft is installed. Finish the two transverse
   pilots for M3. Fit the bearings, coupling and pinion with belt slack.
3. From the bank end stage the thrust collar, lined wheel with belt,
   cage over paddles, preloaded springs in a guarded fixture, then lid
   and reader. Clock the magnet at zero. Keep adhesive off running faces.
   Prove the stack and lead route dry before fixing the bonds.
4. Install four kit M3 × 16 screws from the sides before fitting the rods.
   Nominal engagement is 9.65 each end. Move the cradle in the ±1 slots
   to tension without an idler. Check both slot extremes and tracking.
   The belt clears the ear by 1.93. The swept drive clears the upper arm
   by 1.80 and the mount clears the rod by 1.03, or 1.006 including
   elbow float before tolerances and flex. In the fork frame the A rod
   runs from 41.500 ± 0.175 at the crank to a fixed 41.350 at the fork.
   The Ø7.9375 tube stays outside 37.356 and the screw heads reach 36.350.
   This barely meets the 1 mm design screen. Measure it on the loaded
   assembly and trial low heads if needed. Verify tool access, lock and
   witness-mark before fitting rods.
5. For service isolate power, support the arm, remove the bank and
   obstructing rods, unload the belt and restrain the springs. Release
   retention and coupling before pulling the shaft toward the bank.
   The straight shaft path clears the ears. Check actual puller space
   and release temperatures. Belt replacement needs an open tube end
   and may sacrifice bonded collars or the lid. Prove removal on a mockup.

## Close-in work

Keep the 523 mm wrist station. The two-finger reference tube is 586.6 mm.
The [fit report](bank.md#what-the-checks-cover) screens the rear bank
through full roll. The wiring loops, fabrication errors and deflection
need separate clearance checks.

With the [pan pedestal](lift-study.md), the nearest sampled vertical
closed grasp at the model datum (6.35 mm above the bench) is 300.2 mm from the pan axis.
At 61.10° lift, 156.1° fold and +5° wrist pitch the −95° forearm
command limit binds. Raising the work by 25 mm gives 248.6 mm radius.
Raising it by 90 mm restores 143.3 mm at 174° fold. The tripod wrist has a separate, shorter sweep.

**Deep fold is a guided pose.** The [virtual crank limit](balance.md#independent-stops)
requires at least 79° lift for a 174° command. From 139° to 154° of fold
the simulator progressively narrows both roll ranges to zero and the wrist
pitch range to the downward angle (fold − lift − 90°). The gripper stays
independent. The unrestricted hand envelope overlaps the base on deep
folds. The [clearance checks](elbow.md#verification-and-limits) assume
tracking, with no allowance for lag, spring deflection or a held object.
Folding at lower lift can put fingertips below bench level. Establish
table clearance, verify actual wrist alignment before entering the fold
and brake before reaching the limits. A command limit alone cannot enforce these
conditions on hardware.

The housing starts 18 mm past the pitch centre and has 22 mm available.
Verify its attachment, the pitch carrier and jaw travel before fabrication.


## Rear servo study

Run `uv run main cad --rear` to compare the two roll motor locations and
generate `build/rear.json` for SolidCraft. Dimensions are in the
`[rear]` table of arm.toml. **Packaging only.** Both assemblies use tapered
upper-arm ears and all four drive rods. The comparison keeps its original
510 mm upper link and 15–180° study limits.

| Nominal model | Raised reference | Rear, motor inside | Rear, motor above |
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
six-station bank in Standard, giving 7.50 and 8.12 kg of moving mass respectively.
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
140–155° of fold in the study, with its historical guide. The original 117 mm separation allowed about 4 mm to the forward deck extension before it was removed. A 0.25° lift/fold sweep with the servo pack
bounded at all rolls leaves 31.56 mm to the return axle, including high
reach. The local rod to forearm bound is 9.0 mm.

Both motor placements give the same hand path. With the pedestal the
guided through-tube study clears the disc at 180°. Its tube envelope
reaches the frame between 182° and 183°. Keep the existing limits.
A wider work surface can meet the fingers sooner. Integrate travel protection, allow
for braking and compliance, and verify the guide before hardware use.

**Unresolved interfaces**

- The 40 × 50 × 6 mm 6708s sit 45.175 mm apart in tabbed plates.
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

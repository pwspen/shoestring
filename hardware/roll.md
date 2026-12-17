# Metal elbow and forearm roll

**Hold ordering and fabrication.** The roll axis is 90 mm above the
elbow pivot. Keep the 63.5 mm crank radius and 54 mm fork spacing.
Mount the rear transverse plate with its long end up. The pinion runs
55.82 mm above the shaft, with the servo case above the fork ears.
The same saddle below the axis would overlap the upper-arm envelope by
15.18 mm. Check connector access, belt support and the free length of
this projecting plate before loading.

The fork with drive weighs an estimated 872 g. The saddle reaches 185.1 mm
above the pivot. The rotating [bank](bank.md) is bounded at 171 mm.
The [balance](balance.md) remains essential even for unloaded holds.

## Metal load path

Wrist ears → 38.1 mm tube → shimmed aluminium plug → front clamping hub →
12 mm steel shaft → two bought bearing blocks → transverse plates → fork
ears → elbow pin. No new turned shaft, tapped plate edge or precision
bearing seat. The separate [elbow pin and rod holds](elbow.md) remain.

Dimensions below are mm. The goBILDA STEP assemblies give these interfaces.

| Stock part | Interface checked | Remaining checks |
|---|---|---|
| [1622-0032-0012](https://www.gobilda.com/12mm-bore-heavy-duty-flange-mount-bearing-pillow-block/) ×2 | 40 square × 10.5, Ø12 bore, Ø4.3 through on a 32 square, 50 g each | Low head clearance at raised boss, origin of inner race faces, axial retention and load ratings |
| [1310-0016-0012](https://www.gobilda.com/1310-series-hyper-hub-12mm-bore/) ×2 | Ø26 × 20 plus Ø14 × 2 register, Ø12 round clamp, four M4 on a 16 square, 25 g each | Thread depth, clamp slip in bending and torsion, access and shaft fit |
| Ground shaft, 12 × 100 | Nominal stack only | Source a finished length, check actual OD, end chamfers and straightness |

1. Cut the two 6.35 aluminium transverse plates and the slotted ears.
   Have the cutter tap the M4 holes. The blocks bolt to the outside faces,
   bosses out. Ø18 centre holes only clear the shaft. The installed
   bearings replace the proposed loose 6901s to avoid precision machining.
   Trial a tab and slot first. Nominal tabs are 18 high, slots 18.4 × 6.75.
   Check stock thickness and internal corners. Fixture the plates square
   on the shaft between the ears. Match the six fork sleeves. Clamp the
   ears and check for motion or binding under reversal. Clearance tabs
   need positive seating or fitted metal shims before load.
2. From rear to front along the shaft allow 20 hub, 1 shim, 10.5 block,
   37 clear, 10.5 block, 1 shim, 20 hub. The shaft ends flush with the
   flange faces inside the registers. Bearing centres are nominally 47.5
   apart. Select shims on actual inner races and set endplay without
   preloading the bearings. The two clamped hubs provide axial retention.
   Check that the clamp faces cannot rub the seals. Prove pull-off capacity
   and mark for slip. No secondary retention is qualified yet.
3. Stack three Ø35.822 aluminium discs on the front hub with **four stock
   10 mm M4 spacers between discs one and two**. The M4 × 35 screws have
   5.95 nominal engagement. The spacer channel traps a 35.4 transverse
   sleeve between the discs. Install that sleeve before sliding on the tube.
   Select metal shim strip to fill measured radial play at both ends of
   the plug (nominally 0.25). Secure against migration. The OD and register
   gaps accommodate laser tolerances, so check centring and runout.
4. Use only the first tube jig hole 9 from the cut end for the M3 × 45
   keeper. This single cross drilling positively captures the tube against
   pullout and twist without drilling through the discs or the shaft.
   The screw passes through the sleeve. Check seating on the curved wall,
   local bearing stress, torque reversal play, tube ovalisation and tear-out.
   Do not count on the thin tube wall alone to carry the bending moment.

A 1 kg tip mass with the horizontal arm adds about 6.4 N·m about the
bearing midpoint. With the modelled arm weight the moment is about
8.3 N·m, roughly 174 N of opposing bearing reaction before direct shear,
belt tension or shock. Proof-test both clamp hubs and the complete stack
under combined loads. A nominal fit is not a load rating.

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
against a rear hub dog, separate metal stops and an MT6701 reading relative
pulley-to-hub motion. At a 16 mm lever, the linearised pair needs about
47 N/mm each, 3.35 mm one-way travel and at least 157 N preload each.
Check coil bind, spring life and preload friction on a bench fixture.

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
- The default bank needs an annular 48T output with Ø31 clearance.
  Even with the bank hidden, keep that envelope for mass comparisons.
  For a bare-arm study only, set `[bank] enabled = false` and
  `[arm] roll_stub = true` to try the [B&B 48-3M09M6A8](https://www.bbman.com/catalog/product/48-3m09m6a8)
  with Ø8 finished bore and 12.7 face on its own floating stub.
  It cannot pass the bank spigot or fit directly over the Ø12 roll shaft.

**Hold fabrication.** Check the carrier-to-fork attachment, coupling,
axial retention, bearing loads and belt tension adjustment. The 10 mm
spring cassette, stops and sensor are envelopes. The coupling, carrier
and output bearing are absent from the mass model. Rerun the sweep with
these parts before cutting plates. The ground shaft and hubs still carry
the forearm bending moment.

## Close-in work

Keep the 523 mm wrist station. Cut one continuous 422.6 mm tube starting
74 mm forward of the pivot. The tube carries no wrist or grip servos.
The rear bank has its own [full-roll clearance check](bank.md#attachment-and-access).

With the 530 mm upper link the full rear cylinder clears the horizontal
balance return axle by 19.73 mm. The closest balance hardware is 7.26 mm
away. The [tapered bank screen](bank.md#attachment-and-access)
leaves 5.93 mm at the rods. The returning tube clears the shoulder by
23.80 mm, the frame by 3.03 mm and the guided hand clears the pan by
5.99 mm. These bounds exclude wiring, deflection and fabrication errors.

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
| Fork assembly (g) | 872 | 749 | 749 |
| Drive to upper arm (mm) | 40.83 | 2.68 | 63.83 |
| Drive to rod cross-sleeve (mm) | 5.80 | 3.30 | 18.67 |

The inside position fits below the tube between the bearings and avoids
the extra height above. The 523 mm wrist station stays put. A single
676.6 mm tube starts 180 mm behind the pivot. The three rotating servos
sit 150 mm behind it with outward Ø40 × 24 mm drum and support envelopes
at 30 g each. The [benchmark](../BENCHMARK.md) counts these mockups in Rear and the
six-station bank in Standard, giving 7.73 and 9.03 kg of moving mass respectively.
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

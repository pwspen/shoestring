# Metal elbow and forearm roll

**Hold ordering and fabrication.** The 63.5 mm crank radius, 510 mm rods
and 54 mm between the fork ears stay put. The roll centre rises from 60 to
146 mm. Each fork ear now spans about 190 mm vertically and weighs
262 g. The two ears together gain about 313 g over the original 60 mm
layout. The modelled fork with drive and stop dogs is about 1.02 kg.
The [balance](balance.md) is essential even for unloaded horizontal holds.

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

A 1 kg tip mass with the horizontal arm adds about 6.2 N·m about the
bearing midpoint. With the modelled arm weight the moment is about
8.0 N·m, roughly 169 N of opposing bearing reaction before direct shear,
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

**Packaging only.** The pulley cylinders, straight belt tangents and
10 mm spring pack bound the intended parts. No qualified stock pulley,
floating support, spline adapter, belt tension adjustment, spring cage,
stop or magnet mounting has been found for this envelope. The pack may
need more space. Support the pinion independently of the servo spline.
CAD omits some screws, shims, wiring and pads. Verify the purchased parts
and rerun the sweep before releasing any plates.

## Close-in work

The last 5° save **45 mm** at base height with the new links. They
cost no extra shoulder crank radius. The longer component is the fork.
The following comparison uses the same 105° commanded lift ceiling,
−95° crank limit, 124.85 mm mounted shoulder height, neutral rolls and
vertical closed fingers. Radii in mm are measured from the pan axis
at 0.01° fold intervals. The first rows are kinematic comparisons only.

| Roll offset / wrist station / maximum commanded fold | At ground disc height | 25 mm higher |
|---|---:|---:|
| Original 60 / 573.6 / 175° | 205.8 | 238.0 |
| 115 / 573.6 / 180° | 219.8 | 250.8 |
| 105 / 541.4 / 180° | 160.6 | 197.3 |
| 135 / 523 / 180° | 138.7 | 177.9 |
| 146 / 523 / 175° | 189.4 | 184.3 |
| **146 / 523 / 180°** | **144.4** | **182.8** |

Cut the forearm tube to 406.6 mm. That gives up 50.6 mm of extended
length relative to the original. At ground disc height the solution is
104.97° lift, 180° flexion and −14.97° wrist pitch. At 25 mm higher the
lift limit binds before parallel. The older 120° lift comparison used
a different frame. At the new metal limits a 135 mm offset fails the
conservative tube-to-shoulder screen by 8.2 mm. At 146 mm the bound
is positive by 2.78 mm. Tighter packaging would need a more detailed
shoulder contour check or less overtravel.

The shorter balance slides give the high diagonal ample clearance.
With the 115 mm offset and 155 mm servo station the full-roll screen
leaves about 87 mm. The 146 mm offset and 126.5 mm station leave about
129 mm. Keep the drums pointing toward the elbow. The estimates include
9 mm radially and toward the elbow for drums and wiring. The former
60 mm offset and 250 mm station fail the diagonal screen. No additional
idler is needed for the nominal route.

**Parallel is a guided pose.** The [crank stop](balance.md#independent-stops)
requires at least 85° lift for a 180° command. From 145° to 160° of fold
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

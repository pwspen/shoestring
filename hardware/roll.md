# Metal elbow and forearm roll

**Hold ordering and fabrication.** The 63.5 mm crank radius, 510 mm rods
and 54 mm between the fork ears stay put. The roll axis is 135 mm
above the pivot. Put the servo and belt below it between the ears. The pinion
centre sits 55.82 mm below the shaft. Mount the rear transverse plate with
its long end down. Shifting the bearing pair 16 mm aft leaves 5.80 mm
between the drive and the B cross-sleeve. Simply inverting the drive at
the former station would put the plate through that sleeve.

Each 6.35 mm ear spans 124.6 × 178.9 mm and weighs about 236 g. Together
they save 51 g over the 146 mm offset fork with the external servo. The
mounted fork with drive and stop dogs weighs 970 g. Including the longer
tube and rephased shoulder crank, the rotating assembly saves 45 g overall.
The highest fixed point is 167.6 mm above the pivot, down from 241.1 mm.
The rotating servo envelope still reaches 201.4 mm. The [balance](balance.md)
remains essential even for unloaded horizontal holds.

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

**Packaging only.** The pulley cylinders, straight belt tangents and
10 mm spring pack bound the intended parts. No qualified stock pulley,
floating support, spline adapter, belt tension adjustment, spring cage,
stop or magnet mounting has been found for this envelope. The pack may
need more space. Support the pinion independently of the servo spline.
CAD omits some screws, shims, wiring and pads. Verify the purchased parts
and rerun the sweep before releasing any plates.

## Close-in work

Keep the 523 mm wrist station. Cut one continuous 422.6 mm tube starting
74 mm forward of the pivot. The three wrist and grip servos still sit at
126.5 mm, with drums facing the elbow. Allow 9 mm radially and toward
the elbow beyond their boxes for wiring and drums. This is provisional.
The full-roll envelope clears the high lift diagonal by about 121 mm.

The shoulder check bounds individual solids in the turret, upper arm and
crank frames, including their transverse positions. The 86 mm crank stop
is outboard of the tube. Extending its bounding square across the whole
shoulder would report an 8.2 mm overlap at the chosen offset. The sampled
tube-to-shoulder bound with individual parts is positive by 29.45 mm.
Sheets use oriented bounding boxes. Gaps are lower bounds at sampled poses,
and a negative value means the envelopes overlap.

| Axis offset (mm) | Drive to upper arm | Rod to forearm | Guided hand to deck |
|---:|---:|---:|---:|
| 130 | −0.78 | 9.89 | −0.34 |
| 131 | 0.20 | 10.53 | 0.65 |
| 134 | 3.17 | 12.49 | 3.62 |
| **135** | **4.16** | **13.16** | **4.61** |
| 136 | 5.15 | 13.84 | 5.60 |

Choose 135 mm as the smallest whole-mm offset leaving about 4 mm at
both the drive and deck through the metal limits. This is a packaging
target pending measured tolerances, cable exits and deflection. The
unchanged rod and turret gaps are tighter, see [elbow.md](elbow.md).

At ground disc height the closest vertical closed grasp is 138.7 mm from
the pan axis, down from 144.4 mm. At 25 mm higher it is 177.9 mm, down
from 182.8 mm. With the 105° commanded lift ceiling, −95° crank limit
and neutral rolls, the ground solution uses 104.98° lift, 179.40° flexion
and −15.58° pitch. Limiting fold to 175° would increase that radius to
178.3 mm. At exactly 180° and maximum commanded lift the vertical tips
would be 2.8 mm below ground disc height. Keep the full fold for clear
space beyond the edge of a work surface.

For a future through-tube design, moving just the same servo envelope
to 140 mm behind the pivot leaves 40.5 mm to the balance return axle.
At 225 mm behind, the 0.5° grid flags the axle, mast or web only near
vertical reach (87–96° lift and 15–18.5° flexion). This comparison excludes
the extra tube, new bearings and any increase in drum radius.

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

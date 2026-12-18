# Arm design

Status as of 2026-12-15. Numbers are rough estimates unless marked as
datasheet figures; the point is to show which constraint drove each choice.

## Goals

- Low cost first. Precision is given up in exchange for force sensing at
  every joint: anything downstream of a sensor may be inaccurate, flexible or
  have backlash as long as it is strong and low-friction.
- Printed parts in PETG only (no PA-CF). Design against creep: low sustained
  stress, thick rims, no press-fits, metal where loads concentrate.
- About 1.2 m reach, light distal mass, force control at every joint.
- Delicate, fast grasping (the benchmark: toss an egg and catch it unbroken),
  while still gripping firmly and holding roughly 1 kg at mid reach.
- Cheap, printable, standardized parts: one cable, one drum design, one
  servo type beyond the shoulder.

## Kinematics

The [six-line hand](bank.md#six-line-wrist-and-hand) uses forearm roll,
two wrist axes and independent curls. The following control reference
describes the SO-101-compatible six joints plus gripper.

| # | Joint | Actuator | Drive |
|---|---|---|---|
| 1 | shoulder pan | GIM8108 | direct |
| 2 | shoulder lift | GIM8108 | direct |
| 3 | elbow | GIM8108 on the shoulder turret | four aluminium push-pull rods beside the upper arm |
| 4 | forearm roll | STS3215 on the elbow fork | [2:1 belt, through-tube and two 6708 bearings](roll.md) |
| 5 | wrist pitch | STS3215 on the forearm turret | 2:1 tendon loop to the carrier, see [wrist.md](wrist.md) |
| 6 | wrist roll | STS3215 on the forearm turret | 1:1 tendon loop routed over the pitch axis, coupled to pitch in software |
| – | gripper | STS3215 near the elbow | UHMWPE tendon in a Bowden to the hand |

No exposed gears anywhere: the only gearing is inside the GIM8108s and the
STS3215s. Every joint rides on its own bearings; servos supply torque only.

The wrist is singular when pitch is straight (the two roll axes align);
inverse kinematics must handle that or the home pose should carry an offset.
Independent control of both roll axes needs a sixth arm input. With the
[SO-101 leader](../src/robot/robots/leader.md), direct mapping copies pan to forearm
roll within ±76°. Cartesian mode holds forearm roll neutral.

## Why STS3215 beyond the shoulder

The 12 V STS3215 (1:345, 55 g) includes its driver and encoder.
The [C047 datasheet](datasheets/sts3215-c047-12v-feetech.pdf) rates it at
10 kg·cm (0.98 N·m), 30 kg·cm stall and 45 rpm unloaded (4.71 rad/s).
The 50–200 Hz bus loop limits fast force control.

Make every STS joint a series elastic actuator. A spring between horn and
output turns each 0.088° servo count into a small, predictable force step, soaks
up impacts faster than any loop can react, and protects the gearbox. A sensor
across the spring measures joint torque, which gives collision detection and
gravity compensation on all distal joints for free.

- Two-way joints use opposed preloaded compression springs, one pair
  per wrist cable drive and two pairs for [forearm roll](roll.md).
  Sense deflection magnetically around the unloaded centre. Keep both
  sides in compression throughout travel and verify overload protection
  before powering the joint.
- Gripper (one-way is acceptable): a caged compression spring in the tendon.
- Sensor: AS5600 for a one-joint test rig only (fixed I2C address 0x36, 12-bit).
  For the arm use a SPI 14-bit part such as AS5047P or MT6701, about 1365
  counts over a 30° deflection.
- Springs in metal. Printed plastic springs creep and have hysteresis, which
  shows up directly as force error.

## Gripper

STS3215 near the elbow → 2 mm UHMWPE tendon in a PTFE-lined spiral-steel
Bowden through the forearm tube and the wrist → at the hand: caged compression
spring → tension load cell → frame anchor, with a pulley on the jaw mechanism
giving 2:1. The transmission between the tendon and fingers remains open.

CAD and Newton share a prototype with two pivots 32 mm apart. A single
ribbed finger profile is mirrored across the wrist. Each jaw swings out
30° and the grooved faces meet along their length at zero. SolidCraft links
the opposite axes 1:1. The two finger STLs are for fit checks. The model
uses estimated masses and ideal coupling. Wrist mounting, running clearances,
return springs and the choice of flexible material still need design work.

- The load cell reads true tension downstream of all Bowden friction, so
  friction (30–40 % with 180° of total bend) and cable creep cost no accuracy.
- Load cell must survive stall tension (≈ 200–300 N on a 10 mm drum): use a
  20–50 kg bar cell with a 24-bit ADC (NAU7802 at 320 SPS or ADS1220; the HX711
  is too slow) and cap servo torque in register 48 as a backstop.
- The return spring is in parallel and cannot replace the series spring.
- Run the gripper servo on its own bus from the hand MCU so the force loop
  closes locally at several hundred Hz; the PC sends grip force or jaw angle.
- Catching: pre-close to just wider than the object so the final close is
  short; the spring and TPU fingers absorb the first milliseconds of impact.
- Bowden physics: the sheath carries compression equal to the tendon tension,
  the two cancel at every bend, so the loop stays slack and exerts no torque
  on the joints it crosses. Needs compression-resistant housing and metal end
  ferrules in rigid pockets.

## One cable, one drum design

Standard tendon: **2 mm UHMWPE 12-strand single braid, SK78 or SK99**
(Marlow D12, Liros D-Pro, or equivalent; not coated fishing braid).
Breaking strength about 350–450 kg; working loads well under 25 % keep creep
small. Pre-stretch under load before installing.

Why not steel for the elbow: at equal diameter steel 7×19 is ~2× stiffer,
but it needs drums ≥ 25–40× its diameter for fatigue life versus ≈ 10× for
UHMWPE. For a fixed pinion size UHMWPE can be ~2.5× thicker and ends up
~3× stiffer, lighter, and kind to printed drums.

Drum rules (one parametric generator, build123d or CadQuery, in `src/`):

- Printed drums cost nothing to enlarge, and stiffness grows with r² while
  tension falls with 1/r, so make output drums as large as space and range
  allow. Output drums are thin spoked wheels: the cable sits in one or two
  grooves over the joint's range plus dead wraps. Only the pinion needs width
  (dead wraps + turns of travel) × pitch, since the cable walks along it.
- Groove diameter ≥ 20 mm (10× cable). Helical groove, pitch ≈ 1.15 d,
  groove radius ≈ 0.55 d, depth ≈ 0.35 d. Solid rim 3–4 mm behind the groove.
- Pinion: friction drive, 3–5 wraps, no termination. Drum: sector with both
  cable ends terminated after 2–3 dead wraps, end through a radial hole into a
  knot pocket.
- Keep pinion-to-drum distance ≥ 20× the pinion groove width so the cable's
  axial walk gives a small fleet angle.
- Tensioning: split drum, two halves rotated apart by a screw and locked.
  For parallel loops, terminate on a whiffletree rocker so one screw tensions
  all loops equally.
- Print axis-vertical, 0.1 mm layers, PETG, solid around the groove with a
  ribbed web. UHMWPE on PETG wears well; PETG's lower friction wants 4–5
  pinion wraps rather than 3. Bearings per [Bearings and pins](#bearings-and-pins),
  held in a light clearance by a bolted cap or glue, never press-fit (PETG
  creeps).
- Loads concentrate into metal: GIM8108 mounts on 3–4 mm aluminium plate
  (also the heatsink), heat-set inserts or through-bolts for anything torqued.
  The rod-end pins are cantilevered, see [elbow checks](elbow.md).

### Elbow drive

Four push-pull rods make two mirrored parallelograms phased 90° apart.
They transmit both signs of torque without tendon preload. The crank tracks
the absolute forearm angle 1:1. The roll axis sits 90 mm above the pivot
in the extended pose. With lift at least 79°, a 174° command brings the
tubes within 6° of parallel. The [fold guide](roll.md#close-in-work) centres both rolls
and points the fingers down near the base.

See [elbow geometry, loads and assembly](elbow.md) for the pin stacks,
adjustment sequence, clearance sweep, cost and checks before fabrication.

### Elbow capstan (fallback)

The ratio is set by torque need (≈ 7 N·m worst case against
22 N·m motor peak), so 1.5–2:1 is enough; scale both parts up instead.
Pinion ≈ 70 mm, drum ≈ 140 mm thin spoked wheel. Peak tension ≈ 630 N
(5–6× cable margin). Joint stiffness ≈ 2·EA·r²/L; with EA ≈ 90 kN,
r = 70 mm, L = 0.5 m that is ≈ 1800 N·m/rad, a first wobble mode near
20 Hz with ≈ 0.5 kg at the tip. Closing the motor loop on a joint-side
encoder as well lets the controller damp that mode. Log lost motion on
direction reversal (joint encoder vs motor encoder) to detect loosening.

## Structure

One tube section for both links:
**1.5 in × 0.035 in wall 6061-T6 aluminium** (38.1 × 0.89 mm). The forearm
uses a continuous 586.6 mm length. The upper arm runs from 33 mm
behind the lift axis to the elbow clamp, 557 mm long. Allow one 2 ft
length per tube. Keep forearm fasteners outside the clear bore for the
tendons. The motor leads loop around the outside of the bank.

The upper tube ends 6 mm short of the elbow axis. With its 33 mm
rear overhang this gives **0.53 m axis to axis**. The forearm tube
starts 90 mm behind the elbow axis, making it **0.523 m** to the wrist.
With a 0.15 m hand the sum of nominal link lengths is 1.203 m from
the shoulder. The elbow rod is 0.53 m pin to pin, the same as the upper arm,
and the shoulder lift axis sits 124.85 mm above the ground disc with the deck installed.
These numbers, the masses and the motor limits live in
`src/robot/arm/arm.toml`, the bought parts in `catalog.toml` beside it, from
which [src/robot/arm/](../src/robot/arm/README.md) compiles the CAD, the cut
files, the bill of materials, the simulator and the tools' figures.

Standard stock: 1.5 × 0.035 in 6061 tube, 5/16 × 0.065 in 6061-T6 tube for
the elbow rods, 2 mm UHMWPE, 625 and 688 bearings (one 16 mm seat) plus one
6808 and two 6708s, M3 and M4 socket screws, shoulder bolts
with 5 and 6 mm shoulders, aluminium spacers and M6 hex standoffs
with countersunk M6 screws, M6 fork through-bolts pending verification,
POS6 steel male ends in both hands, 1/4 in 6061-T6 sheet for flat parts,
4 mm and 0.8 mm 6061 for the shoulder stacks and 3/16 in 5052 for the bent turret.

## Brackets and assembly

Goal: SO-101-level assembly, bolts and prints only, with metal wherever a
pin or a bolt preload lives.

Most flat parts are laser-cut 1/4 in 6061-T6 (SendCutSend, ≈ $3–15 each).
`uv run main cad` writes their DXFs, the drill jig and the bill of materials
under `build/`. Cut the small bearing seats 0.2 mm under and finish to
16 H7. The elbow axle pilots target 8 H7, pending fit checks. Tapped holes are cut at
the tap drill and tapped by the cutter.

Most hub plates share a perimeter rule. Pull a rope tight around the hole pads, with each small hole centre
6.6 mm from the edge (`edge` in arm.toml, the M6 clearance hole for now), and
a hole wider than that, a bearing seat, keeps 3.3 mm of wall. Holes inside the
rope add nothing, so the +y ring, with no spring anchor, is smaller than the
crank. The negative crank follows the same perimeter rule around its spring eye.

- **Tube clamps.** Flat 1/4 in sheet bears directly on opposite tangents
  of the upper tube at the shoulder and elbow. Three Ø3.4 mm
  through-holes carry M3 bolts with heads on +y. Use nylocs on −y
  except at the shoulder.
  Register each jig at the tube end, drill Ø3 mm and open to Ø3.4 mm.
  Use the [support sleeves and fit check](#tube-clamp-fit) below.
- **Shoulder clamp.** Use the shoulder jig at the rear cut face. Drill
  9, 57 and 75 mm from the end (−24, +24 and +42 mm from the axis).
  The +y strap extends to the 57 mm lift eye. Three M3 × 55 bolts
  enter tapped holes in the −y strap to clear the crank cable.
  See the [preload hold](balance.md#assembly-and-sourcing).
  Use the [kit comparison](#fastener-shopping) for the six-line arm.
- **Shoulder hub.** Bolt the plate to the lift motor first. From plate
  to motor the Ø40 journal uses four 6.35 mm discs, one 4 mm disc and
  one 0.8 mm disc. Six M3 × 40 screws seat flat on the plate. Two heads
  fit through Ø6.6 mm openings in the lift strap and the other four clear
  its edges. This keeps the lift plate free of counterbores. Slide the
  6808 ring onto the journal before closing the assembly.
  The lift and elbow motor faces sit 61.95 and 62 mm from the midplane.
  The U flat accounts for the difference. From the opposite crank
  plate toward the elbow motor, stack one Ø48 × 6.35 mm disc and a 0.8 mm
  shim. The outer rod eyes then lie in the plane of each side plate and
  sweep round its motor pad; the crank radius is set for that, see
  [pin clearance](elbow.md#verification-and-limits). Measure both stacks
  and verify runout before assembly.
- **Stirrup crank.** Three M6 aluminium standoffs trimmed to 97 mm on a 52 mm
  radius tie the two plates together below the arm sweep, with
  countersunk screws so the plates' outer faces pass flush under the
  motor screw heads. Each plate carries one inward and one outward
  facing pin; the rearward lug is the wrapped 6.6 mm arc round its pin,
  so the plate clears the base at full elevation. See [elbow](elbow.md).
- **Turret:** a bent 3/16 in 5052 U on the pan motor's boss; the lift and
  elbow motors bolt to its sides by their front faces, outputs inward,
  drivers on their backs. The U is 133.55 mm across the outside of its legs.
  The 76 mm legs blend into circular motor pads with 6 mm fillets. The
  52.7 mm pad radius leaves 5 mm beyond the Ø3.4 holes on the Ø92 circle.
  Deburr the cut edges. See [bending and twist estimates](shoulder.md).
  The flat pattern marks the centre of each 90° bend. Verify bend allowance
  with the shop. Lowered, the upper-arm tube itself reaches the pan motor
  housing near −48.4° lift and the base plate near −49.5°.
  Lift travel is limited to −29° in simulation. The hardware has no
  [independent mechanical travel protection](balance.md#independent-stops).
- **Elbow.** Two identical 6.35 mm ears run from the tube tangents to
  the pivot. Use elbow_jig for three M3 × 55 bolts at 21, 39 and 57 mm
  from the cut end. The fixed ears span 50.8 mm. The moving fork has
  a 54 mm opening, leaving 1.6 mm per side. Each moving ear carries one
  688 with both rod ends outboard. Two M6 through-bolts pass through both
  ears and clamp 54 mm aluminium sleeves between flat faces. Check the
  [axle and fork bolt holds](elbow.md#axle-and-core) before cutting parts.
- **Core.** Four M3 × 65 screws enter the +y fork ear and engage 4.65 mm
  into the tapped −y ear. Four 54 mm sleeves set the fork spacing.
- **Forearm roll.** See [bearing seats, drive and external wrist
  clamp](roll.md). The two yoke ears each seat a 625. Leave the tube
  intact from the bank to the wrist.

### Tube clamp fit

Cut six 35.4 mm sleeves and six 54 mm elbow sleeves from the same
5/16 in OD × 0.065 in wall 6061-T6 tube as the elbow rods. See the
[cut list and printable stops](cut-jig.md). The shoulder and elbow
take three short sleeves each.

**Centre each sleeve and test on an offcut before assembly.** With bore D
and sleeve OD d the available chord at the rim is √(D² − d²). At nominal
D = 36.322 mm and d = 7.9375 mm this gives 35.444 mm, only 0.044 mm
spare. A transverse offset e replaces d by d + 2|e|. Just 0.10 mm of
offset can cause interference. The 4.6355 mm bore allows about 0.82 mm
radial movement around M3. The bolt cannot locate the sleeve by itself.

Measure the actual bore, sleeve OD and end squareness. Hold the sleeve
centred during tightening. Reject forced fits and gaps above 0.1 mm.
Verify nut engagement, mark the tube and ears, load and reverse on the
offcut, then check centring, slip, indentation, ovality and preload loss.
Resolve retention before use if the sleeve shifts. Nominal fit alone
cannot establish wall strength or holding torque.

### Bearings and pins

The 625 and 688 share a seat. Two thin bearings support the rolling tube. Verify static load, play and friction for each joint.

| Part | Where |
|---|---|
| **688** (8×16×5) on 8 mm shafts | one unflanged bearing per fork ear, fit on hold, and two on the roll jackshaft, cut from the same Ø8 g6 bar |
| **6708** (40×50×6) | two on external journals, see [roll](roll.md) |
| **625 / F625** (5×16×5) on 5 mm shoulder bolts (M4 thread) | wrist pitch, pinions, roll idlers, gripper jaws and pulley, tensioners |
| **6808** (40×52×7), the one exception | the +y crank ring on the lift hub's disc journal |
| POS6 male rod ends, four per thread direction | elbow rods, 6 mm shoulder bolts (M5 thread) tapped into the crank plates and M6 through-bolts at the fork |

- **Why 5 and 8 mm:** both are hobby standards (printer rod and bearings),
  and a ball bearing's capacity comes from its OD, not its bore: a 625
  (C0 ≈ 0.67 kN, catalogue) matches a 688, and the two share a 16 mm seat.
  Check pin bending for the [four-rod load cases](elbow.md).
- **Seats in aluminium, reamed:** laser cuts hold ≈ ±0.13 mm, so a seat is
  cut 0.2 mm under and hand-reamed to 16 H7 (a hand reamer in a slow drill,
  with oil, is fine in 1/4 in); the bearing slides in and Loctite 641 holds
  it. Widen each ear round its seat: a 16 mm hole in a 20 mm bar leaves no
  wall. Nothing is pressed.
- **Balls, not sleeves:** sintered bronze (μ ≈ 0.1–0.15, stick-slip) puts
  friction inside force measurements, ≈ 0.1–0.35 N·m on the elbow pin alone
  (estimate). Fallback only where a 22 mm boss cannot fit, e.g. thin gripper
  jaws: a 5×8 bronze sleeve.
- **Pan on the motor:** an 8 or 10 mm axle under the whole arm's overturning
  moment would be too soft, so the pan joint rides the GIM8108's own output
  bearing; a ring bearing is a later bolt-on if that proves soft. The lift
  and elbow outputs likewise carry their own radial loads (rating still to
  be read from the manual).

Assembly rules:

- **Locate the shaft and inner races on one part.** The other part
  rides the outer races. For shoulder bolts, keep spacers and shims on
  the inner races and check that tightening leaves the bearing free.
  See the [elbow shaft, clips and fit checks](elbow.md#axle-and-core).
- **One bearing per pivot inside a clevis.** The clamped pin cannot tilt,
  so the moving part only rocks by the bearing's play (≈ 0.2–0.5°,
  estimate); thin PTFE washers against the ears tighten that if needed.
  Two spaced bearings only where a part cantilevers along the axis or
  carries a moment (elbow, pan, roll).
- **Round pins, no D-flats, no set-screw couplers.** The bank clamps onto the rolling tube and
  the elbow takes torque through the rod lugs. A set screw on a 5 mm flat would hold only
  ≈ 1 N·m (estimate), under STS3215 stall.
- Plain ABEC-1 ZZ bearings are sufficient for the intended speeds.
  Price the rod ends and pins separately using the generated BOM.

Tools, end state: 3D printer, hex drivers, a drill with the laser-cut jig
(three holes at each upper tube end), 16 mm and 8 mm H7 hand reamers, Loctite 641,
a 5 mm drill bit and RH/LH M6 × 1 taps for the rod tubes, soldering iron for
heat-set inserts. The arm uses no epoxy. Ordering the rods cut to length
and the main tubes cut to length avoids a hacksaw. Board connectors with
pre-made leads avoid crimping once the PCB exists. An ST-Link is needed
to recover XDrive Minis.

## Electronics

### Turret motors

Pan, lift and elbow use the **48 V GIM8108-8** with an **MKS XDrive Mini**
per motor. [SteadyWin's GDS68 column](https://www.steadywin.cn/en/pd.jsp?fromColId=0&id=133)
identifies the reference driver and motor configuration for the 7.5 N·m
rated torque, 22 N·m stall torque and 320 rpm maximum. The simulation
assumes the XDrive Mini can deliver the same torques. Verify the exact
board revision, current settings, supply and regenerative voltage margin
before using 48 V on hardware.

[arm.toml](../src/robot/arm/arm.toml) records approximate output rpm at
each 1 N·m interval from the red speed trace in the
[SteadyWin manual, p. 6](datasheets/steadywin-gim8108-8-manual-rev1.4-zh.pdf).
The test voltage is unspecified. We use the curve provisionally without
voltage scaling. Replace it with measurements on the intended drive and
supply when available.

### Power and communication

One CAN bus with two transceivers in the base in case the motor drives and
arm nodes need separate buses. Route the 12 V servo supply and signals
in an external service loop around the roll tube. One **node PCB** design
with footprints for an MCU (RP2040 or STM32G4), CAN, two MT6701 inputs, a
load-cell ADC (NAU7802; CS1237 budget; ADS1220 fast; never HX711) and a
half-duplex servo-bus driver, populated three ways:

| Node | Populated | Role |
|---|---|---|
| Base | MCU, CAN ×2, USB-C, power distribution | USB–CAN bridge, e-stop, sequencing |
| Elbow hub | MCU, CAN, servo bus, 4 MT6701 | runs the series-spring loops locally, translates CAN joint targets to Feetech serial |
| Hand | MCU, CAN, load-cell ADC, MT6701 | grip force at the cell, jaw angle |

The PC never speaks Feetech serial: it sends joint targets over CAN. The
elbow hub closes the gripper force loop with hand-node readings at ≈ 1 ms
latency. MT6701 over AS5047P for deflection sensing (≈ $1.5 vs $6, same
14 bits; the AS5047P only wins at motor-commutation speeds).

The 48 V base supply candidate is a Mean Well LRS-350-48 with an IEC inlet,
fuse and switch. Check simultaneous motor demand against the supply rating.
Size the 12 V 8 A servo buck, bulk capacitors and regen clamp for the
verified bus voltage and transients. The earlier LRS-350-24, 24 → 12 V buck
and 2–4 × 4700 µF estimate apply to a 24 V build only. The e-stop cuts
motor power only. The arm needs a mains cord and a USB-C cable.

## Payload and reach

The lift and crank drives each have a 7.5 N·m rated torque budget and
a 22 N·m brief limit. Each supports its own residual gravity load plus
the payload moment on that part of the linkage. The wrist can limit
payload before either turret drive reaches its budget. See the
[workspace maps and per-drive limits](../BENCHMARK.md) for both layouts
and the effect of guide position.

### Gravity balance

The [adjustable balance frame](balance.md) is included in the CAD, BOM
and simulation. At neutral wrist the mounted lift moment is approximately
13.23 cos(lift) N·m with the actuator bank. The crank needs
0.68 cos(φ) − 2.00 sin(φ) N·m for
forearm elevation φ. See `parts.gravity_moments(arm, mounted=True)`.
The unaided peak lift moment exceeds the continuous rating.

The [original lift calculation](gravity-balance.plot.json) and
`tools/gravity_balance.py` illustrate the ideal zero-free-length spring.
The physical routing instead uses initial tension, cable tangents and
two independently adjustable slide heights.

Keep loaded anchors in aluminium. Tune for near-zero holding current with
each link horizontal and the hand empty. Payload and inertia still cost
motor torque at this setting. Provide a supported park pose before power-off.

The payload figures are static torque estimates. Verify holding current,
thermal limits and residual balance under load.

For comparison, a 12 V SO-101 holds ≈ 0.3 kg at its 0.2 m mid reach:
this arm is roughly 10× in payload × distance with 2.5× the reach.

## Open directions

- Bevel differential wrist (both servos summing for pitch) if roll range
  with the coupled tendons proves insufficient.
- Variable stiffness: a small servo adjusting series-spring preload.
- Whether TPU fingers alone give enough compliance to drop the gripper's
  inline spring (test with the cage swapped for a rigid spacer).
- Faster STS3215 gear ratios (1:191, 1:147) for the wrist if wrist-snap
  speed matters more than torque; same bus, $20 swap.
- Collision detection: unexplained rod or spring force → go limp.

## Fastener shopping

Run `uv run main cad` and compare `build/fasteners.md` with the counts in
each kit. This is one three-finger arm without spares. Shared hardware
appears once. The study column isolates parts still on hold. The separate
`build/bom.md` retains the two-finger pitch bolt, nut and shims.

Edit the `kits` tables in [catalog.toml](../src/robot/arm/catalog.toml)
to match the listing. Socket lengths use metres. Kits can include washers,
nylocs and shims by catalog key. The first matching kit takes the whole
quantity. Missing sizes move to separate purchases. Verify pack counts,
head envelopes and material grades independently. Changing kit contents
never changes installed hardware. Use ordinary socket heads first on open
mounts. Keep flush and low heads where clearance is tight.

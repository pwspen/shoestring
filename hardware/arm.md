# Arm design

Status as of 2026-12-12. Numbers are rough estimates unless marked as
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

Six joints plus gripper, roll-pitch-roll spherical wrist:

| # | Joint | Actuator | Drive |
|---|---|---|---|
| 1 | shoulder pan | GIM8108 | direct |
| 2 | shoulder lift | GIM8108 | direct |
| 3 | elbow | GIM8108 on the shoulder turret | four aluminium push-pull rods beside the upper arm |
| 4 | forearm roll | STS3215 on the forearm turret | 2:1 capstan onto a ring on the elbow core; the forearm turns on an 8 mm axle in two 688s |
| 5 | wrist pitch | STS3215 on the forearm turret | 2:1 tendon loop to the carrier, see [wrist.md](wrist.md) |
| 6 | wrist roll | STS3215 on the forearm turret | 1:1 tendon loop routed over the pitch axis, coupled to pitch in software |

No exposed gears anywhere: the only gearing is inside the GIM8108s and the
STS3215s. Every joint rides on its own bearings; servos supply torque only.
| – | gripper | STS3215 near the elbow | UHMWPE tendon in a Bowden to the hand |

The wrist is singular when pitch is straight (the two roll axes align);
inverse kinematics must handle that or the home pose should carry an offset.
Independent control of both roll axes needs a sixth arm input. With the
[SO-101 leader](../src/robot/robots/leader.md), the simulator holds forearm
roll at neutral and maps the leader's roll to the wrist.

## Why STS3215 beyond the shoulder

The 12 V STS3215 (1:345) lists about 30 kg·cm ≈ 2.9 N·m stall for ~55–60 g,
driver and encoder included, on a bus we already drive. Plan on roughly a third
of stall (≈ 1 N·m) for sustained holds. It is slow (≈ 5–7 rad/s) and its bus
loop runs at 50–200 Hz, so it cannot do fast force control on its own.

Fix: make every STS joint a series elastic actuator. A spring between horn and
output turns each 0.088° servo count into a small, predictable force step, soaks
up impacts faster than any loop can react, and protects the gearbox. A sensor
across the spring measures joint torque, which gives collision detection and
gravity compensation on all distal joints for free.

- Two-way joints (forearm roll, the wrist cables): a pair of opposing
  preloaded compression springs on a tab, zero in the middle, with a magnetic
  angle sensor across the deflection. Each spring preloaded by at least the
  full travel so neither goes slack; hard stops separate from the springs.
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
giving 2:1. Two jaws on one pivot pin (scissor), closed by the tendon and
opened by a light torsion spring on the pin. TPU (95A) Fin Ray fingers bolted
to rigid jaw bases so stiffness can be swapped.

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
the absolute forearm angle 1:1. The elbow opens from 5° to 165° (175° to 15°
of flexion from straight). Moving the roll axis 60 mm above the pivot in
the extended pose lets the forearm fold underneath the upper arm.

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
uses a 1.5 ft length as bought (457 mm); the upper arm runs from 33 mm
behind the lift axis to the elbow tongue, 516.6 mm cut from a 2 ft length.
Aluminium replaced the roll-wrapped carbon tube: at this size it is
stiffer (EI ≈ 1240 N·m², ≈ 0.7 mm sag at 20 N over 0.5 m, estimate), strong
in torsion, happy under clamps, drillable and cheap; the price is ≈ 60 g more
per section (≈ 130 g per tube). The tendons, the Bowden and the wiring run
outside the tube in printed guides, so the bore holds only the elbow blade or
crush spacers and nothing has to thread through a joint. The elbow rods are
aluminium tube too, so no carbon is left in the arm. Buy one 2 ft and two
1.5 ft tubes so the spare doubles as the test piece.

The upper tube ends 26.4 mm short of the elbow axis. With its 33 mm
rear overhang this gives **0.51 m axis to axis**. The forearm tube starts 90 mm past the elbow axis (the elbow core and the printed
hub come first), making it **0.574 m**; hand ≈ 0.15 m; reach ≈ 1.23 m from
the shoulder. The elbow rod is 0.51 m pin to pin, the same as the upper arm,
and the shoulder lift axis sits 118.5 mm above the base datum.
These numbers, the masses and the motor limits live in
`src/robot/arm/arm.toml`, the bought parts in `catalog.toml` beside it, from
which [src/robot/arm/](../src/robot/arm/README.md) compiles the CAD, the cut
files, the bill of materials, the simulator and the tools' figures.

Standard stock: 1.5 × 0.035 in 6061 tube, 5/16 × 0.065 in 6061-T6 tube for
the elbow rods, 2 mm UHMWPE, 625 and 688 bearings (one 16 mm seat) plus one
6808, M3 socket screws, shoulder bolts with 5, 6 and 8 mm shoulders (M4, M5,
M6 threads), M3, M6 and M8 round aluminium spacers, M6 aluminium hex standoffs
with countersunk M6 screws,
POS6 steel male ends in both hands, 1/4 in 6061-T6 sheet for flat parts,
4 mm and 0.8 mm 6061 for the shoulder stacks and 3/16 in 5052 for the bent turret.

## Brackets and assembly

Goal: SO-101-level assembly, bolts and prints only, with metal wherever a
pin or a bolt preload lives.

Most flat parts are laser-cut 1/4 in 6061-T6 (SendCutSend, ≈ $3–15 each).
`uv run main cad` writes their DXFs, the drill jig and the bill of materials
under `build/`. Bearing seats are cut 0.2 mm under and hand-reamed to 16 H7
or 8 H7, a slip fit a drop of retaining compound fixes; tapped holes are cut at
the tap drill and tapped by the cutter.

The crank plates, lift plates, fork ears and elbow straps share a perimeter
rule. Pull a rope tight around the hole pads, with each small hole centre
6.6 mm from the edge (`edge` in arm.toml, the M6 clearance hole for now), and
a hole wider than that, a bearing seat, keeps 3.3 mm of wall. Holes inside the
rope add nothing, so the +y ring, with no spring anchor, is smaller than the
crank. Load runs straight between the holes with no hand-drawn notches; stress
simulation can later tune the rule. The convex fork ear needs the narrower
13 mm strap to clear it at a straight elbow.

- **Tube clamps.** Flat 1/4 in sheet bears directly on opposite tangents
  of the tube at the shoulder, elbow blade and wrist. Three Ø3.4 mm
  through-holes carry M3 bolts with the heads on +y and nylocs on −y.
  Register each jig at the tube end, drill Ø3 mm and open to Ø3.4 mm.
  Use the [support stacks and fit check](#tube-clamp-fit) below.
- **Shoulder clamp.** Use the shoulder jig at the rear cut face. Drill
  9, 57 and 75 mm from the end (−24, +24 and +42 mm from the axis).
  The forward bolt anchors the lift spring. The −y side gets a plain
  strap. The +y side gets the lift strap and the wrapped journal plate.
  Three M3 × 65 bolts span all three layers and the tube.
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
  The spec still allows −60°. Treat −47° as the lift floor until the
  pan and base clearances have been verified on the assembled arm.
- **Elbow.** The 6.35 mm blade reaches 54 mm into the tube, with a
  24 mm tongue at the pivot. The tube jig puts the M3 × 55 bolts
  9, 27 and 45 mm from the cut end. The blade sits between two internal
  support stacks at each bolt. Fit one strap outside each wall.
  The elbow hub is the fork,
  two 1/4 in ears each seating one 688, on an 8 mm shoulder bolt clamped to
  the blade through 20 mm spacers, which also keep the ears 2 mm outside the
  upper-arm tube as the elbow folds. Both lug pins project outwards to
  clear the through-pin. Four M3 bolts clamp a printed PETG core between
  the ears. The core carries the offset roll bearings and roll drum.
- **Forearm roll:** an 8 mm shoulder bolt along the forearm axis, head in
  the core, two 688s 20 mm apart in the core, thread into a nut captured in
  the forearm's printed hub, which cups the tube end with two cross bolts.
  Nothing has to pass through the joint, so no ring bearing. At 6 N·m of
  forearm moment the axle sees ≈ 120 MPa and ≈ 0.3° of flex (estimate).
- **Wrist:** use the same tube jig and M3 × 55 bolts as the blade. The
  two yoke ears serve as straps, each seating a 625; the carrier turns on a 5 mm shoulder bolt
  clamped to it.
- **Servo turret:** the four forearm servos clamp round the tube 250 mm
  past the elbow axis, horns outward; the roll servo's capstan reaches the
  ring on the elbow core, the others' tendons run along the tube outside.
- Expect PETG parts to be the sacrificial ones after a collision; the sheet,
  pins and tubes should survive.

### Tube clamp fit

A flat-ended sleeve must clear the curved bore at its rim. For a bore of
diameter D and sleeve OD d the available chord is √(D² − d²). At nominal
D = 36.322 mm and d = 6 mm this gives 35.823 mm. With a central blade
each side has (35.823 − 6.35)/2 ≈ 14.737 mm.

| Joint | Stacks per bolt | Aluminium sleeve + steel shims (mm) | Nominal gap per stack |
|---|---:|---|---:|
| Shoulder, wrist, forearm socket | 1 | 35 + 0.3 + 0.5 | 0.023 mm |
| Elbow blade | 2 | 14 + 0.2 + 0.5 | 0.037 mm |

The shims and sleeves share a Ø3.2 mm bore and Ø6 mm OD. Fit the shims
at the blade on split stacks. The printed forearm socket uses the same
full stack with two M3 × 55 bolts and washers under both heads and nuts.
CAD groups each sleeve and its shims into one envelope. It shows round
nut envelopes and omits threads. Socket hardware remains a mass estimate.

**Check on a tube offcut before assembly.** Confirm stock sizes, measure
the bore in the drill direction, and measure the actual blade, sleeve and
shim thicknesses. Tube ovality and stock tolerances can exceed these gaps.
Select shims to fit without forcing the tube or leaving more than 0.1 mm
per stack. Verify nyloc engagement. Mark the tube and straps, load and
reverse the joint, then check for slip, dents, ovality and preload loss.
The geometry check cannot establish holding torque or wall strength.

### Bearings and pins

Two bearings with one outer size, so one reamer and one seat, and two pin
sizes. Speeds are a few rad/s, so life and speed ratings never bind; static
load, play and friction do.

| Part | Where |
|---|---|
| **688 / F688** (8×16×5) on 8 mm shoulder bolts (M6 thread) | elbow pin (one per fork ear), forearm roll axle (two in the core) |
| **625 / F625** (5×16×5) on 5 mm shoulder bolts (M4 thread) | wrist pitch, pinions, roll idlers, gravity-balance pulleys, gripper jaws and pulley, tensioners |
| **6808** (40×52×7), the one exception | the +y crank ring on the lift hub's disc journal |
| POS6 male rod ends, four per thread direction | elbow rods, on 6 mm shoulder bolts (M5 thread) tapped into the crank plates and the lugs |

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

- **Clamp the pin and inner races to one part; the other part rides the
  outer races.** One shoulder bolt clamps shims, inner races and spacers
  into a single stack, so the pin cannot turn and tightening never pinches a
  bearing. Elbow stack: head | 8×12×0.5 shim | 688 (fork ear) | 20 mm
  spacer | blade | 20 mm spacer | 688 (fork ear) | shim | M6 jam nut, on an
  8 × 50 shoulder bolt, the stack ≈ 7 mm longer than the shoulder so the nut
  clamps on full thread. Spacers and shims stay under 13 mm across so they
  touch a 688's inner race only. `hubs.Layout` picks every length from the
  catalog and refuses a stack no stock bolt fits.
- **One bearing per pivot inside a clevis.** The clamped pin cannot tilt,
  so the moving part only rocks by the bearing's play (≈ 0.2–0.5°,
  estimate); thin PTFE washers against the ears tighten that if needed.
  Two spaced bearings only where a part cantilevers along the axis or
  carries a moment (elbow, pan, roll).
- **Round pins, no D-flats, no set-screw couplers.** No pin passes torque:
  the elbow is driven through the rod lug, pinions through the spring tab
  bolted to the printed pinion. A set screw on a 5 mm flat would hold only
  ≈ 1 N·m (estimate), under STS3215 stall.
- Plain ABEC-1 ZZ bearings are sufficient for the intended speeds.
  Price the rod ends and pins separately using the generated BOM.

Tools, end state: 3D printer, hex drivers, a drill with the laser-cut jig
(three M3 holes per tube end), 16 mm and 8 mm H7 hand reamers, Loctite 641,
a 5 mm drill bit and RH/LH M6 × 1 taps for the rod tubes, soldering iron for
heat-set inserts. The arm uses no epoxy. Ordering the rods cut to length
and the main tubes at stock length avoids a hacksaw. Board connectors with
pre-made leads avoid crimping once the PCB exists. An ST-Link is needed
to recover XDrive Minis.

## Electronics

One CAN bus (two transceivers in the base; GIM drivers are classic CAN at
1 Mbps, so motors and arm nodes may need separate buses) plus 24 V and 12 V
up the arm, through the hollow forearm roll joint. One **node PCB** design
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

Base power: Mean Well LRS-350-24 (or -48 if the drivers are 48 V) inside
the base, IEC inlet with fuse and switch, 24 → 12 V 8 A buck for the servo
bus, 2–4 × 4700 µF on the 24 V rail, a regen clamp (TVS or brake resistor),
e-stop cutting motor power only. ≈ $70–95; the arm then needs a mains cord
and a USB-C cable.

## Payload and reach

Shoulder load depends on the payload's horizontal distance from the shoulder,
not on arm length, so a 1 m arm working at 0.5 m holds about what a 0.5 m arm
does at full reach. With the arm's own weight cancelled by the springs below,
the GIM8108-8's ≈ 7.5 N·m continuous (thermal, so mount to aluminium) and
≈ 22 N·m peak all go to payload:

| Hand distance | Continuous | Brief |
|---|---|---|
| 0.5 m | ≈ 1.5 kg | ≈ 4.5 kg |
| 1.0 m | ≈ 0.75 kg | ≈ 2.2 kg |

### Gravity balance (in v1)

The model estimates 4.28 kg overall, including the turret and pan motor.
The bodies above the turret total 2.47 kg, including the crank and rods.
With both tubes horizontal at the design datum the gravity moment about
the shoulder is about 9.95 N·m. The two turret motors share this load.
The datum is outside the operating range.

At neutral wrist, use the two independent moments from `parts.gravity_moments`.
A vertical balance post at height b and anchor radius a gives an ideal
zero-free-length spring a torque amplitude k·a·b. With b = 167 mm, the nominal settings are

- **Lift** balances the upper arm, rod translation and the mass carried at
  the elbow. At a = 42 mm, peak 7.399 N·m and k ≈ 1.055 N/mm.
  The shorter lever increases the horizontal-arm spring load to about
  182 N (k times the distance to the post). Check the bolt and attachment
  under this load before fitting a physical spring.
- **Crank** balances the offset forearm, crank and rotating component of
  the rods. At forearm elevation φ the torque is approximately
  2.556 cos φ − 0.709 sin φ N·m. At a = 60 mm, peak 2.65 N·m and k ≈ 0.265 N/mm.
  The crank attachment is 15.51° above the forearm in its own frame.

See the [lift calculation](gravity-balance.plot.json). These are ideal
compensation torques in simulation. Physical springs, routing, post
actuators and their masses are outside this model.

- Anchors in aluminium only: the springs load the structure permanently.
  Tune by reading near-zero holding current with each link horizontal.
- Balances the arm's own weight only; payload and inertia still cost torque
  (by design). A balanced arm floats when unpowered: plan a park pose.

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

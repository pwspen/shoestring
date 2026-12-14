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
| 3 | elbow | GIM8108 on the shoulder turret | two aluminium push-pull rods beside the upper arm |
| 4 | forearm roll | STS3215 on the forearm turret | 2:1 capstan onto a ring on the elbow core; the forearm turns on an 8 mm axle in two 688s |
| 5 | wrist pitch | STS3215 on the forearm turret | 2:1 tendon loop to the carrier, see [wrist.md](wrist.md) |
| 6 | wrist roll | STS3215 on the forearm turret | 1:1 tendon loop routed over the pitch axis, coupled to pitch in software |

No exposed gears anywhere: the only gearing is inside the GIM8108s and the
STS3215s. Every joint rides on its own bearings; servos supply torque only.
| – | gripper | STS3215 near the elbow | UHMWPE tendon in a Bowden to the hand |

The wrist is singular when pitch is straight (the two roll axes align);
inverse kinematics must handle that or the home pose should carry an offset.
A 6-DOF follower needs a 6-DOF leader; a cheap STS3215 leader with the same
kinematics keeps the current joint-copy teleop working.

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
  Every pin runs in aluminium ears in double shear, see Brackets below.

### Elbow: push-pull rod

A tendon loop drives both ways with one motor, but only with permanent
preload (≥ half the peak working tension), which is exactly what creeps in
PETG and UHMWPE. A rod carries both signs of load with no preload, no wrap
friction, and one inline load cell gives two-way elbow torque directly.
Geometry: a parallelogram beside the upper arm. Equal cranks (r ≈ 60 mm) at
the motor and elbow axes, rod length equal to the tube's pivot-to-pivot
length, rod running parallel to the tube in the plane of elbow motion on the
side the forearm folds away from. The ratio is exactly 1:1 at every angle,
so the GIM8108 encoder is the elbow encoder; only rod compliance (known from
the rod's load cell) separates them. The spec allows 15–135° of flexion from
straight. The pins lie on the forearm centreline in side view, so the
transmission reaches dead centre at 0° and 180°.

- Two rods, one each side of the arm on a stirrup crank (see Brackets).
  Order two **480 mm** lengths of **5/16 in OD × 0.065 in wall 6061-T6** tube.
  Each bare tube weighs ≈ 42 g. CAD and simulation use the nominal stock
  diameters (7.9375 mm OD, 4.6355 mm ID) along the full length.
  Drill both ends to 5 mm diameter, deep enough to tap M6 × 1 for 15 mm
  of full thread engagement. Allow extra depth for the tap lead.
- Ends: PHS6 M6 rod ends (≈ 27 g) threaded ≈ 15 mm into the tapped tube
  with a lock nut and washer, light torque so the 1 mm wall cannot split;
  the nuts set the rod length. Rod ends, not clevises: the rod must be free
  to find its plane, and the shoulder plates sit 0.2 mm off the lugs'
  planes. No epoxy anywhere in the arm.
- **Compression near extension needs a torque limit.** With equal sharing,
  each rod carries τ/(2·r·sinθ), where θ is flexion. At 15 N·m this rises
  from 250 N at 30° to 483 N at 15°. The 22 N·m motor peak gives 708 N
  at 15°. Both 15° loads exceed the ideal pinned-pinned Euler estimate
  of 451 N per rod (E ≈ 69 GPa, 510 mm pin to pin, uniform tube).
  A fixed 15 N·m cap is insufficient. Set a lower, angle-dependent
  compression limit with allowance for imperfections, unequal loading
  and impacts before operating near extension.
- The rod is mostly in tension (orient the forearm lug so gravity pulls it)
  but pushing down, braking and overhead poses put it in compression; do
  not rely on tension-only.
- A 20 kg tension/compression load cell in one rod, or a strain gauge on
  it, measures elbow torque in both directions; with two rods it reads half,
  and the stirrup's stiffness decides how equal the halves are.
- Elbow range window: aim the lug so the elbow runs ≈ 165° (nearly straight)
  to ≈ 45°; fully straight would sit on the singular end.

Fallback if range turns out insufficient: the capstan below.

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

One tube for both sections, bought at stock length and never cut:
**1.5 in × 0.035 in wall 6061-T6 aluminium, 1.5 ft long** (38.1 × 0.89 mm,
457 mm). Aluminium replaced the roll-wrapped carbon tube: at this size it is
stiffer (EI ≈ 1240 N·m², ≈ 0.7 mm sag at 20 N over 0.5 m, estimate), strong
in torsion, happy under clamps, drillable and cheap; the price is ≈ 60 g more
per section (≈ 130 g per tube). The tendons, the Bowden and the wiring run
outside the tube in printed guides, so the bore holds only each end's blade or
spacers and nothing has to thread through a joint. The elbow rods are
aluminium tube too, so no carbon is left in the arm. Buy three 1.5 in
tubes so the spare doubles as the test piece.

Lengths: the tube ends sit ≈ 26 mm from the pivot axis at the shoulder, the
elbow tongue and the wrist, so the upper arm is **0.51 m axis to axis**; the
forearm tube starts 90 mm past the elbow axis (the elbow core and the printed
hub come first), making it **0.574 m**; hand ≈ 0.15 m; reach ≈ 1.23 m from
the shoulder. The elbow rod is 0.51 m pin to pin, the same as the upper arm,
and the shoulder lift axis sits ≈ 0.12 m above the base plate (estimate).
These numbers, the masses and the motor limits live in
`src/robot/arm/arm.toml`, the bought parts in `catalog.toml` beside it, from
which [src/robot/arm/](../src/robot/arm/README.md) compiles the CAD, the cut
files, the bill of materials, the simulator and the tools' figures.

Standard stock: 1.5 × 0.035 in 6061 tube, 5/16 × 0.065 in 6061-T6 tube for
the elbow rods, 2 mm UHMWPE, 625 and 688 bearings (one 16 mm seat) plus one
6808, M3 socket screws, shoulder bolts with 5, 6 and 8 mm shoulders (M4, M5,
M6 threads), M3 and M8 round aluminium spacers, M6 aluminium hex standoffs,
PHS6 rod ends, 1/4 in 6061-T6 sheet for every flat part, 3/16 in for one
disc and 3/16 in 5052 for the one bent one.

## Brackets and assembly

Goal: SO-101-level assembly, bolts and prints only, with metal wherever a
pin or a bolt preload lives.

Every flat part is laser-cut 1/4 in 6061-T6 (SendCutSend, ≈ $3–15 each);
`uv run main cad` writes their DXFs, the drill jig and the bill of materials
under `build/`. Bearing seats are cut 0.2 mm under and hand-reamed to 16 H7
or 8 H7, a slip fit a drop of retaining compound fixes; tapped holes are cut at
the tap drill and tapped by the cutter.

- **Blade and ears, not sandwich cores.** A 1/4 in blade stands on the tube's
  centre plane inside each upper-arm end, 54 mm deep, and reaches past the
  tube end as a 24 mm tongue to the pivot. Three M3 bolts cross the tube
  through the blade with 15 mm aluminium spacers from blade to wall, so the
  preload path is all metal and the thin wall is never crushed; nylocs, light
  torque. At the shoulder two ears sandwich the tube outside, bolted through
  the same three holes; at the elbow two small straps do. A laser-cut jig
  registered on the tube end places the holes.
- **Shoulder hub and the symmetric stack.** The lift and elbow motors mirror
  each other across the arm's centre plane, boss faces ≈ 51 mm out. On +y the
  lift ear carries a spool of four Ø48/Ø40 discs up to the lift motor's boss
  (6 × M3 on Ø25 on the Ø50 boss, datasheets/; the 8 × M3 on Ø92 is the
  housing mount); the spool's bolts are tightened through head pockets in
  the ear, and the ear bolts to the first disc on a Ø36 circle. 22 N·m
  through six M3s at 12.5 mm radius is ≈ 300 N each in shear. The motors are
  not hollow, so no axle can pass through them; each output carries its own
  radial load.
- **Stirrup crank, two rods.** The elbow crank is a pair of plates: the −y
  one bolts to the elbow motor through a 3/16 in disc, the +y one is a ring
  on a 6808 thin-section bearing round the spool's outer three discs, and two
  M6 aluminium standoffs behind the lift axis, 42 mm out, tie them into one
  crank. The arm never points within 30° of the standoffs over the elbow's
  range. Each plate's tail carries a rod end on a tapped M5 pin; the two
  rods run either side of the arm to the fork ears' tails, so the elbow hub
  and both motor outputs see no yaw couple and each rod carries half the
  force.
- **Turret:** a bent 3/16 in 5052 U on the pan motor's boss; the lift and
  elbow motors bolt to its sides by their front faces, outputs inward,
  drivers on their backs. The lift ear tip clears the base plate by ≈ 6 mm at
  −60°.
- **Elbow:** the upper arm's blade is the tongue; the elbow hub is the fork,
  two 1/4 in ears each seating one 688, on an 8 mm shoulder bolt clamped to
  the blade through 20 mm spacers, which also keep the ears 2 mm outside the
  upper-arm tube as the elbow folds. Each ear's tail is a rod lug, M5 tapped
  for its rod end's pin; the rod ends ride outboard of the ears, which sets
  the rods' planes (≈ 34.5 mm either side of the arm), and the crank plates
  at the shoulder land within 0.2 mm of them, which a rod end's misalignment
  swallows. A printed PETG core between the ears, in compression under four
  M3 through-bolts, carries the forearm roll bearings and the roll drum
  ring.
- **Forearm roll:** an 8 mm shoulder bolt along the forearm axis, head in
  the core, two 688s 20 mm apart in the core, thread into a nut captured in
  the forearm's printed hub, which cups the tube end with two cross bolts.
  Nothing has to pass through the joint, so no ring bearing. At 6 N·m of
  forearm moment the axle sees ≈ 120 MPa and ≈ 0.3° of flex (estimate).
- **Wrist:** two yoke ears bolt through the forearm's tube end on 36 mm
  spacers, each seating a 625; the carrier turns on a 5 mm shoulder bolt
  clamped to it.
- **Servo turret:** the four forearm servos clamp round the tube 140 mm
  past the elbow axis, horns outward; the roll servo's capstan reaches the
  ring on the elbow core, the others' tendons run along the tube outside.
- Expect PETG parts to be the sacrificial ones after a collision; the sheet,
  pins and tubes should survive.

### Bearings and pins

Two bearings with one outer size, so one reamer and one seat, and two pin
sizes. Speeds are a few rad/s, so life and speed ratings never bind; static
load, play and friction do.

| Part | Where |
|---|---|
| **688 / F688** (8×16×5) on 8 mm shoulder bolts (M6 thread) | elbow pin (one per fork ear), forearm roll axle (two in the core) |
| **625 / F625** (5×16×5) on 5 mm shoulder bolts (M4 thread) | wrist pitch, pinions, roll idlers, gravity-balance pulleys, gripper jaws and pulley, tensioners |
| **6808** (40×52×7), the one exception | the +y crank ring on the lift hub's disc journal |
| PHS6 rod ends, bought complete | elbow rods, on 6 mm shoulder bolts (M5 thread) tapped into the crank plates and the lugs |

- **Why 5 and 8 mm:** both are hobby standards (printer rod and bearings),
  and a ball bearing's capacity comes from its OD, not its bore: a 625
  (C0 ≈ 0.67 kN, catalogue) matches a 688, and the two share a 16 mm seat.
  At 30° flexion and peak motor torque, ≈ 365 N per ear gives an estimated
  80 MPa bending stress on the 8 mm pin over the spacer, versus ≈ 300 MPa
  on a 5 mm pin. Loads increase closer to extension (see Elbow above).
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
- Plain ABEC-1 ZZ bearings are enough. ≈ $50–80 for every bearing, pin and
  rod end in the arm (estimate), most of it the 6808s and rod ends.

Tools, end state: 3D printer, hex drivers, a drill with the laser-cut jig
(three M3 holes per tube end), 16 mm and 8 mm H7 hand reamers, Loctite 641,
a 5 mm drill bit and M6 × 1 tap for the rod tubes, soldering iron for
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

Without the springs subtract the self-weight, ≈ 8.5 N·m at full stretch,
which is more than the continuous rating: the balance is not optional.

### Gravity balance (in v1)

Moving mass is ≈ 1.6 kg (two 130 g tubes, four servos, the 1/4 in ears and
blades, the elbow hub, wrist and hand, summed from the solids
`src/robot/arm/arm.toml` describes); its torque at full horizontal stretch is
≈ 8.5 N·m, above the lift motor's 7.5 N·m continuous rating. Going from
20 × 4 mm bar to 1/4 in sheet added ≈ 0.5 kg, mostly the fork ears, the
crank and the lift ears; pocketing them is the first place to look if that
matters. Two zero-free-length springs on the turret cancel it at every angle
(see [gravity-balance.plot.json](gravity-balance.plot.json)):

- A spring from a point at distance a on the link to a post at height b
  directly above the pivot gives torque k·a·b·sin θ, the same shape as
  gravity's m·g·r·sin θ; with k·a·b = m·g·r they cancel everywhere. Zero
  free length is realised with a cable over a small pulley at the post to an
  extension spring anchored further along the turret, pretension adjustable.
- **Shoulder spring** on the lift ear's anchor hole: balances the upper arm
  plus everything beyond the elbow as a point mass there, ≈ 6.1 N·m; with
  a = 60 mm (so the ear clears the turret base at −60°) and b = 167 mm,
  k ≈ 0.61 N/mm, peak ≈ 140 N.
- **Elbow spring** on the elbow motor's crank at the shoulder: the
  parallelogram keeps that crank parallel to the forearm, so the same
  geometry on the crank balances the forearm and hand (≈ 2.4 N·m,
  k ≈ 0.24 N/mm) with nothing added to the arm. This is a reason to keep
  the 1:1 rod drive.
- Anchors in aluminium only: the springs load the structure permanently.
  Tune by reading near-zero holding current with each link horizontal.
- Balances the arm's own weight only; payload and inertia still cost torque
  (by design). A balanced arm floats when unpowered: plan a park pose.

Continuous payload at full stretch rises from nothing to ≈ 0.65 kg, and the
lift motor runs cool when parked extended.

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

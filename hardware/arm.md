# Arm design

The default [split arm](split.md) uses two 18 inch tubes for 989.3 mm
nominal reach. The longer dimensions below describe the Standard reference.
Numbers are rough estimates unless marked as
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
two wrist axes, thumb curl, paired curl and splay. The following control reference
describes the SO-101-compatible six joints plus gripper.

| # | Joint | Actuator | Drive |
|---|---|---|---|
| 1 | shoulder pan | GIM8108 | direct |
| 2 | shoulder lift | GIM8108 below the lift axis | 2:1 capstan |
| 3 | elbow | GIM8108 on the shoulder turret | same 2:1 capstan beside the upper arm |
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

Use 2 mm 12-strand SK78 UHMWPE single braid with a verified break load.
The [lift and elbow](elbow.md) share one module design. Each joint has its
own continuous rope, two measured terminations, a motorized split drum and
a removable helical aluminium pinion. Use the same stocked components,
laser outlines and printed guides twice. Only mounts and rope lengths vary.
The wrist and gripper retain their own tendon paths.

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
the shoulder. The shoulder lift axis sits 221.20 mm above the bench with the [2040 platform](lift-study.md#slot-6-bench-platform) and deck installed.
These numbers, the masses and the motor limits live in
`src/robot/arm/arm.toml`, the bought parts in `catalog.toml` beside it, from
which [src/robot/arm/](../src/robot/arm/README.md) compiles the CAD, the cut
files, the bill of materials, the simulator and the tools' figures.

Use 1.5 × 0.035 in 6061 tube and 5/16 × 0.065 in stock for crush sleeves.
Use the generated BOM for bearing sizes, spacers and fasteners.

## Brackets and assembly

Goal: SO-101-level assembly, bolts and prints only, with metal wherever a
pin or a bolt preload lives.

Use flat laser-cut stock with bought brackets for the turret.
See [drive stack and fabrication holds](elbow.md#axle-and-core).

- **Tube clamps.** Flat 1/4 in sheet bears directly on opposite tangents
  of the upper tube at the shoulder and elbow. Three Ø3.4 mm
  through-holes carry M3 bolts with heads on +y. Use nylocs on −y
  except at the shoulder.
  Register each jig at the tube end, drill Ø3 mm and open to Ø3.4 mm.
  Use the [support sleeves and fit check](#tube-clamp-fit) below.
- **Shoulder clamp.** Use the shoulder jig at the rear cut face. Drill
  9, 57 and 75 mm from the end (−24, +24 and +42 mm from the axis).
  The +y strap extends to the 57 mm lift eye. Three M3 × 55 bolts
  enter tapped holes in the −y strap to keep the back face flush.
  See the [preload hold](balance.md#assembly-and-sourcing).
  Use the [kit comparison](#fastener-shopping) for the six-line arm.
- **Drive mounts.** Support the lift pinion below the drum and the
  elbow pinion on the lift axis. Keep each rope in its own lateral lane.
  The outboard elbow supports add a third three-sleeve clamp.
- **Core.** Four M3 × 65 screws enter the +y fork ear and engage 4.65 mm
  into the tapped −y ear. Four 54 mm sleeves set the fork spacing.
- **Forearm roll.** See [bearing seats, drive and external wrist
  clamp](roll.md). The two yoke ears each seat a 625. Leave the tube
  intact from the bank to the wrist.

### Tube clamp fit

Cut nine 35.4 mm sleeves and four 54 mm elbow sleeves from
5/16 in OD × 0.065 in wall 6061-T6 tube. Use the generated quantities
and [printable stops](cut-jig.md).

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

Use separate bearing supports at the capstans. Keep cable preload off the
motor output bearings. Verify fits, axial retention and alignment on coupons
before building the stack. The existing fork and wrist use 688 and 625
bearings. See [roll](roll.md) for the external 6708 journals.
The [capstan load check](elbow.md#verification-and-limits) covers the
additional thin-section supports.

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

Each reduction gives an ideal 15 N·m rated and 44 N·m peak at its drum.
Elbow effort also loads lift. Use the [benchmark](../BENCHMARK.md) to
check both drives at the same pose, with the selected hand and payload.

### Gravity balance

The [split arm](split.md#fixed-gravity-springs) uses fixed lift and
forearm springs. A separate open belt carries forearm rotation to the
shoulder. Standard retains the adjustable lift study with the old crank
spring disconnected. Verify mount loads and clearance before use.

## Open directions

- Bevel differential wrist (both servos summing for pitch) if roll range
  with the coupled tendons proves insufficient.
- Variable stiffness: a small servo adjusting series-spring preload.
- Whether TPU fingers alone give enough compliance to drop the gripper's
  inline spring (test with the cage swapped for a rigid spacer).
- Faster STS3215 gear ratios (1:191, 1:147) for the wrist if wrist-snap
  speed matters more than torque; same bus, $20 swap.
- Collision detection: unexplained tendon or spring force → go limp.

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

# Symmetric rear tendon pack

The default arm carries [six fixed servos with moving pulleys](fixed-bank.md)
on the rolling forearm. `uv run main cad` includes them in the forearm component
and writes the fit pack under `build/fixed/`. The simulator shows the
same open bank at mid stroke. The nose sits 90 mm behind the elbow along
forearm −X, with station 1 on +Z. It turns with forearm roll. The full-stroke
clearance check accounts for the taper where the rods pass the nose.

Set `enabled = false` under `[bank]` in `src/robot/arm/arm.toml` for the
bare arm. Set `fixed_servos = false` with the bank enabled to use the sliding
reference. Standalone generation works with either setting.

A printed split clamp holds the flat aluminium plate on the outside of the continuous
[roll tube](roll.md). The six outlets feed a Ø34 mm clear passage to the
wrist entrance. Keep the interfaces on hold. Newton, the
[benchmark](../BENCHMARK.md), the parts explorer and `fit.md` share
the same component masses and inertia tensors. The moving idlers stay at mid
stroke for dynamics. SolidCraft distributes the wiring allowance over the physical
bodies by mass. Routing envelopes carry negligible density because
SolidCraft requires a positive value.

## Six-line wrist and hand

`uv run main cad` also writes `build/tripod.json` for a six-station bank.
Run `uv run main sim` with an [SO-101 leader](../src/robot/robots/leader.md).
Add `--no-leader` for an automatic sweep. The arm's
separate belt drive still provides forearm roll. Three lines tilt the
wrist about two axes and keep it taut. Three more close the fingers
independently against assumed opening springs. The thumb opposes the
index and middle fingers. There is no splay drive.

| Station | Line | Default pitch Ø |
|---|---|---:|
| 1, 3, 5 | Wrist A, B, C at 120° intervals | 20 mm |
| 2, 4, 6 | Thumb, index, middle respectively | 25 mm |

The wrist guides and anchors sit on 40 mm radii, 18 mm behind and 32 mm
ahead of the cross. Across ±15° on both axes, a 1° grid gives −13.38 to
+14.89 mm of take-up from neutral. Positive values shorten the line.
At zero applied torque, a 24 N mean gives 19.3–28.7 N per wrist line.
The simulator reports these ideal tensions and six line displacements.
Each finger closes 60° (50° to −10°) with 8.38 mm pull at an assumed 8 mm radius.
This assumes that wrist motion leaves the finger lines unchanged.

The study still needs physical guides inside the tube and through the wrist,
spring and tendon terminations, retention and load testing. The simulator
uses the three-finger geometry for control, balance and contacts with
independent joint drives. Deep fold checks, manufacturing BOM and
benchmark still use the two-finger claw. The old
three servo boxes are absent from both arms. Only the separate `--rear`
comparison retains them.

## Sliding-servo reference

The remaining sections describe the sliding design. Pass one ordered list of
drum diameters to build **one** reference assembly.

```bash
mise run bank                            # default six in arm.toml
mise run bank 20 25 22 24 21 23 25 20    # eight, explicit order
mise run bank 25 20 22 21 24 23 20       # seven-station bank
```

Pitch is measured at the line centre, in mm. Station 1 has its guide on +X.
Continue counterclockwise looking from the rear toward the tube. The list
length sets the count. The Python entry point is
`robot.arm.bank.__main__.generate(arm, root, diameters)` with a list of mm.
The spec stores the default `pitches` and design `pitch_range` in metres.
The generator reports the offending station outside 20–25 mm. With the
current constraints counts 3 through 8 fit. Nine crowds adjacent drum lips
even with small drums installed because every slot must accept a 25 mm drum.

Each order gets a directory under `build/bank/` and a self-contained
`bank.zip`. For the same count, keep the whole stack and change only the
drums and line paths. Use the corresponding rows in `channels.csv` for
nominal payout per encoder count (4096 per revolution), winding travel,
force, speed and signed line angles at both winding and stroke limits.
These are geometric estimates. Measure the spring and Hall response and
zero each channel separately. Rated force and unloaded speed are separate
limits.

Open `open.glb` to see the mid-stroke assembly. Gold parts are drums, springs
and line. Route flexible leads around the outside. The model omits them.
`relaxed.glb` and `loaded.glb` show all channels at the travel limits.
`service.glb` shows the single PCB and Hall chips 30 mm away with the leads
and board screws removed. On the six this is towards the elbow, off the arm.
Compare `section-relaxed.glb` and `section-loaded.glb` from the −Y
side to see the rail and magnet in section. Both sections omit the idler.
GLB coordinates are metres. STLs and the SolidCraft command script `bank.json`
use mm. In a new SolidCraft design run the script as a batch. The script uses
spring and drum root envelopes and straight line segments. The mesh views add coils, the wrapped
idler path and a swept groove. The number of illustrated spring coils is
schematic. None of the displayed masses represent a weighed assembly.

## Layout

The elbow side is the bottom. Local Z increases from the tube end toward
the free ends of the rails. Each STS3215 stands parallel to its rail with
a tangential spindle. The servo bracket carries a 10 mm square tongue
under the motor. Bond the Ø8 × 8 magnet into its tip. The guide is part
of the printed frame. Its flats have 0.25 mm running clearance per side across
the tongue and 0.8 mm relief along the line between tongue and rail.
Even at the relaxed stop, 13 mm of tongue stays engaged.

The 1.6 mm annular PCB sits on six integral printed supports. Its Ø16 windows clear
the moving tongues. The Hall centre is 10 mm to the side of each magnet,
at Z = −3.5 mm on the elbow face. At half stroke the magnet centres lie
in that plane. Check field strength, monotonic response over ±10 mm,
sensor orientation and interference from the motor and neighbouring
magnets. A geometric fit alone cannot establish a usable transfer curve.

An M4 × 110 tie clamps each hollow 5/16 inch rail directly against the
flat plate. A wide steel washer on the tube end stops the relaxed slide.
A 2 mm spacer leaves room for the locknut socket. The 36.8 mm printed
rail socket locates the tube and stops the slide at full compression.
The spring bears on an 11 × 17 × 1 mm washer at the socket root. The
38 mm sliding sleeve runs on two 5 mm lands. Bolt preload runs through
metal. Check the printed stops and the spring supports under load.

## Selecting the common geometry

| Stations | Nose / rear Ø mm | Clearance envelope | Rail tilt | Rail cut | Adjacent gap |
|---|---|---|---:|---:|---:|
| 8 | 114 / 185 | Ø190 × 138 mm | 20° | 112.42 mm | 1.19 mm |
| 6 | 95 plate / 136 PCB | Ø167 × 135 mm | 0° | 94.80 mm | 3.94 mm |
| 7 | 114 / 179 | Ø184 × 138 mm | 17.5° | 110.85 mm | 3.26 mm |

For each count, combine the maximum lip diameter (25 mm pitch) with
the widest winding (20 mm pitch) in every station. The six-station search
moves the common winding radius out in whole mm until the spring seats
clear the forks and all packing checks have at least 1 mm. At 43 mm the
closest seat clears a fork by 1.13 mm. The motor cartridges sweep outside
the plate. The full-roll bound is Ø162 mm before the radial reserve.

Other counts retain the inclined layout. Their 0.5° tilt search compares
both output ends and quarter turns around the incoming tangent. These
use printed plates with integral tilted sockets, an offset flange pattern
and extended PCB slots. Use the prints and dimensions for that count.
See `angles.csv` and `fit.md` for the selection.

On the six the inward turn occurs in the winding plane. The line between
drum and idler follows their external tangent in that plane. Groove walk
adds up to 2.79° of fleet at either end of the span. The 2.8 mm idler
channel allows for that approach. A small fleet angle does not guarantee
tracking. Check both payout directions with a real line.

The 10.22 mm spool allows 150 mm pull plus 20 mm sensing stroke at 2.3 mm lead. Dead wraps, knot
anchorage, installation take-up and termination margin are excluded.
A termination may require more width and a new clearance run.

The 1 mm packing allowance applies to full-stroke neighbouring envelopes
with independent carriage positions. Zero gap includes overlap. Mating
surfaces, running fits and board removal have separate checks. Frame and
mating solids are checked at both stops and mid travel at both winding edges.
At both diameter limits and each installed pitch the detailed line is checked
against the idler, fork and groove at both stops and three winding positions.
The 0.21 mm flank relief allows angled departure. Test for crossover,
rubbing and line retention.

## Attachment and access

For the six, laser cut `nose.dxf` in flat 5 mm aluminium. The Ø95 mm
disc has a Ø34.5 outlet, twelve Ø3.4 idler holes and six Ø4.5 tie holes.
Every profile goes through. Keep all sockets, spring supports, guide
flats and PCB mounts in the single `guide-frame.stl` print. The PCB
template is `board.dxf`. Leave the board free of tendon loads.

1. Fit `tube-clamp.stl` on the tube side of the plate and the printed
   frame on the other. Two M3 × 16 screws per idler pass through this
   stack into each printed fork. Verify engagement and pullout strength.
2. Insert the rail ties from below. Fit each rail, washer, spring and
   slide under restraint. Engage the tongue, then fit the wide stop
   washer, spacer and nylon-insert locknut. Check thread projection.
3. Fit the PCB with six M3 × 6 screws. Test removal toward the elbow
   off the arm. The model leaves at least 1.50 mm for a Ø12 locknut
   socket and straight drivers as wide as the screw heads. Check
   connector reach and secure external loops through full travel and roll.
4. Seat the tube against the plate with 17 mm of overlap. A 9 mm wide
   stainless band closes the split neck. Verify the band, tool access,
   clamp force, tube ovality, axial slip and torsion. Pass a Ø34 plug
   through to the wrist entrance under clamp load. Nominal fork and rod
   clearances are 1.70 and 3.90 mm respectively.

### Plate sizing

`fit.md` compares four gauges under one 60 N tendon load with the other
stations unloaded. Model a 14 mm wide strip fixed at the idler screw
circle. Apply the winding force and moment at the rail. At 69 GPa the
80.3 g plate gives 0.019 mm seat rise, 0.217 mm sleeve movement from
rotation and 45 MPa nominal bending stress. At 4.7625 mm the movement
is already 0.252 mm against 0.25 mm guide play per face.

**Hold fabrication.** The 5 mm plate leaves only 0.033 mm in this
screen. It excludes local holes, load sharing, rail and clamp flex and
print creep. Measure alignment, binding and slip with one station loaded
and with sustained combined loads. Verify sheet availability, cut quality,
stock washer and spacer dimensions and the band before ordering.

## Above or below the elbow

The sliding six adds an estimated 1.043 kg including its mount. The
mid-stroke centre lies 139.1 mm aft on the roll axis. The estimate uses
the 55 g servo, 5 g bearing, 10 g spring estimate, modeled metal volumes,
70% solid PETG, bare FR4 and magnet densities, plus 150 g distributed
like the assembly for adapters, electronics and wiring. Screw envelopes
approximate the threads. Reweigh and retune before powered operation.

`fit.md` gives added inertia with other joints held. Translate only the
bank from 90 mm above to 90 mm below, keeping the wrist and rods fixed.
At 90° lift and 90° fold this cuts the shoulder contribution from 0.424
to 0.225 kg·m². The elbow contribution stays near 0.031 kg·m² because
its radius hardly changes. At 90° lift and 150° fold the lower location
raises pan inertia by about 0.023 kg·m². With the forearm horizontal,
either placement adds about 1.42 N·m of rearward gravity moment at
the elbow. Vertical placement changes that moment in tilted poses.

Keep the bank above. At 45° flexion the lower nose intersects the upper
tube even at zero roll. The rod and balance screens also fail. A lower
installation would need a new load path and routing to the roll axis.

## First fit test

1. Print `test-guide`, `test-pcb`, `tube-clamp`, `slide`, `keeper`, `fork`,
   `idler` and one drum. Use the flat plate and one set of stock hardware.
   Clamp only the base. Leave the spring out for the first motion check.
2. Check actual rail diameter against the nominal +0.24 mm diametral slide
   clearance and +0.08 mm printed socket allowance. Check both lands.
   Cycle through the 20 mm stroke. Check for binding and measure lateral
   movement. At 60 N the ideal cantilever calculation gives 0.02–0.09 mm
   at the sleeve centre if the tube is fixed at the socket lip, or
   0.20–0.38 mm if fixed only at the base of the tube. These are sensitivity
   cases using 69 GPa aluminium and a point load plus moment at the sleeve
   centre. Real socket compliance, guide reaction and joint slip are unknown.
   Verify the printed socket fit and retention before relying on it.
3. On the loose cartridge, drop the servo in from the keeper side before
   fitting the drum. Seat it against the line-side shoulder, with the
   spline near the rear. The C047 case has no projecting mounting ears.
   Allow 0.2 mm per side between returns, 0.4 mm axial play and 0.2 mm
   under the keeper. Secure the keeper with two M3 × 12 screws. Verify
   the case, leads, connector and tool access. Remove the cartridge
   before replacing the servo. The drum has a clearance pilot only.
4. On a retained bench fixture, compare slow pull and release with the force
   applied along the rail and then at the drum's line of action. At equal
   displacement, half the load/unload difference estimates sliding drag.
   Repeat with wiring attached. Stop on stick-slip, tipping or rubbing.
   The line inclines 19.3–27.6° to the rail. At 60 N this gives 19.9–27.8 N
   sideways and 1.33–1.60 N·m about the sleeve midpoint. For ideal static
   tension divide spring force by `axial_fraction` in `channels.csv` at
   the current travel and winding position. Check gravity, guide friction
   and idler losses with known loads in both directions.
   Verify drag at low loads before considering higher loads or full assembly.

Each station uses one [Lee Spring LC072H07M](https://www.leespring.com/node/370421)
compression spring. The 0.600 inch OD fits a nominal ⅝ inch hole. Free
length is 50.8 mm, solid height 23.85 mm and rate 4.553 N/mm. The 11.58 mm
ID clears the Ø10.8 seat stop by 0.39 mm radially and the Ø7.9375 rail by
1.82 mm. Check concentricity and spring bow under load.

Compression of 2–22 mm gives a nominal 9.1–100.2 N axial range and
4.95 mm above solid at the hard stop. The ±1.58 mm free-length tolerance
can consume most of the preload. Measure the relaxed and loaded stops for
each cartridge and calibrate each spring. Below preload and against a stop
the Hall position cannot resolve tension. Verify allowable cyclic deflection
and end seating separately. These six springs stay outside purchase counts
until the assembly is verified.

Do not power or load these prints as an assembled drive. The gearcase is a
45.2 × 24.7 × 35 envelope with estimated 12.35 mm shaft setback. Verify the
horn adapter, bearing support, pin retention, printed threads, rail
tie seats, wiring service loops and board layout. Prove connector clearance on the fixture.

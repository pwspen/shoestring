# Symmetric rear tendon pack

The default arm carries the six-station bank on the rolling forearm.
`uv run main cad` includes it in the forearm component and writes
the fit pack beside the arm outputs under `bank/`. The simulator shows the
same open bank at mid stroke. The nose sits 90 mm behind the elbow along
forearm −X, with station 1 on +Z. It turns with forearm roll. The full-stroke
clearance check accounts for the taper where the rods pass the nose.

Set `enabled = false` under `[bank]` in `src/robot/arm/arm.toml` for the
bare arm. Standalone generation works with either setting.

A slotted aluminium base clamps onto the outside of the continuous
[roll tube](roll.md). The six outlets feed a Ø34 mm clear passage to the
wrist entrance. Keep the interfaces on hold. Newton, the
[benchmark](../BENCHMARK.md), the parts explorer and `fit.md` share
the same component masses and inertia tensors. The slides stay at mid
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

## Generate and inspect

Pass one ordered list of drum diameters to build **one** assembly.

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
of the base. Its flats have 0.25 mm running clearance per side across
the tongue and 0.8 mm relief along the line between tongue and rail.
Even at the relaxed stop, 12.5 mm of tongue stays engaged.

The 1.6 mm annular PCB sits on six 1.2 mm spacers. Its Ø16 windows clear
the moving tongues. The Hall centre is 10 mm to the side of each magnet,
at Z = −3.5 mm on the elbow face. At half stroke the magnet centres lie
in that plane. Check field strength, monotonic response over ±10 mm,
sensor orientation and interference from the motor and neighbouring
magnets. A geometric fit alone cannot establish a usable transfer curve.

An M4 × 110 tie passes through each hollow 5/16 inch rail into a threaded
metal cap. The seat supports the bottom 34.8 mm of rail. The cap captures
the relaxed end of travel and the shoulder on the spring seat limits
compression. The 38 mm sliding sleeve runs on two 5 mm lands. No common
upper support, alignment pilots or PCB carry the preload.

## Selecting the common geometry

| Stations | Nose / rear Ø mm | Clearance envelope | Rail tilt | Rail cut | Adjacent gap |
|---|---|---|---:|---:|---:|
| 8 | 114 / 185 | Ø190 × 138 mm | 20° | 112.42 mm | 1.19 mm |
| 6 | 136 PCB / individual caps | Ø167 × 135 mm | 0° | 97.50 mm | 3.94 mm |
| 7 | 114 / 179 | Ø184 × 138 mm | 17.5° | 110.85 mm | 3.26 mm |

For each count, combine the maximum lip diameter (25 mm pitch) with
the widest winding (20 mm pitch) in every station. The six-station search
moves the common winding radius out in whole mm until the spring seats
clear the forks and all packing checks have at least 1 mm. At 43 mm the
closest seat clears a fork by 1.13 mm. The motor cartridges sweep outside
the scalloped base. The full-roll bound is Ø162 mm before the radial reserve.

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

For the six, `board.dxf` is a mechanical template. The aluminium nose
has a stepped profile with an 8 mm rib root, 5 mm seat pads and 2 mm
outer webs. Its integral Ø38.2 socket overlaps the tube by 17 mm. The
tube butts against the outlet shoulder. A 9 mm wide stainless band closes
the split neck. Treat the band as an envelope. Verify access, clamp
force, tube ovality, axial slip and torsion. Keep every fastener outside
the bore. The smallest nominal axial gap to the fork is 1.70 mm at full
stroke. The tapered roll envelope clears the rods by 3.90 mm.

1. Fit the idler forks with two M3 × 8 screws each from below. Register
   the metal rail seats in the Ø14 pockets and insert the ties.
2. Fit each rail, spring and slide under restraint. Engage the tongue,
   tighten the individual cap and check thread engagement and locking.
3. Fit the unloaded PCB with six M3 × 6 screws. Test removal toward
   the elbow off the arm. Check connector reach and secure outside loops
   through full stroke and roll before closing the tube clamp.

### Base material

The one-tendon screen in `fit.md` compares the 133 g aluminium body
with an estimated 48 g PETG print with an 11 mm root. It applies 60 N at
the drum with the other channels slack, using a stepped 14 mm wide
cantilever from neck to seat. Integrating curvature estimates socket
rise and the sleeve displacement from seat rotation. It neglects local
holes, idler and guide reactions, joint slip and load sharing.

At 69 GPa the metal estimate is 0.015 mm seat rise and 0.176 mm sleeve
shift. At an assumed effective 1.8 GPa the print gives 0.385 and 5.58 mm.
Reducing modulus by three for creep sensitivity triples both. These large
deflections flag binding risk well before that movement can occur.
Keep aluminium for the fit study. The 0.25 mm guide clearance is comparable
to predicted metal deflection plus rail flex. Measure movement under
asymmetric and combined pulls, check stress at the rib steps and slot
ends and repeat after sustained preload before release.

## Above or below the elbow

The default six adds an estimated 1.079 kg including its mount. The
mid-stroke centre lies 137.4 mm aft on the roll axis. The estimate uses
the 55 g servo, 5 g bearing, 10 g spring estimate, modeled metal volumes,
70% solid PETG, bare FR4 and magnet densities, plus 150 g distributed
like the assembly for adapters, electronics and wiring. Screw envelopes
approximate the threads. Reweigh and retune before powered operation.

`fit.md` gives added inertia with other joints held. Translate only the
bank from 90 mm above to 90 mm below, keeping the wrist and rods fixed.
At 90° lift and 90° fold this cuts the shoulder contribution from 0.438
to 0.232 kg·m². The elbow contribution stays near 0.032 kg·m² because
its radius hardly changes. At 90° lift and 150° fold the lower location
raises pan inertia by about 0.023 kg·m². With the forearm horizontal,
either placement adds about 1.45 N·m of rearward gravity moment at
the elbow. Vertical placement changes that moment in tilted poses.

Keep the bank above. At 45° flexion the lower nose intersects the upper
tube even at zero roll. The rod and balance screens also fail. A lower
installation would need a new load path and routing to the roll axis.

## First fit test

1. Print `test-nose`, `test-pcb`, `board-spacer`, `spring-seat`,
   `rail-stop`, `slide`, `keeper`, `fork`, `idler` and one drum. Treat the
   printed seat, cap and plate as fit gauges for metal parts. No top fixture
   is required. Clamp only the base and align the template by the screw
   and tongue holes. Leave the spring out.
2. Check actual tube diameter against the nominal +0.24 mm diametral slide
   clearance and +0.08 mm seat and cap sockets. Clean the lands together.
   Cycle through the 20 mm stroke. Check for binding and measure lateral
   movement. At 60 N the ideal cantilever calculation gives 0.02–0.09 mm
   at the sleeve centre if the tube is fixed at the socket lip, or
   0.19–0.36 mm if fixed only at the base of the tube. These are sensitivity
   cases using 69 GPa aluminium and a point load plus moment at the sleeve
   centre. Real socket compliance, guide reaction and joint slip are unknown.
   Verify the metal socket fit and retention before relying on it.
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

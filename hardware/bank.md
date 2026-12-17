# Symmetric rear tendon pack

The default arm carries the six-station bank on the rolling forearm.
`uv run main cad` includes it in the forearm component and writes
the fit pack beside the arm outputs under `bank/`. The simulator shows the
same open bank at mid stroke. The nose sits 90 mm behind the elbow along
forearm −X, with station 1 on +Z. It turns with forearm roll. The full-stroke
clearance check accounts for the taper where the rods pass the nose.

Set `enabled = false` under `[bank]` in `src/robot/arm/arm.toml` for the
bare arm. Standalone generation works with either setting.

A proposed aluminium flange connects the nose to the rotating rear clamp.
The solid shaft, clamp and plug still block the lines. The mount is a fit
study. Hold purchases until the interfaces are verified. Newton, the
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

The study still needs physical guides through the roll shaft and wrist,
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
and line. Violet cylinders reserve a cable route.
`relaxed.glb` and `loaded.glb` show all channels at the travel limits.
`service.glb` shows the single PCB and Hall chips 30 mm away with the leads
and board screws removed. On the six this is towards the elbow, off the arm.
Open `without-ring.glb` for the freestanding six. Compare
`section-relaxed.glb` and `section-loaded.glb` from the −X side to see
one slide in section. Both sections omit the alignment gauge and idler.
GLB coordinates are metres. STLs and the SolidCraft command script `bank.json`
use mm. In a new SolidCraft design run the script as a batch. The script uses
spring and drum root envelopes and straight line segments. The mesh views add coils, the wrapped
idler path and a swept groove. The number of illustrated spring coils is
schematic. None of the displayed masses represent a weighed assembly.

## Layout

The elbow side is the bottom. Z increases from the underside of the 5 mm
aluminium base plate toward the free rail ends. In the six-channel bank,
each STS3215 stands parallel to its rail. Its shaft is tangential and
parallel to the 625 idler axle. The 2 mm lines leave the idlers on a
14.5 mm radius inside the Ø34 opening.

```text
    top          removable gauge slips over the six cap pilots
                   ┌─────┐
                   │ cap │   individual relaxed stop, tapped M4
                   └──┬──┘
            servo ──[ │ ]    moving slide around fixed tube
                    [ │ ]──┐
                    / │ \  │  moving post on stepped arm
       compression  \ │ /  │
          spring    / │ \  │
                    [ │ ] [│] fixed post guide
    base plate ═══════╪════╪════════
                 tie head  ●   ▪ Hall chip on underside PCB
                           ↑
                     moving magnet
```

The screw passes inside the hollow 5/16 inch rail. Its head seats in the
base and its tip threads into the cap. This clamps a stack of **fixed**
parts together, from the cap through the tube and metal spring seat to
the plate. The tube enters a 34.8 mm socket in the spring seat. The
spring surrounds the socket and tube. The printed slide runs on two
5 mm lands on the exposed tube. The motor, drum, slide and post move together.

Tendon pull moves the slide down against the spring, which pushes directly
on the base through its seat. At full travel the slide meets the end of the
seat at Z=41.8 mm. On release the slide returns to the cap at Z=99.8 mm.
The 38 mm sleeve therefore travels 20 mm. The cap retains preload even
with the gauge removed. The 3 mm thick printed gauge has a 4 mm wide web,
six Ø10.4 eyes and about 84% open area. Use it to check parallelism during
assembly. Remove it before moving the arm. Never force the rails into line.

The stepped arm clears the adjacent drum and carries a Ø10 post down to a
bonded guide in the base. The guide resists twist around the single round
rail. It allows 0.25 mm play per side across the slot and extra clearance
along the spindle. Check post bending and friction during calibration.
The Ø8 × 8 axial magnet moves from Z=+6.5 to −13.5 mm. Its centre crosses
the Hall package centre at Z=−3.5 mm at half stroke, 9 mm to the side.
The PCB midplane is Z=−2 mm. The Ø12 windows leave about 1 mm radial clearance.
Check the actual field with the motor powered and verify the whole stroke.

For service, remove the bank from the arm, unload the lines, clear the
leads and remove the board screws. The Ø90 board opening passes over
the Ø88 flange. Pull the PCB toward the elbow while leaving the rails
and stops in place. The PCB carries no spring or guide load. A single
MCU and USB-C are assumed. Connector access, routing and power remain open.

## Selecting the common geometry

| Stations | Nose / rear Ø mm | Clearance envelope | Rail tilt | Rail cut | Adjacent gap |
|---|---|---|---:|---:|---:|
| 8 | 114 / 185 | Ø190 × 138 mm | 20° | 112.42 mm | 1.19 mm |
| 6 | 130 / 93.8 gauge | Ø167 × 140 mm | 0° | 97.50 mm | 1.85 mm |
| 7 | 114 / 179 | Ø184 × 138 mm | 17.5° | 110.85 mm | 3.26 mm |

For each count, combine the maximum lip diameter (25 mm pitch) with
the widest winding (20 mm pitch) in every station. The six-station search
moves the common winding radius out in whole mm until the spring seats
clear the forks and all packing checks have at least 1 mm. At 43 mm the
closest seat clears a fork by 1.13 mm. The motor cartridges sweep outside
the base and gauge. The full-roll bound is Ø162 mm before the radial reserve.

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

For the six, `nose.dxf` and `board.dxf` contain through profiles only.
The PCB drawing is a mechanical template. On the 5 mm base, counterbore
the paired idler holes Ø6 × 3.2 and rail holes Ø7.6 × 1.5 from the elbow
side. On the spring side recess each rail seat Ø14 × 1.5. Tap the Ø2.5
holes M3 for the board screws. Check the remaining 2 mm under the ties
and the 1 mm web between the guide and lead holes. Verify kerf and drill
tolerances before ordering.

1. On the bench fit each idler to its fork, then use two M3 × 8 screws from
   below. Bond the post guide into the Ø14.7 bore, with relief along the
   spindle axis. The guide shoulder rests on the spring side. Fit each
   metal spring seat in its register.
2. With the spring omitted, dry-fit a 97.5 mm tube, slide and independent
   cap. The M4 × 110 screw enters from below and engages 7 mm in the cap.
   Check thread runout, tube seating and locking. Test the gauge and remove it.
   Verify all six slides independently before introducing springs.
3. Fit the PCB template on 1.2 mm spacers with six M3 × 6 screws. Check
   screw reach, service loops and removal with the flange present.
4. The rotating clamp carries the bank through a Ø30 spigot in the Ø31
   relief, seated on the Ø14 register. The 62 mm projection includes the
   5 mm flange. Four M4 × 65 screws on a 16 mm square engage 7 mm into
   the clamp. The CAD shanks stop at the clamp face. Verify engagement
   and fit the flange before attaching the base. The flange has Ø7.6 × 2.8
   pockets for the tie heads and Ø4.5 key access. Verify the thin rim.
   Check access for the six M4 × 10 flange screws with the cartridges off.

The foremost magnet face at full stroke is 72.5 mm behind the pivot,
1.70 mm clear of the fork hardware. The flange clears by 14.20 mm. The rod check
uses cylinders up to 10 mm long with radius 68 mm + 0.30 × Z at the far
end, capped at 81 mm. This leaves 5.93 mm at the rods. The full Ø162 × 140
mm cylinder leaves 7.26 mm at the balance hardware. Check deflection,
leads and tolerance accumulation. The 0.5 mm radial gap around the spigot
needs a concentric drive and a way to transfer spring torque to the output.
That coupling, the hollow tendon path and clamp bending capacity remain
open. The flange STL is a gauge for a proposed metal part.

## Above or below the elbow

The default six adds an estimated 1.31 kg including its mount. The
mid-stroke centre lies 128 mm aft on the roll axis. The estimate uses
the 55 g servo, 5 g bearing, 10 g spring estimate, modeled metal volumes,
70% solid PETG, bare FR4 and magnet densities, plus 150 g distributed
like the assembly for adapters, electronics and wiring. Screw envelopes
approximate the threads. Reweigh and retune before powered operation.

`fit.md` gives added inertia with other joints held. Translate only the
bank from 90 mm above to 90 mm below, keeping the wrist and rods fixed.
At 90° lift and 90° fold this cuts the shoulder contribution from 0.528
to 0.278 kg·m². The elbow contribution stays near 0.036 kg·m² because
its radius hardly changes. At 90° lift and 150° fold the lower location
raises pan inertia by about 0.026 kg·m². With the forearm horizontal,
either placement adds about 1.64 N·m of rearward gravity moment at
the elbow. Vertical placement changes that moment in tilted poses.

Keep the bank above. At 45° flexion the lower nose intersects the upper
tube even at zero roll. The rod and balance screens also fail. A lower
installation would need a new load path and routing to the roll axis.

## First fit test

1. Print `test-nose`, `test-pcb`, `post-guide`, `board-spacer`, `spring-seat`,
   `rail-stop`, `slide`, `keeper`, `fork`, `idler` and one drum. Treat the
   printed seat, cap and plate as fit gauges for metal parts. No top fixture
   is required. Clamp only the base and align the template by the screw
   and lead holes. Leave the spring out.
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
tie seats, wiring service loops and board layout. The Ø5 cable corridor
does not establish connector clearance.

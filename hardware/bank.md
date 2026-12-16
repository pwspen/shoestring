# Symmetric rear tendon pack

The default arm carries the six-station bank as an unloaded fit
reference. `uv run main cad` includes it in the forearm component and writes
the fit pack beside the arm outputs under `bank/`. The simulator shows the
same open bank at mid stroke. The nose sits 75 mm behind the elbow along
forearm −X, with station 1 on +Z. It turns with forearm roll. The full-stroke
clearance check accounts for the taper where the rods pass the nose.

Set `enabled = false` under `[bank]` in `src/robot/arm/arm.toml` for the
bare arm. Standalone generation works with either setting.

A proposed aluminium flange connects the nose to the rotating rear clamp.
The solid shaft, clamp and plug still block the lines. The mount is a fit
study. The bank is excluded from simulated loads and the purchase list.
Use the estimate in `fit.md` for comparison. SolidCraft assigns placeholder
densities to the reference bodies.

## Six-line wrist and hand

`uv run main cad` also writes `build/tripod.json` for a six-station bank.
Run `uv run main sim --robot tripod` with an [SO-101 leader](../src/robot/robots/leader.md#tripod).
Add `--no-leader` for an automatic kinematic sweep. The arm's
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
spring and tendon terminations, retention and load testing. The SO-101
mapping, deep fold checks, balance settings, BOM and benchmark continue
to use the two-finger claw with virtual wrist and grip drives. The old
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
`service.glb` shows the relaxed bank with the board and Hall chips lifted
30 mm along Z and the cables and board screws removed.
GLB coordinates are metres. STLs and the SolidCraft command script `bank.json`
use mm. In a new SolidCraft design run the script as a batch. The script uses
spring and drum root envelopes and straight line segments. The mesh views add coils, the wrapped
idler path and a swept groove. The number of illustrated spring coils is
schematic. None of the displayed masses represent a weighed assembly.

## Layout

Z increases from the tube entrance toward the PCB. The default six uses
straight 110 mm rails parallel to Z. Each STS3215 stands along its rail,
with its shaft tangential to the bank and parallel to its 625 idler axle.
The 2 mm lines leave the idlers on a 14.5 mm radius inside the Ø34 opening.
Each fork lies on the same spoke as a flange screw on the 77 mm bolt circle.

The nose and rear retainer are flat aluminium blanks. The three DXFs are
through profiles only. Treat `board.dxf` as a mechanical template. Complete
the following operations on the metal plates before assembly. Dimensions
are nominal mm and the STLs include the recesses.

| Blank | Secondary operations |
|---|---|
| `nose.dxf`, 5 thick | From the elbow face counterbore the Ø3.4 pairs Ø6 × 3.2 deep and the six Ø4.5 rail holes Ø7.6 × 4.2 deep. Leave the flange holes on the 77 PCD through only. |
| `retainer.dxf`, 4 thick | Counterbore the Ø4.5 rail holes Ø12 × 3 from the PCB face for the nuts. Tap the Ø2.5 holes M3. Check socket access. |

The 0.8 and 1 mm lands under the rail hardware need a strength check.
Verify holes against actual stock, kerf and machining tolerances. The
printed spring seats locate the fronts of the tubes. The separate rear
stops pilot into the Ø15.3 holes and guide the magnet stalks. The PCB
carries no rail or spring loads. The plate radii include `nose_margin`
around the front supports and at least 2 mm outside the rear lead holes.

Each cartridge has one 5/16 inch OD × 0.065 inch wall tube, two short lands
in a relieved sliding bore, and a concentric compression spring. The motor
case seats on a ledge between the end walls of a printed pocket. The Ø10 stalk carries a Ø8 × 8
axial magnet through the rear PCB midplane at half stroke. The Hall chip
centre is 9 mm radially outward. Keep the cable away from the magnet
and measure the field with neighbouring motors powered.

The retainer carries a guide around the stalk with 0.25 mm nominal
radial clearance per side and relief along the spindle axis. At 16 mm offset it
begins to take twist at about 0.9° with a centred rail. Check drag,
wear and stalk bending. Guide contact can bias the force reading.

For service, unload the lines and let the slides rest at the rear stops.
Disconnect and clear the leads, remove the board screws
and lift the single PCB straight back. The retainer stays in place.
Each Ø12 window clears a straight Ø10 stalk.
The removal check sweeps the protruding stalk past the board and Hall
packages. Six stations leave about 1 mm nominal clearance. Verify
that margin with the template and real wiring. A single MCU and USB-C
connection are assumed. Connector access, power delivery and routing
on the board have yet to be designed.

## Selecting the common geometry

| Stations | Nose / rear Ø mm | Clearance envelope | Rail tilt | Rail cut | Adjacent gap |
|---|---|---|---:|---:|---:|
| 8 | 114 / 185 | Ø190 × 138 mm | 20° | 112.42 mm | 1.19 mm |
| 6 | 100 / 116 | Ø167 × 140 mm | 0° | 110.00 mm | 3.94 mm |
| 7 | 114 / 179 | Ø184 × 138 mm | 17.5° | 110.85 mm | 3.26 mm |

For each count, combine the maximum lip diameter (25 mm pitch) with
the widest winding (20 mm pitch) in every station. The six-station search
moves the common winding radius out in whole mm until the spring seats
clear the forks and all packing checks have at least 1 mm. At 43 mm the
closest seat clears a fork by 1.13 mm. The motor cartridges sweep outside
the two plates. The full-roll bound is Ø162 mm before the radial reserve.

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

The bank must follow roll. Bolting the nose to a squared-off stationary
fork would lock that motion. Leave the fork profile alone. The flange face
is perpendicular to the forearm, 75 mm aft of the pivot. Trial assembly order
with the arm supported and all springs removed follows.

1. Fit the Ø30 spigot of `flange-fit` through the provisional Ø31 openings
   in the driven pulley and spring cassette. Seat on the Ø14 rear register.
   The 47 mm projection includes a 5 mm flange. Four M4 × 50 screws on a
   16 mm square sit in 4 mm recesses and engage 7 mm into the clamp.
   The CAD shanks stop at the hub face. Check actual thread depth and runout.
2. Install the 625 wheel and pin in each fork, then secure the feet with
   two M3 × 8 screws from the recessed side of the nose before fitting
   the flange. Insert the M4 ties from the elbow face before covering
   their heads. Fit one M4 × 10 per station through the nose into the
   flange. Check tool access before fitting any cartridges.
3. Fit the seats, tubes, slides and rear stops over the ties. Use the
   straight bank’s Ø4.5 key holes in the flange to hold the tie heads
   while tightening the rear nuts. The nut models show across-corner envelopes.
   Use the under-head cut in `fit.md`. Check tool clearance, locking,
   thread runout, socket depth and tube seating without crushing the prints.
   The PCB comes last, with a 2.2 mm spacer and M3 × 8 per station on
   the straight bank. Printed M3 pilots
   are Ø2.5 for trial tapping. Check pullout before relying on threads.

The linkage check bounds the full roll with cylinders ≤10 mm long
through the taper. Their radii follow the outer end of each section
of a cone enclosing the full-stroke cartridge geometry. For six channels
its radius is 68 mm plus 0.30 × Z, capped at 81 mm. This leaves
4.93 mm to the rods. The nose clears the fork by 7.99 mm axially and the
flange by 2.99 mm. Against the frame and spring hardware the screen keeps
the entire Ø162 × 140 mm cylinder. The closest balance gap is 19.06 mm. Check deflection,
leads and tolerance accumulation. The 0.5 mm radial gap around the spigot
needs a concentric drive and a way to transfer spring torque to the output.
That coupling, the hollow tendon path and clamp bending capacity remain
open. The flange STL is a gauge for a proposed metal part.

## Above or below the elbow

The default six adds an estimated 1.28 kg including its mount. The
mid-stroke centre lies 130 mm aft on the roll axis. The estimate uses
the 55 g servo, 5 g bearing, 10 g spring estimate, modeled metal volumes,
70% solid PETG, bare FR4 and magnet densities, plus 150 g distributed
like the assembly for adapters, electronics and wiring. Screw envelopes
approximate the threads. Reweigh and retune before using this in dynamics.

`fit.md` gives added inertia with other joints held. Translate only the
bank from 90 mm above to 90 mm below, keeping the wrist and rods fixed.
At 90° lift and 90° fold this cuts the shoulder contribution from 0.517
to 0.273 kg·m². The elbow contribution stays near 0.036 kg·m² because
its radius hardly changes. At 90° lift and 150° fold the lower location
raises pan inertia by about 0.025 kg·m². With the forearm horizontal,
either placement adds about 1.63 N·m of rearward gravity moment at
the elbow. Vertical placement changes that moment in tilted poses.

Keep the bank above. At 45° flexion the lower nose intersects the upper
tube even at zero roll. The rod and balance screens also fail. A lower
installation would need a new load path and routing to the roll axis.

## First fit test

1. For the straight bank print a `spring-seat`, `rail-stop`, `board-spacer`
   and one each of `test-nose`, `test-retainer`, `test-pcb`, `slide`, `keeper`, `fork`,
   `idler` and a drum such as `drum-20mm`. Each STL contains one solid.
   Use supports for the fork, slide, boss overhangs and relieved sockets.
   The full-size nose, retainer and board template can wait. A board template is a
   mechanical dummy. Do not populate it.
2. Check the measured tube OD against the printed slide and socket bores.
   Both use 0.24 mm nominal diametral clearance. Clean the two lands together.
   Clamp the three test sections to a rigid jig using the matching straight
   side edges and aligning the arc centres on a common axis. The front datum
   is Z=0, the front of the retainer web Z=118 and board midplane Z=125.
   Keep the spring out at first.
   Insert a tube of the length in `fit.md` and dry-cycle through 20 mm.
   Confirm full support, both stops and free magnet passage.
   With the carriage relaxed, check that the board template slides
   straight off parallel to the tube.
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

The spring candidate is [Ashfield S.315](https://www.ashfield-springs.com/shop/compression-springs-11-20mm),
15.9 OD, 50.8 free, 20.3 solid, 4.51 N/mm. The model compresses it 2–22 mm.
That gives a minimum spring length of 28.8 mm and about 9 N preload. Below
preload or against a stop, the Hall position cannot resolve tension. Confirm
the allowable working deflection, end conditions and fatigue life separately.

Do not power or load these prints as an assembled drive. The gearcase is a
45.2 × 24.7 × 35 envelope with estimated 12.35 mm shaft setback. Verify the
horn adapter, bearing support, pin retention, printed threads, rail
tie seats, wiring service loops and board layout. The Ø5 cable corridor
does not establish connector clearance.

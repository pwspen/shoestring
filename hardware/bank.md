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
Run `uv run main sim --robot tripod` for a kinematic sweep. The arm's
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
Each finger closes 30° with 4.19 mm pull at an assumed 8 mm radius.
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

Z increases from the tube entrance toward the PCB. The nose carries the
spring and stop loads. The rails seat in blind angled sockets in the nose and
rear retainer. The retainer carries the rear stops independently of the PCB.
Use one Ø4.5 hole per station on a 77 mm bolt circle, a third of a station
ahead of each fork. The nose has a Ø34 opening.
The 2 mm lines enter on a 14.5 mm radius through one row of 625 idlers.

The elbow-facing plate ends just outside the inclined spring seats. Its
radius is the largest of the seat footprint, idler fork corners and flange
hole edges, plus `nose_margin`, rounded up to the next millimetre. The seat
footprint uses the major radius of the ellipse where the boss meets the
plate. The bosses flare out above that face. The default 1.5 mm land is
a fit allowance. Check plate stiffness and seat strength before loading.

Each cartridge has one 5/16 inch OD × 0.065 inch wall tube, two short lands
in a relieved sliding bore, and a concentric compression spring. The motor
case seats on a ledge between the end walls of a printed pocket. The Ø10 stalk carries a Ø8 × 8
axial magnet through the rear PCB midplane at half stroke. The Hall chip
centre is 9 mm away tangentially. Keep the cable away from the magnet
and measure the field with neighbouring motors powered.

The retainer carries a guide around the stalk with 0.25 mm nominal
tangential clearance per side and radial relief. At 16 mm offset it
begins to take twist at about 0.9° with a centred rail. Check drag,
wear and stalk bending. Guide contact can bias the force reading.

For service, unload the lines and let the slides rest at the rear stops.
Disconnect and clear the leads, remove the board screws
and lift the single PCB straight back. The retainer stays in place.
The window extends radially to clear the projected tip of the angled stalk.
The removal check sweeps the protruding stalk past the board and Hall
packages. Six stations leave about 0.75 mm nominal clearance. Verify
that margin with the template and real wiring. A single MCU and USB-C
connection are assumed. Connector access, power delivery and routing
on the board have yet to be designed.

## Selecting the common geometry

| Stations | Nose / rear Ø mm | Clearance envelope | Rail tilt | Rail cut | Adjacent gap |
|---|---|---|---:|---:|---:|
| 8 | 114 / 185 | Ø190 × 138 mm | 20° | 112.42 mm | 1.19 mm |
| 6 | 114 / 179 | Ø184 × 138 mm | 17.5° | 110.85 mm | 6.46 mm |
| 7 | 114 / 179 | Ø184 × 138 mm | 17.5° | 110.85 mm | 3.26 mm |

For each count, combine the maximum lip diameter (25 mm pitch) with
the widest winding (20 mm pitch) in every station. Follow the fixed
idler tangent inward in 0.5° rail tilt steps. Use the shallowest tilt
with 1 mm clearance in the packing checks, favouring the longer lead
on ties. Round the envelope radius up in whole mm with room for the
board pads. The rear retainer sits `radial_reserve` inside that radius.
See `angles.csv` for both output ends and both quarter-turn comparisons
inside the original diameter limit. The quarter-turns rotate the motor,
drum and rail about the incoming line with the seat planes fixed.
Neither clears the rear support requirements. The screen omits any
redesign of the magnet arm and guide those orientations would need.
See `fit.md` for the final dimensions and actual station order.

The inward-facing shaft sits 11.25 mm to the side of the nominal line.
Changing pitch moves the takeoff by at most 1.25 mm either way.
The path joins tangents to the drum and the fixed idler in perpendicular
planes. On the six, the peak out-of-plane angle at the idler reaches
1.12° at the large end and reverses sign across 22.5 mm. The maximum
drum fleet angle reaches 2.77° at the small end. The 10.22 mm spool allows
150 mm pull plus 20 mm sensing stroke at 2.3 mm lead. Dead wraps, knot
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
   the flange. Fit one M4 × 10 per station through the nose into the
   flange. Check tool access before fitting any cartridges.
3. Seat M4 ties in the angled recesses before closing the stack. They
   pass through the tubes. The nut models show across-corner envelopes.
   Use the under-head cut in `fit.md`. Check tool clearance, locking,
   thread runout, socket depth and tube seating without crushing the prints.
   The PCB comes last, with one M3 × 8 per station. Printed M3 pilots
   are Ø2.5 for trial tapping. Check pullout before relying on threads.

The linkage check bounds the full roll with cylinders ≤10 mm long
through the taper. Their radii follow the outer end of each section
of a cone enclosing the full-stroke cartridge geometry. For six channels
its radius is 58 mm plus Z × tan(17.5°), capped at 89.5 mm. This leaves
8.08 mm to the rods. The nose clears the fork by 7.99 mm axially and the
flange by 2.99 mm. Against the frame and spring hardware the screen keeps
the entire Ø179 × 138 mm cylinder. The closest balance gap is 4.04 mm. Check deflection,
leads and tolerance accumulation. The 0.5 mm radial gap around the spigot
needs a concentric drive and a way to transfer spring torque to the output.
That coupling, the hollow tendon path and clamp bending capacity remain
open. The flange STL is a gauge for a proposed metal part.

## Above or below the elbow

The default six adds an estimated 1.22 kg including its mount. The
mid-stroke centre lies 130 mm aft on the roll axis. The estimate uses
the 55 g servo, 5 g bearing, 10 g spring estimate, modeled metal volumes,
70% solid PETG, bare FR4 and magnet densities, plus 150 g distributed
like the assembly for adapters, electronics and wiring. Screw envelopes
approximate the threads. Reweigh and retune before using this in dynamics.

`fit.md` gives added inertia with other joints held. Translate only the
bank from 90 mm above to 90 mm below, keeping the wrist and rods fixed.
At 90° lift and 90° fold this cuts the shoulder contribution from 0.493
to 0.261 kg·m². The elbow contribution stays near 0.035 kg·m² because
its radius hardly changes. At 90° lift and 150° fold the lower location
raises pan inertia by about 0.025 kg·m². With the forearm horizontal,
either placement adds about 1.56 N·m of rearward gravity moment at
the elbow. Vertical placement changes that moment in tilted poses.

Keep the bank above. At 45° flexion the lower nose intersects the upper
tube even at zero roll. The rod and balance screens also fail. A lower
installation would need a new load path and routing to the roll axis.

## First fit test

1. Print one each of `test-nose`, `test-retainer`, `test-pcb`, `slide`, `keeper`, `fork`,
   `idler` and a drum such as `drum-20mm`. Each STL contains one solid.
   Use supports for the fork, slide, boss overhangs and relieved sockets.
   The full-size nose, retainer and board template can wait. A board template is a
   mechanical dummy. Do not populate it.
2. Check the measured tube OD against the printed slide and socket bores.
   Both use 0.24 mm nominal diametral clearance. Clean the two lands together.
   Clamp the three test sections to a rigid jig using the matching straight
   side edges and aligning the arc centres on a common axis. The front datum
   is Z=0, the front of the retainer web Z=114 and board midplane Z=122.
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
   A 60 N line load at the nominal 36 mm offset gives
   2.15 N·m about the slide. Even an aligned line can bind a short bearing.
   Verify drag at low loads before considering higher loads or full assembly.

The spring candidate is [Ashfield S.315](https://www.ashfield-springs.com/shop/compression-springs-11-20mm),
15.9 OD, 50.8 free, 20.3 solid, 4.51 N/mm. The model compresses it 2–22 mm.
That gives a minimum spring length of 28.8 mm and about 9 N preload. Below
preload or against a stop, the Hall position cannot resolve tension. Confirm
the allowable working deflection, end conditions and fatigue life separately.

Do not power or load these prints as an assembled drive. The gearcase is a
45.2 × 24.7 × 35 envelope with estimated 12.35 mm shaft setback. Verify the
horn adapter, bearing support, pin retention, printed threads, angled
tie seats, wiring service loops and board layout. The Ø5 cable corridor
does not establish connector clearance.

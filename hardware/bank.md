# Symmetric rear tendon pack

The default arm carries the mixed eight-station bank as an unloaded fit
reference. `uv run main cad` includes it in the forearm component and writes
the fit pack beside the arm outputs under `bank/`. The simulator shows the
same open bank at mid stroke. The nose sits 70 mm behind the elbow along
forearm −X, with station 1 on +Z. It turns with forearm roll. The full-stroke
clearance check reserves a cylinder around the open assembly.

Set `enabled = false` under `[bank]` in `src/robot/arm/arm.toml` for the
bare arm. Standalone generation works with either setting.

The current solid roll shaft and plug block these lines. The gap to the
drive is reserved for a future hollow roll interface. No physical mount
or through-routing is modeled. The existing wrist drives, joint controls,
purchase quantities and simulated mass and balance remain unchanged.
SolidCraft assigns default density to the reference bodies, so its total
mass includes placeholder volumes. Do not use it to size the springs.

## Generate and inspect

Pass one ordered list of drum diameters to build **one** assembly.

```bash
mise run bank                            # default mixed eight in arm.toml
mise run bank 20 25 22 24 21 23 25 20    # same bank, explicit order
mise run bank 25 20 22 21 24 23 20       # smaller seven-station bank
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
30 mm along Z and the cables removed.
GLB coordinates are metres. STLs and the SolidCraft command script `bank.json`
use mm. In a new SolidCraft design run the script as a batch. The script uses
spring and drum root envelopes and straight line segments. The mesh views add coils, the wrapped
idler path and a swept groove. The number of illustrated spring coils is
schematic. None of the displayed masses represent a weighed assembly.

## Layout

Z increases from the tube entrance toward the PCB. The nose carries the
spring and stop loads. The rails seat in blind angled sockets in the nose and
rear retainer. The retainer carries the rear stops independently of the PCB.
Use one Ø4.5 hole per station on a 71 mm bolt circle and Ø34 passage as provisional
roll interface datums. Nothing may project into the existing fork clearance.
The 2 mm lines enter on a 14.5 mm radius through one row of 625 idlers.

The elbow-facing plate ends just outside the inclined spring seats. Its
radius is the largest of the seat footprint, idler fork corners and flange
hole edges, plus `nose_margin`, rounded up to the next millimetre. The seat
footprint uses the major radius of the ellipse where the boss meets the
plate. The bosses flare out above that face. The default 1.5 mm land is
a fit allowance. Check plate stiffness and seat strength before loading.

Each cartridge has one 5/16 inch OD × 0.065 inch wall tube, two short lands
in a relieved sliding bore, and a concentric compression spring. The motor
case bears against the flat on the slide. The Ø10 stalk carries a Ø8 × 8
axial magnet through the rear PCB midplane at half stroke. The Hall chip
centre is 9 mm away tangentially. Keep the cable away from the magnet
and measure the field with neighbouring motors powered.

For service, unload the lines and let the slides rest at the rear stops.
Disconnect and clear the leads, remove the board screws
and lift the single PCB straight back. The retainer stays in place.
The window extends radially to clear the projected tip of the angled stalk.
The removal check sweeps the protruding stalk past the board and Hall
packages. Eight stations leave about 0.68 mm nominal clearance. Verify
that margin with the template and real wiring. A single MCU and USB-C
connection are assumed. Connector access, power delivery and routing
on the board have yet to be designed.

## Selecting the common geometry

| Stations | Nose / rear Ø mm | Clearance envelope | Rail tilt | Rail cut | Adjacent gap |
|---|---|---|---:|---:|---:|
| 8 | 114 / 185 | Ø190 × 140 mm | 20° | 116.55 mm | 1.19 mm |
| 7 | 116 / 173 | Ø178 × 140 mm | 15.5° | 113.85 mm | 1.39 mm |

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
planes. On the eight, the peak out-of-plane angle at the idler reaches
1.11° at the large end and reverses sign across 22.5 mm. The maximum
drum fleet angle reaches 2.73° at the small end. The 10.22 mm spool allows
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

The external screens use a cylinder 70 mm behind the elbow. They check the
existing elbow rods, upper arm, fork, bridge, folded frame and balance hardware
at the model's permitted angles. The nearest fork surface is only about 3 mm
away axially. Fasteners, connector bends, structural deflection, dynamics and
the future hollow bearing stack still need verification.

## First fit test

1. Print one each of `test-nose`, `test-retainer`, `test-pcb`, `slide`, `fork`,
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
3. Check the loose servo, spline position, idler, lead exit and cable bend
   against the templates. The 625 fits the idler, with a nominal 5 mm axle.
   Use the assembly GLBs as a positioning reference. The fork feet and servo
   land need external fixturing. The drum has a clearance pilot only.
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
45.2 × 24.7 × 35 envelope with estimated 12.35 mm shaft setback. Mount ears,
horn adapter, radial bearing support, anti-rotation key, physical attachment
of the fork, angled tie seats, wiring service loops and board layout are
unresolved. The guide must take twist loads before the stalk touches the PCB.
The Ø5 cable corridor does not establish connector clearance.

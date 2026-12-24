# Three-cell wrist and finger bench

Run `mise run wrist-rig` and unpack `build/wrist-rig/wrist-rig.zip`.
Open `bare.glb` for the cell mounting layout, `assembly.glb` for the three stations at mid stroke or `cutaway.glb`
for one with the near cheek hidden. GLBs use metres. Print the STLs in mm
at 100%, as oriented. Each file holds one piece.

**Unpowered prototype for light hand pulls.** Clamp the deck, wear eye
protection and keep clear of the recoil path. Start below 1 N. Stop for
cracking, rubbing, slip, zero drift, spring bow or contact with a stop.
The nominal cell range and ideal force curve give no structural rating.
No powered test, controller or three-channel firmware is included.

## What to print

| STL | Bare rig | Add per sensing station |
|---|---:|---:|
| tower | 1 | |
| backer | 1 | |
| deck | 1 | |
| saddle, slider | | 1 each |
| cheek, collar | | 2 each |
| rim | | 3 |

Start with one module. Trial PETG, 0.16–0.20 mm layers, five walls and
six solid layers on each face. Slice the backer, plate, screw lands,
slider and rims solid. Inspect horizontal pilots and bridge roofs.
Use removable support where needed under pulley lips. Deburr grooves,
clean bores and dry-fit one bearing and guide before printing repeats.
The 162 × 166 deck fits a 180 square bed without a wide brim.

## Geometry and fasteners

All dimensions below are mm. Z = 0 is the underside of the Ø75 × 5
plate. The Ø50 × 100 tower has a clear Ø30 bore. The top at Z = 105
takes six M3 inserts on a Ø40 circle at 30° + 60° increments from the
first radial station. The pilots are Ø4.1 × 8. Leave room for lines
exiting at R68.40 and pulleys reaching Z = 104.5. A separate adapter
would be needed for the arm's square tool pattern.

1. Check insert pilot sizes against your actual inserts on scrap first.
   The three tube flats at 0°, 120° and 240° take four M3 inserts each
   in Ø4.1 × 7 pilots at ±5 across the flat and Z = 41, 84. Fit them
   flush before installing the beams. Leave unused stations empty.
2. Align the 6 thick ribbed backer under the plate. Each cell uses the
   close pair of Ø4.5 holes. The centres are 32.2 out along a normal
   at −61.918° from the corresponding station, then ±4.85 along the
   tangent. Install the three 75.2 × 12.7 square beams pointing in the
   same sense around the tower. The two threaded M4 centres must be 5
   and 14.7 from the fixed end. Check the marked load axis and sign
   for an upward pull. The nominal beam-to-tube gap is only **0.85**.
3. From underneath use six M4×20 socket screws, each with an Ø8 × 1
   steel washer, the backer, plate and an Ø8 × 3 rigid spacer against
   the fixed end only. This leaves 5 engagement. Verify thread depth.
   Mark for slip. At a hypothetical 49 N pull the 65.2 lever about the
   rear screw gives about 329 N at the other screw (49 × 65.2 / 9.7,
   ideal two-point reaction). The backer and R2.5 root spread that
   local load. Printed material, creep and fastener preload need testing.
4. Install three M4 inserts in the deck posts (Ø5.6 × 10 pilots).
   Use three M4×20 from above at R31.75 between the pairs, Ø8 × 1
   washers, 8 nominal engagement. Do this before fitting any modules.
   The deck slots below the cell pairs admit a driver. Secure both rear
   ears via the Ø5.6 holes and restrain the front edge against tipping.
   With the deck omitted, provide equivalent rigid support at the three
   single holes and clearance below the heads.
5. Put the pull centre 5 from each free end. The view assumes a clear
   through hole for 2 mm UHMWPE and a smooth Ø8 × 1 stop washer with
   Ø2.8 hole underneath. Verify the actual bore, protect the line from
   threads with a smooth liner and proof-test the stopper separately.
   The liner and knot are omitted. If blind, use a compatible low-profile
   fitting and recheck clearance under the lower pulley. Keep the flexing
   section and wires free. Calibrate each bare beam vertically first.

## Electronics deck

The [Waveshare Bus Servo Adapter (A) drawing](https://www.waveshare.com/img/devkit/accBoard/Bus-Servo-Adapter-A/Bus-Servo-Adapter-A-details-size.jpg)
shows a 42 × 33 PCB, 37 × 28 centres and Ø2.5 holes. Put the power and
USB edge toward the front. Use four M2 fasteners. The other side shows
a trial 90 × 70 perfboard with 84 × 64 centres for the KB2040 and three
HX711 breakouts. Use the 3.6 wide slots with M3 hardware and washers or
insulated ties. Allow 6 mm insulating standoffs under both boards and raise
the deck on equal rigid spacers to clear fasteners underneath. Check the
real PCB holes, solder joints, populated height and connector exits. Only
bare board envelopes and standoffs are shown. Strain-relieve cables on
the deck. Separate bridge leads from servo power. The existing single
HX711 bench program only reads one channel.

## Fit one module

In the cutaway, the spring pushes the centre wheel out to the right.
Use a nonmagnetic guide and nearby hardware where practical. Verify
magnet response with all steel, springs and neighbouring modules present.

1. Fit a low-friction **5 ID × 8 OD × 10** plain bushing flush in the
   saddle's Ø8.1 bore. Check the actual retention method and running
   clearance. Secure a smooth Ø5 × 40 pin 10 deep in the slider's
   Ø5.1 blind hole. Bond where needed, keeping adhesive off the sliding
   surfaces. Bond one Ø10 × 6 collar concentrically to each spring face
   around the pin path. Confirm free travel by hand.
2. Bond an axially magnetized Ø5 × 4 disc flush in the slider side
   pocket, facing the sensor. The fixed carrier assumes 14 × 34 × 1.6,
   two Ø2.8 holes 27 apart vertically and the sensor centred between them.
   Fit it to one cheek with two M2.5×10 screws from inside and nuts
   outside. Slots give ±4 radial trim. Position the die toward the window.
   Check the package and solder clear the moving fork and magnet.
3. Bolt the saddle to the flat with four M3×16 socket screws (6 nominal
   engagement). Mount both cheeks with four M3×35 through screws and
   M3 nuts. The two round axle holes sit at Z = 38 and 92. Keep
   the same orientation as the cutaway. Check the 19 inside spacing.
4. Trial compression spring per module: OD 13, wire 1, free 22,
   **assumed** 1.5 N/mm and 7 solid. Check the measured rate, ID, ends,
   solid height and allowed working stroke. It spans 21 to 15 installed.
   Restrain the spring over both collars and slide the pin through the
   bushing. The tube relief accepts the projecting end. The pin engages
   at least 9 of the bushing. Keep the slider restrained until retained.
5. Centre one 625 bearing (5 × 16 × 5) in each 6 wide rim, bore Ø16.08.
   Retain the outer ring securely, checking wobble and free spin. Insert
   the middle wheel between the fork ears with **1.5 per side** of
   Ø8 inner-race spacers (5.1 bore). Pass a Ø5 × 30 shoulder screw with
   M4 × 8 thread through both long slots, the fork and wheel stack.
   Fit an Ø8 × 1 washer with Ø4.3 bore and a secured M4 nut against
   the shoulder. Leave the cheeks free. The 29 outside span gives
   1 total end float. Confirm the axle slides without bearing on the
   slot sides. The 11 × 5.6 slots limit rotation and stop travel at 6.
6. Fit both fixed wheels through the round holes the same way, using
   **7 per side** of inner-race spacers instead. Verify shield clearance
   and line alignment. Thread up the tower side of the bottom wheel,
   around the outside of the moving wheel and up the tower side of the
   top wheel. Keep both tails vertical at R68.40. A future tool needing
   another radius should supply a separate redirect above the rig.
7. To remove, unload and unthread, then restrain the slider, push slightly
   inward, remove its axle and let the spring expand slowly under control.
   Withdraw the pin and spring before removing cheeks or saddle.

## Calibration and limits

The estimated slider force is the spring rate times compression. Each
inclined line segment contributes tension times sin(θ) radially, with θ
measured from vertical along the internal common tangent. Thus ideal
tension is spring force / (2 sin θ). The radius at the line centre is
11 and the vertical axle spacing is 27. The two vertical tails stay
fixed in radius while the internal path shortens.

| Inward stroke | Spring force | Ideal tension | Line paid out |
|---:|---:|---:|---:|
| 0 mm | 1.50 N | 0.91 N | 0 mm |
| 3 mm | 6.00 N | 3.96 N | 4.76 mm |
| 6 mm | 10.50 N | 7.89 N | 9.04 mm |

The endpoints are onset of motion and first stop contact. Outside that
interval the Hall signal cannot resolve changes in tension. Tare and
calibrate each cell with known vertical loads. Compare the Hall reading
against the cell on slow loading and unloading sweeps, checking hysteresis,
repeatability, monotonicity, saturation and zero return. The estimate
excludes friction, braid compression and spring tolerances.

Adjust the trial `Spring` in `route.py` and `Hall` in `cassette.py` under
`src/robot/arm/wrist_rig/` and rerun the task for different hardware.
The generator checks nominal solid overlaps at 0.25 mm steps and writes
`calibration.csv`. Recheck tolerances and the printed assembly manually.

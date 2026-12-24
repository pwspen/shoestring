# Wrist and finger bench with top-mounted STS3215 winches

Run `mise run wrist-rig` and unpack `build/wrist-rig/wrist-rig.zip`.
Open `assembly.glb` for three winches, `six.glb` for the expanded bench,
`bare.glb` for the three drives without spring modules and
`cutaway.glb` for one module with its near cheek hidden. The GLBs are
in metres. Print the STLs in mm, at 100%, as oriented.

Each horizontal servo sits on top of its load cell. The drum faces the
tower and the single tendon goes directly up to the lower spring pulley.
At mid winding the vertical pull aligns with the outer free-end screw.
The three-drive rig rests on the Ø75 backer, with the wrist face 162 mm
above the bench. With six drives the second plate rests on the bench and
the wrist face is 204 mm high. The screw heads clear the bench by at
least 1 mm nominally. No separate foot or bench fasteners are used.

The winch carries both the upward line force and its own weight.
Tare with the servo installed and a slack loop in the supported cable. After taring, an ideal static
1 N pull gives a 1 N change at the cell. Pay out to release. A return
spring, gravity or another external load has to pull the line back out.

**Unpowered prototype for hand testing.** Use a flat, nonslip surface.
The narrow base can tip with a side pull or an off-centre tool. Support
the fixed tower when handling the rig. Keep the beams and winches clear.
Wear eye protection and stay clear of recoil. Begin below 1 N with the
servo disconnected. Stop for rocking, sliding, binding, loose fasteners,
line wear, zero drift, cracks or contact with a travel stop. No stiffness,
fatigue or powered load rating is established. Before powering, provide
guards, independent load and travel limits, a safe shutdown and an
appropriate controller. This kit supplies no electronics or firmware.

## Check before printing

- Check the 75.2 × 12.7 × 12.7 beams for **two M4 threads at each
  end**, centred across the width. The design assumes both pairs have
  the measured fixed-end spacing of 9.7, at 5 and 14.7 from the nearest
  end. Check 5 usable engagement from below on the fixed end and 4
  from above on the free end, allowing clearance for screw tips. Confirm
  the marked load direction and rigid end lengths. Do not drill the beam.
- Confirm the ST3215-C047 case, horn offset and connectors against the
  actual STS3215. The case envelope is 24.73 × 34.8 × 45.23 with the
  shaft 12.5 from the short end. The horn face is provisionally 5 in front
  of the case. Check wire exits, strain relief and the centre screw.
- Try one cradle and drum before duplicating them. Choose ordinary
  M3 nuts (5.5 across flats × 2.4) and M4 nuts (7 × 3.2). Test their
  fit in the side slots. Use socket heads unless otherwise specified.

| STL | Quantity |
|---|---|
| tower, backer | One each for either bench |
| second-plate, spacer-tube | One each for six drives only |
| cradle, drum | One each per drive |
| saddle, nut-cheek, head-cheek, slider | One each per spring module |
| collar, rim | Two collars and three rims per spring module |

Start with PETG, 0.16–0.20 mm layers, five walls, six solid layers on
each face. Make screw lands, backer, drum, rims and slider solid.
Print the cradle on its beam seat. Support the overhanging rear floor
and sleeve roof as needed. Print the backer and second plate with the
screw recesses up, then flip for assembly. Clear the seat channel,
holes and nut slots. Deburr the surfaces that rest on the bench.

## Build a drive before fitting it to the tower

1. Seat the empty cradle on the last 19.7 of the beam. Its 13.2 wide
   channel keys against the 12.7 wide bar. Install **two M4×10 button
   heads** from above through the 6 thick pad into the threaded pair.
   Use heads no larger than Ø7.6 × 2.2. Tighten evenly before fitting
   the drum, which covers the driver paths. Check that the cradle
   contacts only the rigid end, with no twist or slip. Mark the joint
   and recheck it after loading.
2. Slide an M4 nut down into the keeper slot on top. With the horn
   removed, slide the servo sideways into the open rear of the sleeve.
   Align the output spline with the Ø25 opening and seat the case
   against the front flange. Keep the leads clear. Secure with an
   M4×12 through an Ø18 × 1.5 washer bearing on the case. Check that the
   washer contacts the case before the housing. Avoid crushing the case.
3. Fit the splined Ø19.95 horn with its centre screw. Check clearance
   through the drum's Ø6.8 centre. Seat the drum with four M3×6 screws
   on the horn's Ø14 bolt circle through the four wells (2 nominal
   thread engagement). Confirm tip clearance, no rubbing or wobble and
   full horn seating. The nominal gap from drum to flange is 1.
4. Thread the 2 mm UHMWPE from the groove out the offset port and secure
   a stopper on the free face. Check knot retention and clearance. Follow
   the groove for 2⅛ turns at centre. Lead straight up on the tangent
   above the outer free-end screw. Radius at line centre is 15, pitch
   3.2. The initial geometric check covers ±⅛ turn (±45°, about ±11.8
   line travel). The lead moves ±0.4 across the drum. Check the real
   winding direction, exit angle and slack by hand. Allow for the lead
   to the first guide, 34 on the upper tier and 74 on the lower tier.
   Verify line tracking under tension. The geometry approximates the
   guide contact as fixed through this small change of exit angle.

## Assemble the central stack

Z = 0 is the underside of the Ø75 × 5 upper plate. The Ø50 × 145 tower
has a Ø30 clear bore. At Z = 150 the wrist face takes six M3 screws on
a Ø40 circle at 30° + 60° increments from the first radial station.
Slide plain M3 nuts through the six outside slots under the lip. The
screws should project about 8 below the mating face (e.g. M3×12 through
a 4 thick part), less than the 9.5 blind depth. Keep future tools clear
of the R68.40 lines and pulleys reaching Z = 149.5.

1. Fit the M3 saddle nuts from inside the tower into the hex recesses
   at ±5 across each working flat and Z = 86 and 129. Use a small dab of
   adhesive on one flat to retain each if needed. Keep threads clean.
   For six drives, also slide three M4 nuts into the outside slots at
   the tube root. These slots stay empty on the three-drive bench.
2. Support the drives while bolting the fixed beam ends to the upper
   plate with the 12 thick backer underneath, pockets down. The pockets
   leave 6 under each washer. Each pair is 32.2 out on
   a normal at −61.918° to its radial station, then ±4.85 along the
   tangent. Feed two M4×20 screws per cell from below through Ø8 × 1
   steel washers, backer, plate and Ø8 × 3 rigid spacers at the fixed
   end only. Confirm 5 engagement without bottoming. Beam clearance to
   the tube is only **0.85**. At a hypothetical 49 N pull the 65.2
   lever about the rear screw gives about 329 N at the other screw
   (49 × 65.2 / 9.7, ideal two-point reaction). Check creep and slip.
3. For three drives the six cell screws already secure the backer.
   Leave the three Ø40-circle tie holes open. Check that no hardware
   projects below the backer and that the rig sits flat without rocking.
4. For six drives, unload and support the upper assembly. Preassemble
   the second plate with its own beams and winches using the same
   M4×20 stacks. The pockets in the 19 thick plate leave 11 at the
   beam mounts. Put the 23 high printed spacer tube under the backer,
   then the second plate, pockets down, with drives at 60°, 180° and
   300°. Align the tie holes. Fit **three M4×60** with Ø9 × 1 washers
   from below through the recessed inner holes into the M4 nuts at
   the tube root. Check thread engagement, tip clearance and stability.
   The new beams sit 40 below the originals. Fit the three additional
   spring modules and recalibrate.

Leave the servo harnesses loose enough for cell deflection. Never use
a fixed support under a winch during measurement. Tare each fully wired
drive and verify scale and sign at multiple wrap positions with known
vertical pulls. Check cross-talk with the other lines loaded. Weight
offset, eccentric loading, cable drag, motor acceleration and guide
friction can all affect readings. The views omit wires, stopper and
centre screw.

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
3. Assemble cheeks to saddle **off the tower** with four M3×25 screws
   from the recessed head cheek into the nut cheek's outer hex pockets.
   Flush ends keep neighbouring modules clear. Check 19 inside spacing.
   Bolt the saddle to the flat with four M3×20 screws into the captured
   nuts before fitting wheels. Keep the two fixed axles at Z = 83 and 137.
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

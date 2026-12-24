# Split camera trial

**HOLD fabrication and powered motion.** Each support is a printed arm socket,
one straight 8 mm carbon tube and a printed camera socket. The socket bodies
carry the mounting interfaces directly. The clamp screws bear on printed
ears clear of the carbon. There are no intermediate joints or support rods.

Run `mise run vision` for `build/vision/report.md` and the metre-scale GLBs.
`detail.glb` isolates the mounted cameras. `optics.glb` adds three optical
axes for inspection. `assembly.glb` and `folded.glb` include provisional cable
paths on the complete arm. Teal marks the bases and orange the camera ends.
The red and green wires are UVC, blue is depth. Change the study in
[arm.toml](../src/robot/arm/arm.toml) under `[vision]` and bought part dimensions
in [catalog.toml](../src/robot/arm/catalog.toml) under `[cameras]`.
The installed [split arm](split.md), simulation and BOM stay unchanged.

## Aligning the 8 mm carbon supports

Use `alignment.glb` to see the three supports on one table before fitting the
electronics. `HOLD_*_socket.stl` are the six trial prints in mm, exported flat
down in assembly orientation. Check supports, layers and nut access separately
before choosing a print orientation. Keep each upper, lower and depth pair
together. Root is the arm end and tip carries the PCB saddle or depth ear strip.

| Support | Nominal cut | Seated each end | Visible tube | Solid PETG estimate for both ends |
|---|---:|---:|---:|---:|
| Upper UVC | 55 mm | 16 mm | 23 mm | 9.3 g |
| Lower UVC | 55 mm | 16 mm | 23 mm | 9.3 g |
| A010 | 140 mm | 16 mm | 108 mm | 8.1 g |

Total tube stock is 250 mm plus kerf and squaring. The estimate excludes
tube, bolts, optics, bonding pads and cables. Weigh the prints and recheck balance
before powered use. The model assumes **8 mm outside diameter**. The 6 mm
inside diameter is illustrative. Confirm wall thickness and crush resistance.

1. Measure the OD at both ends and at several angles.
   After design release, use the `HOLD_fit_*` coupons (8.10, 8.20, 8.30 mm)
   to select the smallest bore that slides fully home by hand without binding.
   Nominal trial is 8.20 mm. The 1.5 mm split provides take-up. Keep the
   laminate intact and keep bolt tips off the carbon.
2. Before installing electronics, seat one ordinary M2 hex nut in each
   4.3 mm across-flats × 1.9 mm pocket. Start one M2 × 14 socket screw per
   end through the 3.4 mm hole. Both heads on each support face the same side.
3. Seat the tube against both internal shoulders. Set both 19 × 9 mm flats
   on a clean, rigid plate. The axis is 6.6 mm above it at both ends. With the
   slits up, check for rocking and confirm the exposed length in the table.
4. Hold both flats down and tighten alternately from the side. Check for
   twist and axial slip after lifting. Reject a closed slit, a cracked print
   or any ovalisation. Tightening torque and retention are unqualified.

The bench sets relative rotation and the stops set spacing. Check the fixed
camera alignment and calibrate after installing the modules. The generator checks the complete printed
ends for flat contact, and tests check a 7 mm driver path and shoulder depth.

## Hand dimensions in mm

Use the wrist pivot as origin, +X towards the fingers, +Y towards the thumb,
+Z towards the index at zero tilt. Aim both barrel fronts at the closed pinch
(136.7, 0, 0). Yaw the pair together 30° around +Z through that point to move
the lower board away from the splay housing. Route the plugs out on the −Y side.

| Barrel front to pinch | X | Y | Z upper / lower | Lens spacing | Required full cone at pinch / approach |
|---:|---:|---:|---:|---:|---:|
| 80 | 87.7 | −28.3 | ±56.6 | 113.1 | 41° / 77° |
| **95** | **78.5** | **−33.6** | **±67.2** | **134.4** | **35° / 71°** |
| 110 | 69.4 | −38.9 | ±77.8 | 155.6 | 30° / 65° |

Use the 95 mm pair for the bench study. The other distances compare optics.
Changing the focus distance requires different fixed ends. Set `working`,
regenerate and recheck mounting faces, tube lengths and all clearances.

- The −Y M3 palm heads at (Y,Z) = (−16,±16) retain the two integral feet.
  Allow 2 mm more screw grip. Each socket flares directly into its foot.
  A return lip follows the top or bottom palm edge to resist twisting.
  Confirm lip clearance, screw engagement and resistance to reversing torque.
- Each tube seats directly behind the short end of a windowed PCB saddle.
  Two deep edge ribs stiffen the cable end. The open trough has two lacing
  slots. Verify adhesion and add positive board restraint before powered use.
- Owner measurements per board are 14.9 × 35.1 × 1, Ø10 barrel 12.2 high,
  connector 3.1 high. Viewed from the lens with the plug down, the centre is
  about 6 from the right and top. The two approximate hole centres are (2,2)
  and (8.75,22.5) from top left. Ø2 is a visual placeholder. Trial trays use
  a 1 mm backing pad. Check the underside, connector footprint and lacing fit.
- At 95 mm both see 81/81 samples of a 40 mm square at half opening, 39/81
  at 10% opening and 8/81 at pinch. The contact patch disappears behind the
  pads. Use the last visible pose and tendon feedback for closure. The 90°
  separation suits identified features. Occlusion and perspective differences
  complicate dense matching. Calibrate intrinsics, distortion and the relative
  pose after securing the boards. Check exposure timing on moving targets.

## Depth camera

Measure X from the elbow along the rolling shaft, transverse offsets from its
centreline. Place the assumed receiver at (250,60,103.9), radius 120, clocked
30° from +Z towards +Y. Aim at (645.8,0,0), 100 ahead of the straight pinch.
Range to pinch is 319 mm. The [A010 datasheet](datasheets/sipeed-maixsense-a010-datasheet-rev1.0.pdf)
gives 200–2500 mm, 23.25 × 40.70 × 10.50 and Ø3 holes 17.25 apart. Verify
which window receives, plug side and space for the actual USB-C overmould.

All five fixed radial posts crossed a tendon during roll. The root socket
spreads into two 2 mm feet under the upper guide screws at X 363.1, Y ±9,
Z 25. The 140 mm carbon tube reaches the sensor directly. Its other socket
ends in a 23.25 × 6 mm strip bolted through both A010 ears on the 17.25 mm
pattern. Keep the screen exposed. Verify ear thickness, washer and nut
access, screw lengths, twisting under cable pull and flex of the stock guide.
Changing the clock angle requires new ends. Only the +40° and +30° candidates
pass the common-plane check.

At half opening the selected placement sees 66/81 pinch samples versus 26/81
directly above at radius 110. On approach the counts are 81 and 79. At −40° pitch the
selected view falls to 1/81 on approach. The boom follows roll only. Optical
counts use ideal rays through modeled solids without lens cropping, USB wires,
object geometry, reflection or focus effects. Verify with a printed grid at
80, 95 and 110 mm and with the depth feed over a range of wrist angles.

## Wiring and clearance limits

Keep 15 mm straight out of each UVC plug, including a 6 mm lacing trough.
Slack estimates assume loop restraints at (330,−105,±32) and (330,105,0) for
depth. These and the elbow and upper-arm ties are reference points only.
There are no rigid stays to those points. Reroute and recheck with actual
anchor locations before using the proposed lengths. Each section gets the longest sampled endpoint
distance plus 15 mm, with excess stored in an outward bow. Allow about 790 mm
top and 770 mm bottom to the upper tie, plus the remaining run to the host.

For a uniform 1 m, 17 g cable, sharing the wrist loop between both ends puts
about 2.3 g per lead on the hand, or 4.4 g if it bears the full wrist section.
First support at the elbow gives about 11 g each. Unsupported leads add up to
34 g versus 4 g for the two boards. These are mass allocations. Measure cable
length, jacket diameter, connector masses, actual drag, twist, bend limits and
bracket mass. The long loose loops need physical snag and fatigue tests.

The 119 sampled configurations cover the tapered wrist, independent roll with
bank at zero, open and pinching hands, and a guided fold at three lifts. At the
selected setting the closest root-to-bearing gap is 0.70 mm, the shoe clears
the flare by 0.95 mm and two leads pass within 1 mm during folding. Mounts
clear modeled moving lines by 4.16 mm. Check those locations first on an
unpowered fixture. Sampling omits continuous and combined extremes, attachment
contacts, loop self-contact, surroundings, tolerances and dynamic deflection.

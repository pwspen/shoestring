# Split camera trial

**HOLD fabrication and powered motion.** Start with the two UVC cameras on the
hand and the A010 on the rolling guide. Use the depth map for the approach and
the two hand views for final alignment. Test focus before committing the slots.

Run `mise run vision` for `build/vision/report.md` and four metre-scale GLBs.
`detail.glb` shows the hand, wrist, mounts and optical axes. `assembly.glb`
includes the full arm and loom, and `folded.glb` shows the indexed fold.
Teal marks the arm ends, orange the camera ends. The UVC
leads are red and green, the A010 lead blue. Change trial settings in
[arm.toml](../src/robot/arm/arm.toml) under `[vision]` and bought part dimensions
in [catalog.toml](../src/robot/arm/catalog.toml) under `[cameras]`.
The installed [split arm](split.md), simulation and BOM stay unchanged.

## Aligning the 8 mm carbon supports

Use `alignment.glb` to see the three supports on one table before fitting the
electronics. `HOLD_*_socket.stl` are the six trial prints in mm, exported flat
down in assembly orientation. Check supports, layers and nut access separately
before choosing a print orientation. Keep each upper, lower and depth pair
together. Root is the arm end and tip carries a rail or depth tray.

| Support | Nominal cut | Seated each end | Visible tube | Solid PETG estimate for both ends |
|---|---:|---:|---:|---:|
| Upper UVC | 55 mm | 16 mm | 23 mm | 14.6 g |
| Lower UVC | 55 mm | 16 mm | 23 mm | 14.6 g |
| A010 | 120 mm | 16 mm | 88 mm | 18.5 g |

Total tube stock is 230 mm plus kerf and squaring. The estimate excludes
tube, bolts, optics, sliders and cables. Weigh the prints and recheck balance
before powered use. The model assumes **8 mm outside diameter**. The 6 mm
inside diameter is illustrative. Confirm wall thickness and crush resistance.

1. Measure the OD at both ends and at several angles.
   After design release, use the `HOLD_fit_*` coupons (8.10, 8.20, 8.30 mm)
   to select the smallest bore that slides fully home by hand without binding.
   Nominal trial is 8.20 mm. The 1.5 mm split provides take-up. Keep the
   laminate intact and keep bolt tips off the carbon.
2. Before installing electronics, seat one ordinary M3 hex nut in each
   5.8 mm across-flats × 2.7 mm pocket. Start one M3 × 16 socket screw per
   end through the 3.4 mm hole. Both heads on each support face the same side.
3. Seat the tube against both internal shoulders. Set both 19 × 16 mm flats
   on a clean, rigid plate. The axis is 7 mm above it at both ends. With the
   slits up, check for rocking and confirm the exposed length in the table.
4. Hold both flats down and tighten alternately from the side. Check for
   twist and axial slip after lifting. Reject a closed slit, a cracked print
   or any ovalisation. Tightening torque and retention are unqualified.

The bench sets relative rotation and the stops set spacing. The camera slides
still need matching and calibration. The generator checks the complete printed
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

Both rails run along their optical axes, ±45° to the yawed centreline.
Match slide settings for a symmetric baseline. The middle setting gives 15 mm
adjustment either way with a smaller field requirement than 80 mm. A 150 mm
focus would need new rails and a 212 mm baseline. At 80 and 110 mm a separate
wrist sweep found 4.79 mm to the moving lines, 3.25 mm to the depth support
and 4.5 mm to moving digits. Only the middle
setting has the complete mechanical sweep. Rerun it after changing `working`.

- Sandwich 2 mm tabs under the two −Y palm M3 heads at (Y,Z) = (−16,±16).
  Allow 2 mm more grip. The single-screw feet and slotted locks need positive
  anti-rotation features or a measured friction margin before motion.
- Owner measurements per board are 14.9 × 35.1 × 1, Ø10 barrel 12.2 high,
  connector 3.1 high. Viewed from the lens with the plug down, the centre is
  about 6 from the right and top. The two approximate hole centres are (2,2)
  and (8.75,22.5) from top left. Ø2 is a visual placeholder. Trial trays use
  a 1 mm backing pad. Check the underside, connector footprint and sleeve fit.
- At 95 mm both see 81/81 samples of a 40 mm square at half opening, 39/81
  at 10% opening and 8/81 at pinch. The contact patch disappears behind the
  pads. Use the last visible pose and tendon feedback for closure. The 90°
  separation suits identified features. Occlusion and perspective differences
  complicate dense matching. Calibrate intrinsics, distortion and the relative
  pose after locking both slides. Check exposure timing on moving targets.

## Depth camera

Measure X from the elbow along the rolling shaft, transverse offsets from its
centreline. Place the assumed receiver at (250,60,103.9), radius 120, clocked
30° from +Z towards +Y. Aim at (645.8,0,0), 100 ahead of the straight pinch.
Range to pinch is 319 mm. The [A010 datasheet](datasheets/sipeed-maixsense-a010-datasheet-rev1.0.pdf)
gives 200–2500 mm, 23.25 × 40.70 × 10.50 and Ø3 holes 17.25 apart. Verify
which window receives, plug side and space for the actual USB-C overmould.

All five fixed radial posts crossed a tendon during roll. Share the top
guide screws at X 363.1, Y ±9, Z 25 with two 2 mm tabs. Reach back above the
six strands with the 120 mm diagonal tube. The printed camera end fixes aim
and has clearance holes on the ear pattern. Check USB clearance, retention,
flex and screw length. Changing the clock angle requires new printed ends.
Only the +40° and +30° candidates pass the common-plane check.

At half opening the selected placement sees 66/81 pinch samples versus 25/81
directly above at radius 110. On approach the counts are 81 and 76. At −40° pitch the
selected view falls to 1/81 on approach. The boom follows roll only. Optical
counts use ideal rays through modeled solids without lens cropping, USB wires,
object geometry, reflection or focus effects. Verify with a printed grid at
80, 95 and 110 mm and with the depth feed over a range of wrist angles.

## Wiring and clearance limits

Keep 15 mm straight out of each UVC plug, including a 6 mm relief sleeve.
Capture the loops at guide coordinates (330,−105,±32) and (330,105,0) for
depth. The elbow and upper-arm ties mark proposed restraint points. Their
fastenings are unresolved. Each section gets the longest sampled endpoint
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
clear modeled moving lines by 4.79 mm. Check those locations first on an
unpowered fixture. Sampling omits continuous and combined extremes, attachment
contacts, loop self-contact, surroundings, tolerances and dynamic deflection.

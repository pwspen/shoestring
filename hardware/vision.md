# Split camera trial

**HOLD fabrication and powered motion.** Start with the two UVC cameras on the
hand and the A010 on the rolling guide. Use the depth map for the approach and
the two hand views for final alignment. Test focus before committing the slots.

Run `mise run vision` for `build/vision/report.md` and three metre-scale GLBs.
`detail.glb` shows the hand, wrist, mounts and optical axes. `assembly.glb`
includes the full arm and loom, and `folded.glb` shows the indexed fold.
Teal marks the fixed bracket portions, orange the adjustable portions. The UVC
leads are red and green, the A010 lead blue. Change trial settings in
[arm.toml](../src/robot/arm/arm.toml) under `[vision]` and bought part dimensions
in [catalog.toml](../src/robot/arm/catalog.toml) under `[cameras]`.
The installed [split arm](split.md), simulation and BOM stay unchanged.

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
wrist sweep found at least 10 mm between the rigid hand mounts and both the
moving lines and return boom, and 4.5 mm to moving digits. Only the middle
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
six strands with a 6 mm rod sliding inside a 10 mm square sleeve. The clamp
and aim pivot are envelopes. Verify engagement, retention, flex and screw
length. Other clock angles need a different mast.

At half opening the selected placement sees 66/81 pinch samples versus 35/81
directly above at radius 110. Both see all 81 on approach. At −40° pitch the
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
selected setting the closest spine-to-bearing gap is 0.70 mm, the shoe clears
the flare by 0.95 mm and two leads pass within 1 mm during folding. Mounts
clear modeled moving lines by 5.16 mm. Check those locations first on an
unpowered fixture. Sampling omits continuous and combined extremes, attachment
contacts, loop self-contact, surroundings, tolerances and dynamic deflection.

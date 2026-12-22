# Lift motor below the drum

**HOLD fabrication and powered motion.** Both [capstan arms](elbow.md)
carry the lift GIM8108 directly below the drum with 150 mm between axes.
The archived linkage keeps its original base. Run `mise run lift-study`
for the installed clearances and spacing sweep. Dimensions are in mm.

## Turret and pedestal

A continuous 4.763 mm cheek carries both shafts. Three posts support
the drum bearing plate around the upper journal. The lower four housing
holes take M3 × 50 ties through both pinion carriers and the cheek.
Use 2 mm head spacers for 4.35 mm nominal engagement. Check the threads,
carrier spacers, plate bending, bracket slip and bearing alignment under
the roughly 800 N cable pull. The positive side of the deck ends at
the cheek. Its angles face inward under the deck, clear of the two
straight runs. The elbow side keeps its angles above the deck.

## Slot-6 bench platform

Use the same 70 mm cut of metric 2040 aluminium extrusion for both
rails and both posts. The footprint is 70 × 80. **Anchor both rails
from below.** This narrow base cannot stand freely. Confirm the bench
can take the overturning moment, including impact and payload. Keep
clamps, wiring and accessories out of the low rotating lift drive.

1. Square and deburr the cuts. Choose one slot-6 system with M5-tappable
   cores at 20 pitch. Tap both cores at the top of each post for 9.65
   engagement plus runout. Slide the side nuts into the posts first.
2. Place the posts side by side to make a 20 × 80 column. Centre the
   Ø107.4 × 6.35 adapter over them. Countersink the four Ø5.5 holes at
   x = 0, y = ±10 and ±30 from the **motor side** for flush M5 × 16
   flat heads. Match the actual 90° heads after cutting. Check rocking
   and preload in this single row of screws under reversing loads.
3. With the rails still off, install the motor screws from below.
   The eight M3 holes on Ø92 PCD assume the rear matches the housing.
   The closest head has 3.25 nominal space to the post. Verify pattern,
   depth, cable exit and driver access on the actual unit.
4. Lay both rails flat along X at y = ±20. Slide nuts into the inner
   top slots at y = ±10. Seat each post across its rail. Fit one 20 × 20
   angle on each side of each post, 17 wide with 3 thick legs and holes
   12 from the corner. Use M5 × 8 button screws and matching slide nuts.
   Check engagement and bottoming. The outer top slots stay accessible.
5. Use the underside slots for bench fasteners near both ends of each
   rail. Size bolts to the bench and slot depth. Verify pullout, slip,
   bracket stiffness and pan bearing capacity before applying load.

The motor face stays 96.35 above the bench and the shoulder 221.20.
Model z = 0 stays 6.35 above the bench. The lift envelope clears the
bench by 18.5, so a long 20-high rail could foul it. The 70-long
rails reach radius 53.15 at the corners, inside the 53.7 flange radius.
The nearest tie head reaches radius 57.325, giving 3.625 radial clearance
throughout pan. The straight runs clear the deck by 13.73. The rotating
guide has just 2.025 axial clearance to the drum support. Verify
tolerances, sag, lock travel and leads in a mockup. The [guided fold](split.md)
can reach below the bench. Keep the hand over free space there.

**Cost and mass estimate.** One custom flat part remains. Compare 0.28 m
of profile plus kerf, four angles, eight screw/nut sets and four flat
heads against a Ø200 cut plate, a square-ended Ø76/66 sleeve and four
trimmed ties. Both need an adapter and motor screws. No supplier prices
are recorded for those parts. Estimated fixed mass drops from 1.03 kg to
0.47 kg excluding bench and motor screws. Profile slots and core bores
are nominal. Weight uses 0.85 kg/m to allow for unmodelled internal voids.
Angle hardware is represented by its exposed heads with nut and screw mass.

See [close-in work](roll.md#close-in-work) for the effect on table reach.

## Cable tracking

From midplane outward on each side use a 4 mm hub, 0.8 shim, 4 mm
sector, 3.175 outer hub and two 4 mm journal discs. This places the lanes
13.6 apart and the journal end 19.975 from midplane. Keep the elbow
stack at 12 mm lane spacing. The lift outlets face up at mid travel.

The groove advance over the contact arc gives the ideal lane separation.
At the travel extremes half the axial travel remains. Twice the remaining
lateral budget at 0.4° gives the allowable error in full separation,
assuming perfect alignment. At 150 mm the installed angle is 0.381°.
Only about 0.096 mm of further widening is available before the limit.
Measure groove lead, stack thickness, deflection and tracking under load.

| Axes apart | 12 mm lanes | Best angle | Ideal separation | Allowed error |
|---:|---:|---:|---:|---:|
| 130 | 0.786° | 0.435° | 13.533 | none |
| 141 | 0.724° | 0.399° | 13.550 | ±0.004 |
| 150 | 0.681° | 0.374° | 13.563 | ±0.134 |
| 160 | 0.638° | 0.349° | 13.575 | ±0.277 |

The sweep reports the minimum rise for 10 mm above the model datum. Its
last columns show signed gaps to the model datum at the trial pedestal heights.

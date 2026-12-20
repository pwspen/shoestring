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

The fixed Ø200 ground disc stays on the table. Clamp a square-ended
Ø76 × Ø66 aluminium sleeve, 83.65 long, between it and a 6.35 flange.
Four M6 countersunk ties on Ø50 PCD enter from underneath. Trim to
95.35 overall, leaving one pitch below the pan motor. Countersink flush
after cutting. CAD represents the exposed shanks. Verify thread strength
in the tapped flange, preload, bench anchors and pan bearing moment load.
The Ø92 housing pattern on the flange assumes the same pattern at the rear.
Confirm that face, driver space, screw access and wiring on the actual motor.

The shoulder is 214.85 above the disc. The reserved 52.7 radius around
the pinion clears the disc by 12.15 and the table by 18.5. The nearest
tie head projects inward to 57.325 from the pan axis. This leaves at least
3.625 to the Ø107.4 flange throughout pan. The straight runs clear the
deck by 13.73. The rotating guide has just 2.025 axial clearance to the
drum support. Verify tolerances, sag, lock travel and leads in a mockup.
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

The sweep reports the minimum rise for 10 mm vertical clearance. Its
last columns show signed disc gaps at the trial pedestal heights.

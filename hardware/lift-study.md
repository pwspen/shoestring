# Lift motor below the drum

**HOLD.** Try 150 mm vertically between axes and a 90 mm pan pedestal
for packaging. The installed [capstans](elbow.md) retain the 320 mm rear
span. Run `mise run lift-study` for the sweep in mm and degrees. Change
`[lift_study]` in arm.toml to try other spans or pedestal heights.

## Height and interference

Leave the Ø200 mm ground disc on the table. Raise the pan motor and
everything above it together on a centred pedestal within the Ø97 mm
pan housing footprint. Keep the parallel shafts and the +80 mm cable
plane. Reserve the existing 52.7 mm motor mounting radius around the
pinion, including its two bearing carriers. The innermost carrier face
is 62.325 mm from the pan axis, leaving 13.825 mm to the pedestal.
That carrier passes over the disc even though the motor housing
starts outside it. Both obstacles are circular, so these bounds apply
throughout the ±148° pan sweep.

The axis starts 124.85 mm above the disc. At 150 mm spacing and 90 mm
rise the reserved envelope clears the disc by 12.15 mm and the table
by 18.5 mm. The report gives the rise for 10 mm vertical clearance
and the signed gaps above the disc for each trial height. A negative
gap means the reserved space overlaps the disc.

The rope column measures perpendicular clearance from the two straight
runs to the bottom corners of the turret floor. The mount column checks
the top of the reserved circle against the floor underside. Wheel is
the gap from that circle to the drum guide. At 150 mm these are 13.7,
18.8 and 26.4 mm respectively. The existing angle brackets sit above
the floor and outboard of the rope. A floor cutout is not required by
these bounds. A new load path around the floor is still needed.

## Cable tracking

The groove advances by its pitch per turn. Setting the drum lane
separation equal to the total advance over the contact arc centres both
runs at mid travel. At each extreme, half the axial travel remains.
The allowable error in full lane separation is twice the remaining
lateral budget at the fleet angle limit. Stay strictly inside that
interval. It assumes perfect alignment, with no allowance for flex,
groove errors or rope wear.

| Axes apart | Stock 12 mm lanes | Best angle | Ideal separation | Allowed error |
|---:|---:|---:|---:|---:|
| 130 mm | 0.786° | 0.435° | 13.533 mm | none |
| 141 mm | 0.724° | 0.399° | 13.550 mm | ±0.004 mm |
| 150 mm | 0.681° | 0.374° | 13.563 mm | ±0.134 mm |
| 160 mm | 0.638° | 0.349° | 13.575 mm | ±0.277 mm |

The stack fixes separation at three 4 mm sheet thicknesses. Widening
it requires revisiting the hub laminations, guides, journals and bearing
clearances. At 160 mm a 100 mm pedestal buys more tracking tolerance.
With stock lanes the first passing whole-mm spacing is 257 mm.

Before adopting either compact layout, design the carrier and pedestal,
check the ties, fasteners, leads, rotating outlets and spring hardware
in CAD, and verify stiffness and pan overturning loads. The envelope
does not establish structural capacity or a collision-free assembly.

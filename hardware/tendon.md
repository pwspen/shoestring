# Single-strand tension sensor

Run `mise run tendon` at the repository root. Unpack `build/tendon/tendon-rig.zip`.
Each STL holds one piece, with the quantity after `-x`. Dimensions are mm.
`exploded.glb` shows all printed layers in assembly order, with extra space
between them. Bought hardware and the coupon are omitted.
`backplate.json` optionally builds the backplate in SolidCraft.
This is an untested bench prototype. The generated table assumes frictionless
bearings, rigid parts, equal tensions and a vertical force on the follower.
The predicted response does not establish a load rating. Use the measured calibration.

## Parts

- 6 plain 625 bearings (5 × 16 × 5), two in the plate, two on the eccentric
  axle and one in each fixed guide. Use 2 mm braided UHMWPE.
- 5 mm shoulder screws, M4 × 8 thread, Ø8 × 3.5 heads. Shoulder lengths are
  10 (one), 25 (one), 40 (two). Use four standard 7 AF × 3.2 nuts.
  For inner races use 5 mm bore steel spacers / shims, OD at most 10,
  making stacks of 8 and 7.5 plus four singles of 0.5. Check shield clearance.
- Six M4 × 45 screws for the spring cassette, two M4 × 30 for the encoder
  bridge, one M4 × 50 with wide washer for the line anchor, nine M4 nuts.
  Use Ø7 socket heads. Add four M4 through-bolts sized for the bench support.
- [Ashfield Springs S.312](https://www.ashfield-springs.com/shop/compression-springs-11-20mm).
  Vendor selector values are OD 15.9, wire 1.8, free 38.1, 8.5 coils,
  6.08 N/mm, solid 15.7. Check the selected variant, actual spring rate,
  ends and permissible working load before use. Solid height alone gives
  no fatigue rating. Theoretical compression 0.82–10.82, maximum 65.8 N,
  shortest installed length 27.28. The 2 mm pad sets nominal preload.
  Shim the pad to increase preload or sand it to reduce it. Each 0.1 mm
  changes the spring force by 0.61 N. Recheck stroke and coil clearance.
- MT6701 breakout with its centre over the shaft, 6 × 2 **diametrically**
  magnetized disc, compatible reader, adhesive and mounting tape. The bridge
  has a flat underside for a small board (keep inside the central 30 × 24).
  Check your board and magnet clearance before buying. No particular board
  hole pattern or firmware is assumed. The STS encoder cannot read this pivot.

## Fit and assembly

Start with the coupon. From the dot, bores are 15.95, 16.05, 16.15.
Aim for a snug fit without binding. Adjust `seat_fit` in `src/robot/arm/arm.toml`
by the difference from the middle bore in metres and regenerate if needed.
Print flat as supplied, e.g. PETG, 0.16 mm layers, five walls, solid cam,
pulleys, covers, shoe and posts. Keep supports out of seats. Bridge the
small nut socket roofs or use removable support. Clear holes and smooth the
V grooves. Retain outer races with a small amount of suitable adhesive if
needed. Keep it off shields. Avoid any fastener preload that distorts a print.

Viewed from the pulley side, put the spring below the row of axles and
the anchor at left. The drawing shows the **line path** at mid travel.

```
                            moving
                              O
                            /   \
                    pivot •       \
  anchor ──────────── O             O ────── free end
                    fixed          fixed
                             ↑
                       shoe + spring
```

1. Seat two 625s flush in the large plate bore. Pass the **10** screw
   from the rear through a 0.5 shim, both inner races and another 0.5 shim.
   Attach the eccentric with its pivot nut pocket facing front and the
   other pocket facing the plate. Insert the moving axle nut in the rear
   pocket before fitting the eccentric. The screw, nut and eccentric
   turn together. Both 3.5 webs leave 0.3–0.8 of thread beyond the nuts.
2. Fit one 625 flush per grooved rim. From the **25** screw head inward,
   stack a pulley, 7.5 spacer, bare 625 follower, 8 spacer. Trial-fit
   through the eccentric. Check for free independent rotation, remove
   the screw and hold the rear nut in its trap for final assembly.
3. On six 10 mm posts stack a cover, frame, second cover. The wide cavity
   is up. The shoe spans it with its 22 × 16 face against the follower.
   Drop the preload pad flat into the bottom of the narrow channel and
   fit the spring between it and the shoe. The two covers retain the shoe.
   Use six M4 × 45 from the front with nuts behind the plate.
   **Assemble around the axle** in this order from the rear cover toward
   the front. Feed the 8 spacer through the rear window, place the bare
   bearing on the shoe under light compression, fit the front cover,
   and pass the screw with pulley and 7.5 spacer through the stack.
   Secure threads against loosening. Turn by hand before adding line.
4. Each **40** screw passes through its pulley, a 0.5 shim, 29.5 guide
   post and stepped base hole. Seat the nut in the rear recess.
   The three groove centres should all stand 42.5 from the rear face.
   The frame covers occupy 20–39, the eccentric 10.5–19.5 and the moving
   rim 40–45. Check for rubbing, especially at the windows and stops.
5. Mount the anchor post in the extra hole left of the guides. Pass the
   M4 × 50 through the wide keeper washer, post and plate. Tie off just
   under the washer. Run under the first guide, **over** the moving pulley
   and under the second guide. For weights, rotate the whole fixture so
   the anchor is above the guides and the free line hangs straight down.
   Bolt all four corners to a rigid support with at least 20 rear clearance.
6. Bond the magnet flush in the cap and the cap concentrically over the
   rotating pivot screw head. Leave the bearing free. The bridge on two
   12 posts gives 4.5 nominal from magnet face to bridge underside.
   Put the chip facing the magnet on that underside. Shim for board,
   adhesive and package thickness to meet your encoder's specified gap.
   Check field status, centring, cap slip and monotonic angle by hand.
   Keep the steel screw head's possible field distortion in mind.

## Calibration

- Keep a catch tray close underneath, keep hands and feet clear, guard
  the spring and weights and inspect the printed parts at each increase.
  Start with a supported hanger. Confirm the low stop releases near 0.43 kg.
  Start measurements at 0.5 kg and use small increments. Avoid both stops.
  An angle at a stop no longer determines tension. Do not load to the
  computed endpoint to check it.
- Record a level reference with the moving axle aligned between the guide
  centres. Looking from the front, clockwise motion compresses the spring.
  Reverse the count sign if needed and unwrap modulo 16384 relative to
  level. The rear view reverses direction. Record raw counts at rest
  with the rig mounted in its working orientation.
- Include the hanger. Reference tension in N is total kg × 9.80665 at the
  hanging end. Record three up/down sweeps (e.g. 0.5, 0.75, 1, 1.5, 2 kg).
  Add and remove 10 g at each point to test detection of 0.098 N changes.
  Compare drift, scatter and loading/unloading differences at each mass.
  Interpolate between measured counts and forces inside the tested range.
  Report hysteresis separately. Do not infer accuracy from encoder bits.
- To test running friction, replace the tie-off with an independently
  mounted, aligned winding drum driven by the STS3215. Support the drum on
  bearings, keep the weight low and start with short slow jogs and a light
  load. Check the hanger has room both ways. Compare both directions at
  steady speed, away from acceleration. A 20 mm radius drum lifting 1 kg
  requires about 0.20 N·m ideally. The servo and drum are external equipment.

### Expected readings for the first sweep

With the stock spring and default geometry, these ideal values give a quick
check of direction and scale. The counts use the level reference. The line
release is measured from the low stop. A constant count shift suggests a
zero offset. A widening difference on reversal suggests rubbing or drag.

| Total kg | N | Counts | Line released (mm) | N/count |
|---:|---:|---:|---:|---:|
| 0.5 | 4.90 | -1327 | 0.15 | 0.018 |
| 0.75 | 7.35 | -1194 | 0.68 | 0.019 |
| 1 | 9.81 | -1067 | 1.19 | 0.020 |
| 1.5 | 14.71 | -831 | 2.14 | 0.022 |
| 2 | 19.61 | -613 | 3.02 | 0.023 |

## Model

The calculation in `src/robot/arm/tendon.py` sums the two internal tangents
and changing wraps around three equal pulleys. For each side of horizontal
run x, downward displacement y, spacing d = hypot(x,y) and pitch diameter D,
the variable path is sqrt(d² − D²) + D [asin(D/d) − atan2(y,x)].
The runs change oppositely as the eccentric swings. By virtual work,
tension equals spring force divided by line release per mm of downward travel.
The V root allows for the line radius on both 45° flanks. Braid flattening,
shoe friction and bearing drag can shift this ideal relation.

`ideal.csv` gives the nominal angle, signed counts, force, line release,
spring length, force per count and local line stiffness. The 10 mm eccentric
sweeps ±30°. It releases 9.97 mm from stop to stop. At level the nominal
tension is 35.4 N. With a fixed anchor this compliance consumes servo pull.
One module measures one strand. A bidirectional drive also needs the return
tension or an independent measurement of the sum to infer torque.

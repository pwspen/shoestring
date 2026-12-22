# V0 · hand-pulled finger

Start with the PETG fit coupon. This is an untested bench prototype for light
manual pulls only. Wear eye protection, keep fingers clear of the closing
gaps and keep the line out of the plane of your face. Stop for cracking,
loose pins, binding, fraying or a migrating knot. No servo or hanging load.

The sectional drawing shows the two returns in orange and the closing line in
yellow. The GLBs show example poses in metres. Use only the **mm STLs** to
print. The grey cylinder in wrap.glb represents a 40 mm test object.

## What to have ready

- Two fully threaded M3×16 socket screws and two ordinary 5.5 mm AF × 2.4 mm
  nuts. The shanks clamp printed spacers inside the links. No washers.
- Two M2×14 socket screws and two ordinary 4 mm AF × 1.6 mm nuts for the pads.
  Check your heads fit the 4.5 mm counterbores. The head and nut sit below
  the side faces. Do not crush the TPU to expose more thread.
- About 400 mm of 2 mm UHMWPE braid for the closing line, PETG, 95A TPU,
  calipers, a small file and a spring scale if available.

## Print order

1. PETG, one each of coupon/block and coupon/lever, PETG/bushing and PETG/stop.
   Use the supplied orientations at 100%. As a starting point use a 0.4 mm
   nozzle, 0.16–0.20 mm layers and four walls. Support the fork roof and
   raised undersides, keeping support out of bores and nut pockets. Check
   slicer previews for blocked slots. Print small pins solid with a brim.
2. Clear the block. Feed braid through the 3 mm tunnel, seat both nuts and
   check the screws. Insert the 5.2 mm OD × 7 mm bushing in the lever's
   5.7 mm hole. Slide both into the fork together. Snug the M3 screw.
   The lever should swing freely with 0.6 mm total side play. If it binds,
   check support residue, gap and bushing length before proceeding.
   Test just the end of the 2.8 mm stop pin in the 2.76 mm hole. It needs
   a firm push fit. Dress the pin lightly if tight. Reprint if loose.
3. PETG, one base, one proximal, one distal. The finished finger needs **two
   bushings and two stops total**. Reuse undamaged coupon parts. The forks
   print on the head side with nut pockets up. Remove support from between
   the cheeks and smooth every braid exit, especially the curved lower lip.
4. TPU, one of each pad and one each of root-1 and tip-1. Print pads on the
   flat gripping faces with the open channels up. Print straps solid in the
   supplied orientation, barrels vertical. Verify continuous paths down the
   1.2 mm web. Use brim tabs at the ends if needed. Keep sharp tools away
   from the web. Check actual strap lengths and label variants as you go.

## Assembly

1. Set the base and links straight with the strap seats up and braid tunnels
   down. The proximal fork faces the tip. Fit both bushings and M3 pivots
   like the coupon. Insert nuts into the hex recesses first.
2. Through the curved slots push each stop across the moving tongue until
   centred, about 0.2 mm below each cheek face. Support the opposite cheek.
   Check that both ends track freely and meet both stops. Unloaded travel
   starts straight and curls 95° at the root and 90° at the tip.
3. With both joints straight slide the round TPU ends sideways into the
   keyhole seats, web exiting toward its joint. The long strap connects
   the base to the nearer proximal seat. The short strap connects the
   other proximal seat to the tip. Centre each on the back of its pivot.
   The base end is a sliding fit. Watch it for sideways drift.
4. Feed the braid from the back through all three tunnels, below both
   pivots. Thread it out through the loose tip pad nose before tying a
   bulky stopper. Test against the 3 mm PETG exit with gentle pulls. The
   knot must fit inside the 7.3 mm pocket without sticking out. UHMWPE
   can slip. Leave a witness mark, keep a tail and check frequently.
5. Bring the U-shaped sleeves up from below. The relief on the short sleeve
   faces the distal fork. Seat the knot, align the holes and install each
   M2 nut and screw. Check the sleeves clear the joints and retain the
   barrels. Never pull against a jam.

## Hand test and tuning

Hold the rear block clear of the strap and line. Pull slowly along the
tunnel axis. Measure travel and force as each link starts and on release.
Try ten short strokes first. Check return to straight, movement of the
stop pins and any slack or abrasion. Then block the proximal pad with a
smooth 40 mm cylinder and let the tip wrap. Try blocking the tip first.
The illustrated 38°/65° pose gives two nominal pad contacts with about
4.3 mm to the taut cord. Small edges can enter the exposed joint gaps.
Keep slight line tension during release and inspect for snagging.

| Strap | Barrel spacing × width, mm | Try when |
|---|---|---|
| root-1 | 64 × 3 | Start here for easier root motion |
| root-2 | 64 × 4.8 | Root curls too far before tip moves |
| root-3 | 62 × 3 | Root needs more initial return |
| tip-1 | 40 × 4.8 | Start here to delay tip motion |
| tip-2 | 40 × 3 | Tip resists wrapping |
| tip-3 | 39 × 4.8 | Tip needs more initial return |

Change one strap at a time. The first pair has estimated centreline strains
of 3% and 5% open, 16% and 25% fully curled. Local bending and end strains
can be higher. Recheck after a hold and after resting. Return force,
sequence, wear, creep and fatigue life need physical measurements.

Each free span runs between opposed 3 mm radius lips. In the seated taut
model their centres are 14 mm along each link and 10.7 mm below the axis.
For curl θ in radians the straight span is 2(14 cos(θ/2) − 10.7 sin(θ/2))
mm. Add 4θ mm for both contact arcs. Leverage grows from 6.7 to about
13.5 mm. Nominal pull is 18.2 mm at the root plus 17.1 mm at the tip.
The 4 mm cord centreline bend radius is tight. Sliding friction, slack
and braid flattening can change this result. No durability rating.

Regenerate with `mise run finger-v0` from the repo root. The kit lives in
`build/finger-v0/`. While present, the preview serves `/finger-v0.zip`
and `/finger-v0.svg`. The installed hand, BOM and control loop are separate.

# Bench finger · raw TPU revision

This hand-pulled prototype curls parallel to the table. Print the clamp
coupon first. The original barrel-ended strap parts and 7 mm pivot bushes
do not fit this revision. The installed hand and powered controls are unchanged.

**Light manual testing only.** Wear eye protection. Clamp the foot before pulling.
Keep fingers clear of the stops and stay out of line with stretched filament.
Stop for fraying, clamp slip, cracking, binding or pin migration.

## Print list

Use the mm STLs at 100%. The GLBs are assemblies in metres. The drawing
overlays the foot, the central section and both return lanes. Orange is raw
1.75 mm 95A filament, yellow is 2 mm UHMWPE. The finger bends toward the braid.

| Material | Files | Qty for one finger |
|---|---|---|
| PETG | foot, root-fork, proximal, distal | 1 each |
| PETG | bushing, stop | 2 each |
| PETG | clamp-cap | 4 identical |
| TPU 95A | proximal-pad, distal-pad | 1 each |

Also print the three PETG coupon parts for fit tests. Reuse the cap,
bushing and stop if undamaged. Start with a 0.4 mm nozzle, 0.16–0.20 mm
layers and four walls. Print small pins and bushings solid. Use the supplied
orientations. Support fork roofs and raised undersides. Keep support out of
the filament grooves, nut slots and tunnels. Inspect sliced paths, especially
the thin web between each clamp bolt and the grooves. Deburr the slots
and polish the two rounded lips at each joint. Keep the flat jaw stops intact.

## Hardware

- Eight M3×16 socket screws, fully threaded OK, and eight ordinary M3 nuts
  (5.5 mm across flats × 2.4 mm). Two mount the fork, two form the pivots and
  four secure the filament caps. No washers in these stacks.
- Two M2×14 socket screws and two M2 nuts (4 mm across flats × 1.6 mm)
  retain the pads. Check for heads under 4.5 mm diameter.
- About 400 mm of 2 mm braid and unprinted 1.75 mm TPU. Start with 130 mm
  for the root and 100 mm for the tip, leaving excess for adjustment.
- A small bench clamp or two M4 fasteners with washers appropriate to your
  support. A small spring scale and calipers help with testing.

## Fit tests

1. Slide an M3 nut edgewise into the rectangular slot of coupon/clamp.
   Its hole should align with the central screw. Lay two scrap strands
   along the grooves, fit a cap grooves down and snug an M3×16 by hand.
   The opposed channels close to a nominal 1.55 mm throat. Check the cap
   sits flat. Repeat with a single strand. Mark the exit, pull gently and
   inspect after a minute. Reject slipping, cutting or a tilted cap. Do not
   try to fix a loose grip by crushing the plastic. Check the braid still
   slides through the separate bore under the screw.
2. Check braid, nuts and screws in coupon/block. Fit the 5.2 mm OD × 8.2 mm
   bushing in the lever's 5.7 mm hole and slide both into the fork. Snug the
   M3 pivot. The lever should move freely with 0.6 mm total axial play.
   Try just the end of the 2.8 mm stop in the 2.76 mm hole. It needs a
   firm push fit. Lightly dress a tight pin and reprint a loose one.

## Assembly

1. The 53 × 48 mm foot has a raised central pedestal. Insert the two
   mount nuts from below into its deep hex pockets. Push them to the roof.
   Fit the root fork flat on top, axle overhanging the short end, using
   two M3×16 screws from above. Keep the rear braid exit unobstructed.
   Clamp a flange or use the 4.7 mm wide slots, 34 mm apart. Keep hardware
   clear of the swept finger. The finger centre plane is 20 mm above the bench.
2. Fit both links straight, the proximal fork facing the tip. Put the M3
   nuts into the underside hex pockets. Install the bushes and pivot screws
   as on the coupon. Push each stop through the arc and moving tongue until
   centred, about 0.2 mm below each cheek face. Support the far cheek.
   Check free motion through the slots, 95° at the root and 90° at the tip.
3. With the flat foot underneath, slide four nuts down into the exposed
   rectangular slots **before fitting the pads**. Set the four caps loosely
   with M3×16 screws from the back of the finger. The two grooves flank each
   screw. Keep the filament on its own side of the central rib around the pivot.
4. Run the long strand in the lower lane from the rear fork clamp to the
   first clamp on the proximal link. Run the short strand in the upper lane
   from the second proximal clamp to the distal clamp. The short return moves
   with the proximal link, so root curl leaves its length unchanged. Secure
   the two middle ends first. Trim each middle tail to about 0.3 mm outside
   its jaw so the tails cannot cross the 1.5 mm gap. Leave accessible tails
   at the rear and tip for adjustment, clear of moving parts.
5. With the finger straight, take up slack at the outer caps. Start with
   very little tension. For about 2% initial strain, mark 60.3 mm and
   32.8 mm on relaxed root and tip strands respectively and stretch the
   marks to the facing jaw edges (61.5 and 33.5 mm). Tighten only enough
   to seat the caps evenly. Check each end against a witness mark.
6. Thread the braid through all three lower tunnels and out of the loose
   tip pad nose. Tie a bulky stopper. Check it cannot pull through the 3 mm
   exit, fits the 7.3 mm recess and leaves a tail. UHMWPE can slip.
   Bring the U-shaped pads up from the gripping side. The short pad's
   relief faces the distal fork. Fit the M2 bolts and captive nuts without
   crushing the TPU. Verify all four clamps remain accessible.

## Tune by hand

Pull along the rear bore. Log pull and release force, sequence and any lag
over ten gentle cycles. Try blocking each link in turn. A smooth 40 mm rod
can seat on both pads near the illustrated 38°/65° example with about 4.3 mm
clearance to the taut braid. Small edges can catch a free span. Maintain
slight braid tension during release. Nominal closing travel is 35.3 mm.

If the tip curls too early, try a second tip strand in the lower lane of
the same two tip clamps, with matched initial strain. This increases force
without reducing strain. Recheck the short tails and the stop pins.

The estimated axial strain at 2% preload is about 17% root and 28% tip at
full curl, using 5.375 mm return radius. Local bending adds strain. The
CAD shows uncompressed round stock, with intentional squeeze at each jaw.
Check recovery after a minute at partial curl and again after resting open.
Moving witness marks indicate slip. If the marks stay fixed but return
weakens, investigate relaxation or set before adding preload. No fatigue,
grip-force or creep rating has been established. Store straight.

Regenerate with `mise run finger-v0`. The current kit is
`build/finger-v0/finger-v0.zip`. The preview serves `/finger-v0.zip`
and `/finger-v0.svg` when these artifacts exist.

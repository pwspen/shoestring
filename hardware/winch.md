# STS3215 horizontal tension bench

Run `mise run winch` for `build/winch/winch.zip`. Print one mount and one drum
in mm, flat as supplied. Start with PETG, 0.2 mm layers, four walls and five
solid layers on each face. Keep supports out of the groove, nut slot and
rope port. The 137.715 × 59 mm foot fits an A1 mini without a brim. The GLB
shows a flush 34.8 mm servo envelope, horn disc, 75.2 mm beam, spacers, rear keeper and cord.
It omits the horn and cell screws, knot, clamps, wiring and free-end fitting.

The solid roof bridges 25.43 mm. Set bridge lines across the opening.
If your PETG sags, use removable support inside the sleeve. Clear the
entire slide path before fitting the servo. The nominal top gap is 0.57 mm.

Only the tower end extends to 59 mm. Two R10 fillets blend the rear
edge into the 38.8 mm deep servo side. Keep the clamp on the central flat.

## Verify the interfaces first

- [ST3215-C047 drawing](datasheets/sts3215-c047-12v-feetech.pdf), PDF pages
  6–7. Check for the splined Ø19.95 mm horn with four threaded M3 holes
  on a Ø14 mm circle (9.90 mm between neighbours, 14 mm opposite).
  Retain its centre screw. Check the head fits the Ø6.8 through-hole.
- The 5 kg bending beam must sense a transverse force **toward the servo**
  with its length running front to back. Check the arrow and manufacturer's
  fixed end. This assumes a 12.7 mm square bar with two threaded M4 holes
  at the fixed end, 5 and 14.7 mm from the end. Confirm the free end takes
  a centred pull fitting, e.g. a matching threaded eye. Verify both threads
  and available depth. Do not clamp or wrap cord around the sensing section.
- Use two adjacent vertical slots. The rear pair aligns the 75.2 mm
  beam with a 5 mm eye offset. Each pair farther forward moves the beam
  9.7 mm forward. With the same eye offset, the middle and front pairs
  align 65.5 and 55.8 mm bars respectively. Check the pull plane against
  your assembled horn before printing. Fore-aft placement is indexed.

## Adjusting for another drum

Set both screw centres at the shaft height (42.73 mm from the table)
plus the winding radius **at the cord centre**. The slots run from
52.73 to 67.73 mm at their centres, including the current 57.73 mm.
This covers tangent heights for Ø20–50 mm winding diameters. Check
each drum separately for horn, screw, rope and spring clearance. Small
diameters can put the groove through the screw wells.

The 12 mm tower has 5.1 mm posts between round-ended slots, a continuous
top rail and two edge braces with R3 roots. The slopes meet the wall 0.65 mm
below the lowest nominal beam underside. Check for contact over
the full deflection range, including wires. No stiffness rating is implied.

## Assemble unpowered

1. Clear the vertical slots. Clamp on the central flat between the two
   supports. Keep the jaws clear of the tendon and the servo nut pocket.
2. Remove the horn and unplug the servo. Slide it in from the rear,
   shaft high and facing forward, until it seats against the integral front face.
   Centre the spline in the Ø25 mm opening.
   The sleeve opening is 25.43 × 45.8 mm. Check for rocking and shim if
   needed. Slide a plain M4 nut (7 mm across flats, 3.2 mm thick) into
   the left side slot with flats horizontal. From the rear, install one
   M4×12 socket screw with a Ø18 × 1.5 mm washer (Ø4.4 bore). Snug the
   washer against the case. The recessed seat is 31.5 mm from the front
   stop. This leaves 3.3 mm of take-up at the flush position and 0.5 mm
   if the washer lands on the 32 mm case section.
   Check that the washer contacts the case before the plastic, clears
   the connector and stays square. Avoid deforming the case. Verify grip
   without pressing on the cable. Check retention before connecting power.
   To remove the servo, unplug it and remove the drum, horn and rear screw
   with its washer. Leave the nut in its slot.
3. Seat the horn and its original screw first. Fit the flat drum back
   against it with four M3×6 socket screws (Ø5.5 heads) using a long
   2.5 mm driver. The 4 mm floor leaves 2 mm nominal engagement. Check
   actual engagement, no bottoming, no tips scraping the case, and no
   wobble or flange contact through rotation.
4. Put the bar on the servo side of the tower with its free end forward.
   From the left use two M4 screws with Ø8 mm washers, the 12 mm tower,
   then equal 3 mm rigid spacers (Ø8 mm) against the fixed end only.
   M4×20 with 1 mm washers gives 4 mm engagement if thread depth allows.
   Level the beam, align the eye at mid travel and tighten both screws.
   Mark the position and check for slip after loading. Re-tare after moves.
   Verify the entire flexing section and its wires stay clear under load.
5. Deburr the drum port. Fish 2 mm UHMWPE from the groove through the
   bend to the small offset hole on the outer face. Tie and secure a
   stopper. Pull-test separately. Wind counterclockwise toward the servo
   for 2⅛ turns from the illustrated port to the top tangent. Tie to the
   eye. The bar face is 72.3 mm clear of the rim, leaving about 21 mm for
   fittings with a 51 mm spring. Include hooks and extension in that budget.
   Keep spring hardware away from the moving drum.

## Commissioning

This is an unrated mechanical fixture. A 5 kg cell reaches nominal capacity
at 49 N or only 0.74 N·m on this Ø30 mm drum. The C047 can exceed that
even at rated torque. One degree takes up 0.262 mm. With a taut line
a tiny position change can overload the cell. Never command a sweep against
the attached cell. Keep at least one wrap and half a turn of spare groove.

Start with the servo disconnected. Tare after mounting and calibrate with
known forces along the tendon at the actual eye. Verify return to zero,
loading and unloading, sign and saturation. Start below 5 N by hand.
Before powered tests add compliance, independent overload protection,
a verified low torque limit, loss-of-signal shutdown and guarding. Keep
clear of the recoil path. The pack supplies no amplifier or feedback code.

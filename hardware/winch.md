# STS3215 horizontal tension bench

Run `mise run winch` for `build/winch/winch.zip`. Print one mount and one drum
in mm, flat as supplied. Start with PETG, 0.2 mm layers, four walls and five
solid layers on each face. Keep supports out of the groove, tie tunnel and
rope port. The 168 × 96 mm foot fits an A1 mini without a brim. The GLB
shows a nominal servo, horn disc, 80 mm example beam, spacers and cord.
It omits the tie, screws, knot, clamps, wiring and free-end fitting.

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
- With the drum facing you the top tangent runs left, 57.73 mm above the
  table and nominally 9.2 mm forward of the base. The slot accepts a distance
  of 26.2–84.5 mm from the pull centre to the nearer fixed hole, provided
  both screws fit. A 5 mm free-end offset gives about 46–104 mm overall
  bar length. Check against your assembled horn and actual pull centre.

## Assemble unpowered

1. Clip out all six thin webs across the horizontal tower slot after
   printing. File it clean. Clamp the foot down on clear flats, away
   from the cord, electronics, slot and strap. Keep the front accessible.
2. Thread a 4.8 × 200 mm cable tie through the two foot slots below the
   servo, guiding the tip up from the transverse tunnel. Drop the servo
   between the cheeks with shaft high and facing forward. The pocket is
   25.43 × 35.8 mm. Connect the rear cable. Cinch the tie up the outside
   of both cheeks and across the top with its buckle to one side. Reject
   rocking, a pinched cable or case distortion.
3. Seat the horn and its original screw first. Fit the flat drum back
   against it with four M3×6 socket screws (Ø5.5 heads) using a long
   2.5 mm driver. The 4 mm floor leaves 2 mm nominal engagement. Check
   actual engagement, no bottoming, no tips scraping the case, and no
   wobble or flange contact through rotation.
4. Put the bar on the servo side of the tower with its free end forward.
   From the left use two M4 screws with wide washers, the 10 mm tower,
   then equal 3 mm rigid spacers (Ø8 mm) against the fixed end only.
   M4×20 with 1 mm washers gives 6 mm engagement if thread depth allows.
   Slide to align the eye with the cord at mid travel. Tighten both screws.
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

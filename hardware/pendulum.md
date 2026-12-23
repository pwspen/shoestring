# Double pendulum · unpowered fit kit

For two intact 18 in (457.2 mm), 125 g, 1.5 in (38.1 mm) OD tubes.
No tube drilling, tip ballast or second encoder required for the mechanical
fit check. This single-sided hinge uses two plain 625 bearings side by
side. The tubes run in separate planes 65 mm apart. The offset loads the
clamps in bending. Neither the prints nor the stand have a dynamic rating.

**Keep USB and motor power disconnected. Support both tubes during assembly
and check movement by hand over a padded surface.** A free joint can fall
through a full circle. Keep fingers away from the hinge. The [experimental controller](../src/robot/dashboard/motor.md#double-pendulum)
has no physical validation. Do not power this fit kit. Dynamic mount,
fastener and clamp capacity and independent fall restraints for both
links need verification before powered testing.

## Print

Run `mise run pendulum-prints` for `build/pendulum/pendulum.zip`, or use the
download on the double pendulum page. Open `assembly.glb` for orientation
(tube OD envelopes, simplified fasteners, motor and stand omitted).
`hinge.json` is the SolidCraft command set for an empty document.

Print at 100%, in millimeters, in the supplied orientations. Start with
PETG, 0.2 mm layers, five walls, six top and bottom layers and 40–50% infill.
Use a brim, particularly for the gauge. Inspect the sliced overhangs.
Support the underside of the projecting bosses and pinch ears as needed.
Keep the split open and remove all support from bores and nut pockets.

1. One **bearing-gauge.stl** first. Check a real 625 in its horizontal
   Ø16.05 bore. Remove droop and elephant foot. Aim for a snug push fit
   without crushing the outer race. Adjust hole compensation in the slicer
   and repeat if needed. Check the actual carrier again after printing.
2. One **lower-625.stl** and one **upper-M4.stl**. The 22 mm wide collars
   have Ø38.2 tube seats with a 2 mm pinch gap. Test on the actual tubes.
   Stop if loose, cracked, excessively tight or visibly distorted.
3. Reuse the GIM8108 saddle, cap and secured stand. If missing, print
   one each from `existing-bench/`. Follow the mounting and printing
   instructions in its `bench.md` for those parts only. Omit the cord,
   tie parts, weights and powered tests. The stand is separate from the hinge.

## Hinge hardware

| Count | Item |
|---:|---|
| 2 | Plain unflanged 625ZZ, 5 × 16 × 5 mm |
| 1 | Ø5 × 12 mm smooth shoulder screw, M4 × 0.7 thread 8 mm long, Ø8 × 3.5 mm head |
| 2 | Steel inner-race spacers, Ø5.1 ID × Ø8 OD × 1 mm nominal, fine shims for adjustment |
| 1 | M4 close-fit steel flat washer, Ø4.3 ID × Ø9 OD × 0.8 mm |
| 1 | M4 hex nut, 7 mm across flats, 3.2 mm thick |
| 2 each | M3 × 20 socket screws and M3 hex nuts (5.5 AF × 2.4 mm) |
| 4 | M3 flat washers, Ø7 × 0.5 mm |

For the existing mount, allow six M3 × 12 output screws, four M3 × 40 cap
screws and four M3 nuts, eight M3 × 16 housing screws and 18 M3 washers.
Secure the stand independently. Verify actual screw engagement before use.

## Assembly

1. **Join the empty collars first.** The tubes will block tool access.
   Push the bearings into the lower boss by the outer races only. The back
   bearing seats on the annular ledge. The front one sits 0.15 mm below the
   rim nominally. Reject a loose, cocked or slipping outer race.
2. Seat the M4 nut inside the upper collar in the hex pocket opening toward
   the tube. Hold it with a fingertip or removable tape. Place the steel
   M4 washer on the outside flat of that boss. Keep it centered under the
   shoulder end. The washer spreads the shoulder load over the 3.2 mm web.
3. Feed the screw through the rear access hole in the lower collar. From
   head to thread use **1 mm spacer → 625 → 625 → 1 mm spacer → M4 washer
   → upper web → M4 nut**. Keep the narrow spacers on the inner races only.
   Use the rear hole for the hex key. Tighten gently by hand. The thread
   should project about 0.8 mm through the nut. Check the head and thread
   remain clear of both tube seats. Remove tape.
4. The bearing and spacer stack nominally equals the 12 mm shoulder.
   Measure the actual stack. Adjust the inner shims for free rotation with
   minimal end play. Do not loosen the fastener to cure binding. Reject
   any rub, play, backing out, moving race, washer sinking or shield contact.
   The two boss faces should have about 1.65 mm clear between them.
5. Slide each tube in from opposite ends so it protrudes 2 mm beyond
   the far edge of its collar. Insert one M3 × 20 through each pair of ears
   with a washer at each end. Align both tube axes parallel in the straight
   pose and keep the hinge axis parallel to the motor axis. Tighten gradually
   with a visible gap. Do not crush the tube. Mark every joint for slip.
6. Mount the lower tube fully across the 100 mm saddle. Leave 2 mm of tube
   past the saddle on the short side. The motor-to-hinge distance is now
   392.2 mm and the hinge-to-tip distance is 444.2 mm. Check the entire
   intended sweep slowly by hand including the folded pose, stand, cables
   and table edge. Stop at any contact or slip.

Both side pads have two Ø1.6 × 6 mm pilots on 12 mm centers for future
off-axis sensing brackets. Leave them empty. No coaxial sensor fits
behind the screw with the tubes installed.

Weigh the completed hinge before relying on the balance maps. The two
collars have 28.8 cm³ combined solid volume before infill. Bearings alone
add about 10 g. The study assumes a 40 g point mass, end pivots at full
reach and ideal axial alignment. The actual geometry and inertia differ.

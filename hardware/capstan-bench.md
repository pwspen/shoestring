# Compact 2:1 capstan bench

Run `mise run capstan-bench` for `build/capstan-bench/capstan-bench.zip`.
The STLs are in mm. Choose the drum by looking at the existing orange pinion. Keep a matching pinion.
The two options share the same 180 mm centres, support, cap, spacers and lugs.

| Pinion on motor | Print | Matching spare | Lever-side view |
|---|---|---|---|
| Two separate lines, stopper pockets on pinion | drum-two-line.stl | pinion-two-line.stl | assembly-two-line.glb |
| One continuous line, flared pinion lips | drum.stl | pinion.stl | assembly.glb |

Open `axle-section.glb` for the shared cutaway. From left to right, the
dark support holds the shaft, gold spacers flank the silver bearings and
the red collar retains the stack just behind the tube.

The views show neutral with a 330 mm example lever. Hardware is simplified,
knots and most fasteners omitted. This fixture is independent of the arm BOM.
Both new drums require the new support. Retire the 625s and shoulder screw.

**Unrated, hand-turn only.** Disconnect power, support the tube, leave the
eye empty and keep the 5667N15 springs off. Keep fingers clear of tangencies.
The shaft is still supported from one side. The printed stops, clamp,
bearing seats, shaft retention and cord anchors have no verified load rating.

## Print and gather

Start with PETG, 0.2 mm layers, four perimeters, five top and bottom layers
and 20% infill. Use solid spacers and lugs. Keep the supplied orientations.
Inspect bridges at the saddle bore and the support pointer. Support locally
where needed. Keep support out of the cord passages, slots and tracks.
Print bearing-gauge and shaft-gauge first in the same material and settings.
Try the actual 608 in the Ø22.1 seat. Press only on the outer ring. Require a
snug seat with no rocking, creep or binding. Push back out through the centre.
Check each bearing on the clean Ø8 shaft separately. This assembly needs
a close sliding fit. Stop if it needs driving on or rocks. Check the Ø8.1
horizontal bore and pinch screws with the shaft gauge. The shaft must slide
in loose and lock without the slit closing. Clear support from both slits.
Correct the print calibration or fits before committing to the large parts.

| Print | Quantity | Hardware |
|---|---:|---|
| stand, if needed | 1 | GIM8108-8, eight M3×16 with Ø7 × 0.5 washers |
| matching pinion, if needed | 1 | six M3×12 with Ø7 × 0.5 washers, 2 mm UHMWPE |
| support | 1 | 4138N79 Ø8 × 100 shaft, two M4×30 socket heads, four Ø9 × 0.8 washers and two nuts for pinch clamp, one M4×16 and nut for stop |
| spacer | 2 | two 5972K91 open 608 bearings (8 × 22 × 7), one Ø8 bore × Ø16 OD × 8 wide shaft collar with centred, flush radial hex socket set screw |
| drum and cap | 1 each | 38.1 mm OD tube, four M4×16 socket heads and four M4 hex nuts |
| lug | 2 | press into rear of drum |
| stop-11 or stop-15 | 1 | optional sleeve over Ø7 socket head |
| tie-eye and tie-base | 1 each | two M3×20 with Ø7 × 0.5 washers and two M3 nuts |

Use ordinary 7 × 3.2 mm M4 nuts and 5.5 × 2.4 mm M3 nuts. Slide them into
the slots with flats parallel to the walls. The motor has tapped holes.
See [bench.md](bench.md) for motor mounting and tie hardware only.

## Lay out the two stands

1. Clamp the motor stand and support independently on the same level surface,
   both shafts horizontal at 80 mm. Place the motor output face over the
   table edge. Align the **front edge of the support foot 1 mm behind that
   face**, using a straightedge. The drum rear will sit 8 mm forward of the
   motor face. The estimated motor housing length only affects the preview.
2. Start with 180 mm between parallel axes. The 124 × 84 mm support foot
   has two lateral clamp lands 41 mm wide outside the rib fillets. Leave room to slide it
   toward the motor for stringing. Clamp both wings after tensioning.
   Keep all clamp handles, jaws and cables clear of the lever arc.
3. Deburr the radial ports and fish a leader through each right-angle passage.
   Check that your stopper and secured tail fit fully below the face in a
   Ø7.2 × 5.2 pocket and cannot pull through the Ø2.8 throat. UHMWPE is
   slippery. Pull-test a sample off the rig. If the knot moves, the bend
   damages fibres or a tail fouls the motor, stop and change the termination.

## String at neutral

**Two-line drum.** Allow about 730 mm per line plus both ports and tails.
Start with the witness and longest drum tick up. Thread the rear pockets
before assembly. Viewed from the lever, follow each line from its anchor
toward the free span. Upper uses front pockets, 2½ turns clockwise on the
pinion and ½ turn counterclockwise on the drum. Lower uses rear pockets,
2½ turns counterclockwise on the pinion and ½ turn clockwise on the drum.
The 2.5 and 5 mm leads give 2.84 mm axial change along each span.

**Continuous drum.**

Use one continuous cord. Allow about 1,371 mm of running length plus
both passages, stopper knots and generous tails. Start with extra cord.
Use the pinion witness and the longest drum tick at twelve o'clock.

Viewed from the front, start at the **rear drum pocket**. Seat the knot
before mounting the drum. Follow the drum groove clockwise half a turn
to the lower span. Enter the pinion on the front side of its groove band,
wind clockwise 4.456 turns toward the motor, and leave on the upper span.
Wind clockwise half a turn around the drum to the front pocket and tie off.
Both pinion exits need just over half a turn of empty groove beyond them
at neutral. The rounded flanges are guards. The cord should never touch them.

At 180 mm centres the upper span drops 3.06 mm toward the rear from
pinion to drum, the lower rises the same amount toward the front.
Leads are 2.7 and 5.4 mm at Ø50 and Ø100 mm rope centres. Across ±90°
the drum retains ¼–¾ turn per end. Pinion contact stays constant, with
about 157 mm of cord travel per motor revolution.

## Assemble either version

1. Check motor pin and screw reliefs, M3 engagement and screw length
   before tightening. Feed the six screws through the pinion face.
2. Slide the stop nut in from the side and install its screw from the drum
   side. Fit the chosen sleeve before mounting the drum. The bare head
   gives approximately ±97.6°, Ø11 gives ±94.5°, Ø15 gives ±91.3°.
   Seat both Ø9 lugs in the rear Ø8.9 sockets, leaving 7 mm exposed.
   Ease the fit if needed and verify retention and actual stops by hand.
3. Slip the uncut shaft through the support. Set its tip 42.5 mm beyond
   the flat front boss, leaving 13.5 mm behind the clamp. Tighten both
   M4×30 transverse screws alternately with a washer under each head and nut.
   Mark the shaft at the clamp. Reject slip, rocking, cracking or closed slits.
4. Seat a 608 from the rear and the other through the open tube saddle,
   pressing on outer rings only until they meet their shoulders. The bearing
   centres are 23 mm apart with the rope between them. Check the Ø11 × 2
   spacers touch only inner rings and clear the exposed balls and cages.
   From the boss forward the stack is spacer, drum with both bearings,
   spacer, collar. Slide it on without forcing. Install the collar through
   the open saddle. With the long tick up, reach the set screw through
   the Ø5.5 top hole at 44 mm forward of the motor face. Leave slight
   end float (start with 0.1–0.2 mm) and lock the screw per its supplier.
   There is no inner sleeve. Squeezing the bearing pair together preloads
   the balls. Confirm the screw sits within the collar OD, the shaft end
   projects slightly, and the assembly turns freely without rim rock.
   Mark the collar and verify retention before fitting the lever.
5. Wind as above and slide apart gradually to remove slack. Rock gently
   by hand and check both spans. Static friction can trap unequal tension.
   Ease off and reseat the cord if needed. Clamp both stands near 180 mm.
   Check tracking at both limits and return to neutral from each direction.
6. Slip four nuts into the saddle sides. Clamp the tube evenly across
   the 1 mm split, leaving the two halves separated. Leave about 35 mm
   above centre. The tube centre plane is 69 mm forward of the motor face,
   3 mm farther out than before. Check clearance over the shaft tip.
   Fit the existing weight eye facing out, e.g. 260 mm below the axis.
   Check the whole vertical arc past the pinion, table and both clamps.

## Read and inspect

Ink the ticks at 5° intervals (longer every 15°), mark the tube at the
saddle notch and mark both spans at their pinion exits at neutral. Return to neutral from
each direction, compare the pointer, pinion witness and marks, then check
for creeping knots, scuffing, shaft slip or collar movement. Compare rim
position against a fixed pointer first slack, then with light hand tension.
Repeat at several angles to distinguish runout from tension-induced tilt.
Stop for any visible shift, walking, binding or loose hardware. Recheck
after settling. The old rotating bolt encoder mount is gone.

On the continuous version the pinion relies entirely on friction. Stop
if the marks shift. Motor position alone cannot detect slip. At 1 N·m
motor torque the tension difference is already 40 N. Equal preload adds
nearly twice that preload as radial load. The arm's 400 N per strand
design assumption does not apply to this printed rig.

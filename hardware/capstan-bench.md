# Compact 2:1 capstan bench

Run `mise run capstan-bench` for `build/capstan-bench/capstan-bench.zip`.
The STLs are in mm. Open `assembly.glb` from the lever side, with the orange
pinion on the left. It shows neutral, simplified hardware, a 330 mm example
lever and the continuous cord path up to the ports. Knots and most screws are omitted.
This fixture is independent of the arm design and its bill of materials.

**Unrated, hand-turn first.** The one-sided axle, plastic nut lands, printed
stops and cord terminations have no verified working load. Disconnect power,
support the tube and leave the eye empty. Keep fingers out of both tangencies.
The stops are reference limits for slow hand motion only.

## Print and gather

Start with PETG, 0.2 mm layers, four perimeters, five top and bottom layers
and 20% infill. Use solid spacers and lugs. Keep the supplied orientations.
Inspect bridges at the saddle bore and the support pointer. Support locally
where needed. Keep support out of the cord passages, slots and tracks.
Check the bearing seat and slots with the actual hardware before assembly.

| Print | Quantity | Hardware |
|---|---:|---|
| stand, if needed | 1 | GIM8108-8, eight M3×16 with Ø7 × 0.5 washers |
| pinion | 1 | six M3×12 with Ø7 × 0.5 washers, one 2 mm UHMWPE cord |
| support | 1 | two plain 625 bearings (5 × 16 × 5), one M4×16 socket head with hex nut for the stop |
| spacer | 2 | one Ø5 × 12 shoulder screw with 8 mm M4 thread, one M4 hex nut |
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

Use one continuous cord. Allow about 1,371 mm of running length plus
both passages, stopper knots and generous tails. Start with extra cord.
Use the pinion witness and the longest drum tick at twelve o'clock.
The pinion and drum are a matched pair. Replace both earlier two-line parts.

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

1. Check motor pin and screw reliefs, M3 engagement and screw length
   before tightening. Feed the six screws through the pinion face.
2. Slide the stop nut in from the side and install its screw from the drum
   side. Fit the chosen sleeve before mounting the drum. The bare head
   gives approximately ±97.6°, Ø11 gives ±94.5°, Ø15 gives ±91.3°.
   Seat both Ø9 lugs in the rear Ø8.9 sockets, leaving 7 mm exposed.
   Ease the fit if needed and verify retention and actual stops by hand.
3. Seat both bearings from the front of the support into the Ø16.1 bore.
   Check for a snug fit without play. Feed the drum nut through the round
   rear window and slide it toward the axis. The shoulder screw enters
   from behind. Stack one 1 mm spacer, both bearings, then the other
   1 mm spacer against the drum. Only the inner races should touch the
   spacers. The head rotates with the drum. Reject rubbing shields,
   rocking, a sinking shoulder, loose races or a nut that backs out.
4. Wind as above and slide apart gradually to remove slack. Rock gently
   by hand and check both spans. Static friction can trap unequal tension.
   Ease off and reseat the cord if needed. Clamp both stands near 180 mm.
   Check tracking at both limits and return to neutral from each direction.
5. Slip four nuts into the saddle sides. Clamp the tube evenly across
   the 1 mm split, leaving the two halves separated. Leave about 35 mm
   above centre. The tube centre plane is 66 mm forward of the motor face.
   Fit the existing weight eye facing out, e.g. 260 mm below the axis.
   Check the whole vertical arc past the pinion, table and both clamps.

## Read and inspect

Ink the ticks at 5° intervals (longer every 15°), mark the tube at the
saddle notch and mark both spans at their pinion exits at neutral. Return to neutral from
each direction, compare the pointer, pinion witness and marks, then check
for creeping knots, scuffing or axle movement. For a future MT6701 the rear
has M2 slots on a 17 mm square and Ø13 access to the rotating bolt head.
Choose a diametric magnet, attachment and board spacing after measuring
the actual gap and checking field strength. No sensor or wiring is included.

Pinion traction relies entirely on friction. If the marks shift relative
to the pinion, stop and investigate. Motor position alone cannot detect slip.

At just 1 N·m motor torque the tension difference is 40 N. Equal preload
adds nearly twice that preload as radial load even at zero torque. The
rope plane overhangs the bearing pair by about 21 mm and the tube by
64 mm. Neither bearing catalogue capacity nor the motor rating qualifies
the cantilever. Verify the axle, clamps, retention and guarding separately
before powered or weighted testing.

# One hinge per side, three compliant fingers

See the [ribbed finger alternative](ribbed.md) for the internal tendon and accessible stopper.

**HOLD fabrication and powered motion.** Run `mise run paddle` to regenerate
[the report](../build/paddle/report.md) and [six poses](../build/paddle/poses.glb).
The individual GLBs are in metres. Open, pinch and wrap form one row.
Spread, fist and blocked form the other. The [comparison](../build/paddle/comparison/poses.glb)
moves the hinges forward 9 mm instead of 12 mm. Edit `[paddle]` in
[arm.toml](../src/robot/arm/arm.toml). Standard and Split use the [jointed tool](fingers.md). Trio uses the
[ribbed variant](ribbed.md).

## What moves

The **eight modeled pieces** are a rigid frame, two rigid paddle drums,
two metal axles and three soft pieces. The amber trough stays on the
frame. The turquoise thumb and green fork each include the heel, bending
webs, pads and return tails in one continuous piece. The pair has one
rigid rotation. If a proximal contact blocks it, only the soft parts can
continue moving. The dowel is a test object.

This count excludes the [wrist mount](tool.md) fasteners and spacers, three
cable connections, braid, splitters, liners, anchors and retention hardware.
Keep the five-hole mating pattern. The faces and contacts are idealized.
Develop positive heel retention, strip anchors, axle retention, stop faces,
web fillets, guide seats and screw access before turning this into print parts.
The common frame and drums are PETG candidates. Try 95A TPU on coupons first.

## Where to put the hinges

Start **12 mm forward**. The pins are 79 mm from wrist centre, 50 mm apart,
on a frame starting at X 32 mm. The first segment shortens from 42 to 30 mm.
The distal pad centre remains 32 mm from the nominal bend. The two bends are
constant-length circular arcs, so at pinch the tip turns 29.9° and the pad
lands at X 137.0 mm. Hollow 2 mm pad walls allow local collapse. The pair
meets on a flat seam. The thumb is 12 mm wide to pass between the branches.

Advancing 6 / 9 / 12 / 15 mm gives 151.0 / 146.4 / 141.8 / 137.2 mm between
the same open pad points, versus roughly 160 mm today. These are point spans.
The first two choices leave zero and 0.2 mm respectively at the cable inlets.
The last leaves less than 0.8 mm at the opposite root and frame during curl.
With 12 mm advance the smallest inlet gap is 0.6 mm at the thumb return.
Check movement of the palm walls against both cords under compression.

The Ø44 mm dowel axis is 24 mm ahead of the new pins, parallel to them.
This is a deeper wrap than the installed study's 45 mm station. Solve
proximal tangency first, then bend until the hollow pad touches too.
At 7.7° opening and 29.8° bend there are two contacts per digit.
The dowel is fixed. Slip, deformation and the approach of a free object
are untested.

## Three pulls

Open [guides.glb](../build/paddle/guides.glb) to see the input leads, collars and
ideal offset arcs in the fist. Yellow is curl and pink is spread. Gaps mark
unresolved transitions. Short contact at arc ends represents guide entry.
The cords need restraints to follow these curves under tension.

- Thumb and pair each pull around an assumed 8 mm pitch radius, then
  4 mm inside the tip web's neutral axis. Route near the lateral web's
  centre plane to avoid commanding yaw. Keep the floating equalizer on
  the pair. Both ends receive half the pull and input travel is the mean.
  The nominal fist needs 16.0 mm, leaving 3.0 mm at each disconnect.
- For active spread, split the third pull equally to two short housings
  terminating on the moving paddle. Put each exit 5 mm outboard of its
  lateral web centre, with an anchor on the shoulder beyond the web.
  Shortening each outside arc by 2.44 mm fans the branches 28° each.
  At that angle the ideal inside line radius is about 15.5 mm. The two
  10 mm long lateral webs restore the seam on release. Excess friction or
  unequal loads can leave one side short. Verify both branches before curl.
- The stroke model assumes the short housings isolate hinge motion. Simply
  wrapping this pull on the same drum adds 11.6 mm to the splay demand at
  fist, exceeding the 10 mm available. Fitting the splitter and housings
  without stiffening the hinge is unresolved. The mesh study checks the
  straight inlet lines and disconnect sweeps with the first two socket
  tangents re-aimed and the bottom guide retained. It omits actual cable
  hardware, the new housing bends and routing beyond those tangents.

## Closing sequence and limits

1. From 50° open, curl to pinch. Then spread before going deeper.
   The fork splits 9 mm past the pin. Splaying only the distal pads
   would leave the shoulders in the thumb's path. The old 18° per side
   produces contact in the sampled pass.
2. Target a root stop 33° inward. The trial springs give about 49° tip
   bend there. Continue pulling to 63° tip bend, 96° total. The old
   45° plus 75° fist hits the opposite root and frame. No latch is modeled.
   Release in reverse. The 28° path has about 1.9 mm minimum digit gap,
   3.1 mm to opposite root hardware and 2.9 mm to the frame or palm.
   Gaps sample prescribed paths at up to 1° steps, including a comparison
   with linear interpolation. Mesh tests cover unloaded geometry only.
3. Hold the thumb, first branch and shared hinge at pinch angles.
   With no spread the thumb blocks the extra curl. At full spread the
   other tip can move 24.3 mm over 45° geometrically. Limit that to 21.1 mm
   over 38.9° to keep the 2 mm braid on at least a 6 mm radius. At this
   boundary there is zero tolerance margin. The equalizer needs another
   1.36 mm of input. A fixture must supply the blocking reactions.

## Can it reopen?

A dorsal strip stretches over each drum. The fork uses two strips of the
same section to leave the inlet clear and double the return torque.
Estimate axial stiffness as EA/L and web torque per radian as EI/L.
With an illustrative 20 MPa modulus the parallel-root free bend is 29.6°,
close to pinch. Fist demands roughly 24% extension in the return,
15% surface strain at the tip and 8% laterally. These large strains make
the linear estimate provisional. Test actual printed sections, layer
adhesion, curling of the narrow tails, creep and hysteresis after a long hold.

At fist the estimated pair line needs 59 N upstream against 78.5 N
continuous using only the installed housing losses. This excludes payload,
guide losses and preload. In particular the ideal return goes to zero at
open, below the 5 N sensing floor. Measure passive release through the real
path and retune preload and winding margin together. Line tension alone
cannot establish object pressure.

## Catch surface

The 1.2 mm membrane forms a 32 mm wide, 38 mm long trough with 6 mm rise.
Rolled lips lead to side walls that can buckle toward the space above
the plate. The centre has 18.9 mm of empty depth. A 15 mm stroke would
leave 3.9 mm there. This does not guarantee that stroke across the trough.
A 60 g dummy at 1 m/s carries 30 mJ, requiring 2 N average braking force
over 15 mm, plus weight for a vertical catch. Measure force versus travel,
peak load and bounce for centred and edge hits before trying a fragile
object. Check for hard contact at the supports and for trapped braid.

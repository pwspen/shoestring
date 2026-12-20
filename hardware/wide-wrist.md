# Wide travel wrist

**Default for six-line CAD and simulation. Hold ordering, cutting and
powered motion.** Run `uv run main sim --no-leader` for an automatic
sweep or `uv run main cad` for the full arm in `build/tripod.json`.
The separate two-finger reference remains in `build/arm.json`.

Wrist-only comparisons and their clearance figures retain the reference
rotor hand. For the current tool see [split-pad hand](fingers.md).
Run `mise run wrist` and open `build/wrist/straight.glb`, `up.glb`,
`down.glb` and `side.glb` to inspect the lime green cords and purple finger
housings. The neutral SolidCraft script uses chords for nonplanar wrist
cords. The receiver and [tool templates](tool.md) use the same geometry.
The support shapes are fit envelopes and have no cut files.
`mise run wide-wrist` produces the same study in `build/wide-wrist/`.

The design keeps the 50 and 20 mm factory-flat shafts, Pololu hubs, single
universal, three wrist pullers, bank tension sensors and removable hand.
Newton uses independent hinge stops. The simulator projects commands
with `tripod.project` into a tapered envelope in degrees,
`(|pitch|/80)^1.3 + (|side|/30)^1.3 <= 1`. At 60° pitch about 12° of
side travel remains. The relocated reader box is a space reservation only.

## Why the cord needs a contact surface

At the ends of travel all three straight pulls would turn the hand in
the same direction. No choice of positive tensions can hold that pose.
The table gives signed pitch moment arms in mm. The comparison uses
the same flared inlets and moving plate for both routes.

| Pitch | Without transverse sleeves A / B / C | With sleeves A / B / C |
|---|---|---|
| −80° | −2.68 / −21.46 / −21.46 | +11.70 / −21.46 / −21.46 |
| +80° | +44.26 / +7.96 / +7.96 | +44.26 / −5.80 / −5.80 |

One smooth tube above the joint and two shorter tubes below provide
those second tangents. The cord lifts away when it can go straight.
A fixed Ø10 sleeve lets the contact walk sideways without steering,
flanges or a bearing. The model unrolls the contact into a straight
line, then reconstructs its helical path. The three rounded entry
flares protect the cord where it leaves the axial run. Each bend uses
a nominal 6 mm minimum cord centreline radius. Use polished wear
surfaces, e.g. replaceable ceramic eyes and hard-coated smooth sleeves.
Aluminum density is a placeholder. No smoothness, coating, friction
coefficient, stock fit or working life has been established.

## Assembly concept

1. Fit the [shaft stack](tripod.md#shaft-stack) and tighten both hubs
   and joint set screws before adding the brackets. Fit the four metal
   cheeks to the cap lands and spacers under the remaining two screws.
   The lower cheeks have a relief for the third housing. The cross
   straps carry the entry flares. Tighten the cap screws before installing
   these straps and sleeves to keep the driver path open. Fit the upper
   sleeve between cheeks
   and each lower sleeve from its outboard cheek. Resolve the strap
   joints, anti-rotation, sleeve and liner capture before fabrication.
   The current shapes omit bend details, retainers and their mass.
2. Feed the three wrist lines axially. Run A over the top sleeve and
   B and C under their respective sleeves. Pass through the plate and
   Ø10 through-bored beads, then tie and proof the stoppers. Check that
   each bead rocks in its Ø9.65 seat on the 40 mm radius. The nominal
   radial overlap is just 0.175 mm. Test pull-through and unloaded
   retention, including lateral acceleration and slack recovery.
3. Fit 250 mm finger housings, keeping the third loop clear of the
   right lower cheek. Fit the hand per [tool.md](tool.md). The removal
   sweep requires a slim 8.8 mm wrench head envelope. Verify the actual
   tool on the lower nut and check release by hand at neutral.

## Results and limits

The CSV samples 197 poses at 4° pitch spacing with centre, half and
full side travel in each direction. It tests joint torque in any
direction, allows for spring travel and uses a capstan bound with
assumed friction coefficient 0.08. The three line loads solve two
torque equations. Adjusting their sum with pose keeps every line in
the sensor and drive range for the requested torque disk.

| Sampled quantity | Result |
|---|---:|
| Minimum torque capacity with 72 N total | 0.109 N·m |
| Minimum capacity with optimized total | 0.254 N·m |
| Total line load selected for 0.25 N·m | 72–125.7 N |
| Minimum bank travel remaining | 22.53 mm |
| Peak transverse reaction from wrist cords alone | 82.8 N |
| External rigid / moving cord / line-to-line gap | 0.875 / 0.545 / 0.774 mm |
| Internal yoke gap / fixed feed to inlet wall | 0.375 / 0.300 mm |
| Smallest cord edge margin on a sleeve | 0.879 mm |
| Tightest housing bend / design floor | 22.012 / 22 mm |

The internal yokes fall below the general 0.5 mm clearance target.
The purchased joint's internal geometry is conjectural. The sample
must articulate to both ends under compression **and** transverse
load. Check shaft slip, socket stops, plate and support deflection,
roll backlash and reversing wear. Test the capstan loss in both
directions. The preload schedule leaves little torque reserve. Bank
readings alone cannot capture friction history or prove tool force.
The near-zero housing bend margin needs a physical spring-back test
and a tolerance study. Sampled geometry cannot establish continuous
clearance, loaded tracking, gravity or payload capacity.

At neutral pinch the modeled distal hardware excluding the unchanged
tube rises from 221.74 g on the [45° reference](tripod.md) to 223.47 g. Locked-axis inertia contributions
including the tube, in kg m², use the same zero fold and roll.

| Design | Lift | Elbow | Roll | Pitch | Deviation |
|---|---:|---:|---:|---:|---:|
| 45° reference | .327550 | .071408 | .0001811 | .0002501 | .0002519 |
| Wide | .329852 | .072084 | .0001755 | .0002511 | .0002519 |

This removes three wheels and their axles. Four cheeks, three transverse
straps, three flares and three sleeves remain. The single-sided lower
supports in particular need a retention and stiffness solution before
claiming an assembly or weight advantage.

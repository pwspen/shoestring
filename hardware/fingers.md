# Jointed split-pad hand

**Fit and force study. Hold fabrication and powered motion.** This tool uses the
[keyed face](tool.md), its own Bowden stops and three spare bank channels.
It is the default simulated hand. The [wrist comparison](wide-wrist.md)
retains the rotor tool and the manufacturing BOM retains the two-finger claw.

Run `mise run hand` to print the estimates and generate `build/hand/`.
Inspect `pinch.glb`, `open.glb` and `wrap.glb` in metres. Run `hand.json`
in an empty SolidCraft document for the solids and eight hinge axes.
The zero pose has straight fingers. Drive each of the three bend joints to
30° for pinch. The standalone script assigns appearances. The GLBs also
show the moving compression spring and the floating sheave with its short
loop of cord. Their mass is in the palm allowance.

## Mount

The keyed plate is the palm. All three curl pins start 58 mm ahead of
the wrist centre, 26 mm ahead of the spacer faces. The thumb fork rises
from the plate. Two 3.2 mm walls support each Ø2.5 × 11.6 mm yaw pin in
double shear. The moving forks join their pivot bosses directly. The
central channel between them passes the pair disconnect.

In `[fingers]` choose `material = "petg"` and `plate = 0.0075` for the
integral print with four M3 × 20 mounts. For a sheet trial use
`material = "aluminium"` and `plate = 0.003` with four M3 × 16 mounts.
The two bearing blocks and thumb fork then take two M2 × 6 screws each
from behind. The model reserves nominal thread envelopes. Check thread
pullout and head access before printing. Fuse touching PETG features on
each rigid part before slicing. Check layer direction, pin retention,
bearing wear and bending under load on a fixture.

The 5.2 × 31 mm window at Y −25 mm lets both tails enter the 6 mm
spacer gap. The Ø4.45 mm return spring runs across the gap between
tails, with its axis 29.0 to 29.6 mm ahead of the wrist centre. Check
the spring ends and the clearance to the wrist plate under deflection.
The lower corner enters the generic wrist stopper allowance. A sampled
sweep of the moving knots gave over 4 mm to the plate. Recheck with
real knots and loose ends.

## Grasp

Two opposing fingers sit 10.8 mm either side of the thumb plane. All three
use the same 42 mm root link, 32 mm from second pin to cap centre and
Ø18 mm cylindrical TPU sleeves. The root axes are 50 mm apart across
the grasp. In pinch, 32 sin(30°) + 9 = 25 mm puts both pad surfaces on
the centre plane. At full opening those same points are 160 mm apart across the grasp.
Full splay separates the opposing seam points by 41.0 mm in Z at that
opening. These spans measure points on the pads. The object must also
clear the rest of the fingers and palm.

A hemisphere on each end rounds the approach. On the
opposing pair the inside of each cap extends to the seam. This keeps the
thumb from dropping into the valley between two round tips.

A soft 0.8 mm trapezoidal rib seats in a flared recess. It braces slip
along the finger while both pads line up. The mesh check finds interference
after 1 mm of slip in either direction and free withdrawal once separated
by the rib height. There is no hook or release actuator. Expect some
compliance and lost motion. The rigid simulation omits the rib contact force.
Measure peel and shear before relying on this feature to hold load.

The sleeve stays soft around the whole circumference. Each fork ear
and each side of the stepped drum blends into its straight rib with
tangent arcs (`fillet = 0.003`, metres). The mesh test sweeps the
two joint ranges independently in one-degree increments. This checks
clearance only. Measure crack initiation and creep at the transitions.

## Three pulls

| Station | Command | Mechanism | Nominal geometric stroke |
|---|---|---|---:|
| 2 | thumb | One flexor across both joints | 8.38 mm |
| 6 | pair | Floating pulley and continuous two-ended flexor | 8.38 mm |
| 4 | splay | Pull both rear tails together | 3.71 mm |

The [leader trigger](../src/robot/robots/leader.md) opens and spreads
together. Independent commands allow a wide wrap or parallel pinch.
Fit the equalizer in the palm so both branches see the same long housing.
Each end receives half the input force. Pulley travel is the mean of the
two branch strokes, so either digit can keep closing after its mate lands.
A tied Y would constrain both strokes and fight adaptation. Route each
branch through its splay axis to minimize coupling. Each flexor needs
guides on the inside of both bends and a distal termination. The model
assumes constant 6 mm moment arms. Check guide rub, knot space and loss
throughout travel before committing to the cup and fork dimensions.

At full free curl the Ø4 × 6 mm disconnect has 13 − 3 − 8.38 = 1.62 mm
left to the socket. The simulator adds up to 0.85 mm of drum movement at
centred pinch to load the idler. Check the collar under asymmetric load,
overtravel and release. The nominal travel check excludes cable stretch.

Use three root torsion springs at 0.066 N·m/rad and three distal springs
at 0.110 N·m/rad. Free motion divides 50° at the root and 30° at the
second joint. A stopped root lets the distal link bend further, up to a
75° stop. First estimate with 1 mm wire on a 7 mm mean diameter gives
7.0 and 4.2 active turns in 8.5 mm recesses. Wind the thumb to 63 N·mm
and each opposing finger to 33 N·mm initially. Check leg geometry, winding
hand, stress, fatigue, coil growth and pin retention with a spring supplier.
The annuli reserve coil space only.

Splay is ±18° about mirrored pivots 17 mm behind the roots. A 12 mm
rear lever on each yoke compresses one spring between the tails. Target
0.55 N/mm with 5.25 N installed preload. At full spread the angled tails
leave about 8.5 mm for a square-ended spring, close to the 6.1 mm estimated
solid height. Prototype swivelling seats and a sliding guide against buckling.
Try mirrored printed gear sectors to keep the two sides in step. CAD links
the axes equally and Newton uses a compliant coupling. The synchronizer,
spring seats, sheave carrier, cable guides, bond joints and physical stops
still need detail design.

## What to measure

For a fixed Ø44 mm dowel centred 45 mm ahead of the roots, a planar
spring-energy solve predicts root openings of 15.4° and 13.9° and distal
bends of 40.1° and 35.9° (thumb and pair). It uses frictionless capsule
contact, centred splay and no gravity. This demonstrates wrap geometry.
It gives no lift rating or proof against slip. In Newton the links contact
playground objects as rigid meshes. Two soft contacts approximate the
thumb against the seam. No distributed TPU deformation is simulated.

The three estimated tool loads in this case are 27.0, 38.5 and 10.5 N
in table order. The middle value includes both branches. The bank senses
line tension. It cannot distinguish the two contact forces, the moment
arm of a contact or friction from grip. Use the [tendon bench](tendon.md)
to sweep each line both ways with known loads before inferring grip.
With the assumed housing friction and sampled wrist angles, winding the
pair could require 71.5 N against 78.5 N continuous. At release the lowest
estimate is 5.68 N, only 0.77 N above the idler's lower stop. Extra bends,
stiction and spring tolerances could consume that margin. Live `line_N`
uses ideal transmission. The separate study screens friction.

The PETG study totals about 113 g including mounting hardware, stops,
the moving share of the housings and a 9 g allowance for guides, the
compression return, differential and cord. Overlapping features count
separately and inertias use envelopes.

A planning estimate
in USD is $3–5 for plastic and the blank, $7–14 for seven springs and
$5–10 for eight pins, pulley, line and adhesive. That gives **$15–29**
excluding labour, shipping, custom spring minimums, bank and wrist.
No supplier quotes. Start with one finger and a spring scale, then the
pair on a fixture. Block one root, compare branch travel, pinch a thin
shim, wrap the dowel and verify passive release at both wrist extremes.

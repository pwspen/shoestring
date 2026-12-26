# Jointed split-pad hand

**Fit and force study. Hold fabrication and powered motion.** This tool uses the
[keyed face](tool.md), its own Bowden stops and three spare bank channels.
Standard and Split use this tool. Trio uses the [ribbed hand](ribbed.md). The [wrist comparison](wide-wrist.md)
retains the rotor tool and the manufacturing BOM retains the two-finger claw.

The [isolated finger fixture](finger-fixture.md) studies actual springs,
seats, stops and cord routing separately from this installed hand.

Run `mise run hand` to print the estimates and generate `build/hand/`.
Inspect `fist.glb`, `pinch.glb`, `open.glb` and `wrap.glb` in metres. Run `hand.json`
in an empty SolidCraft document for the solids and eight hinge axes.
The zero pose has straight fingers. Drive each of the three bend joints to
30° for pinch. The standalone script assigns appearances. The GLBs also
show the moving compression spring and the floating sheave with its short
loop of cord. Their mass is in the palm allowance.

## Mount

The keyed plate is the palm. All three curl pins start 67 mm ahead of
the wrist centre, 35 mm ahead of the spacer faces. Each root fork
widens from the Ø12 mm drum to 14 mm at its support. The thumb support
meets the plate with a channel for the sliding disconnect. The other
forks flare into moving yokes. Their 4 mm necks clear the two 3.2 mm
bearing walls, with the pair disconnect passing between the forks.

The model uses six Ø2.5 × 16.5 mm steel curl pins and two Ø2.5 × 11.6 mm
steel yaw pins in double shear. These are flush stack lengths. Stock
lengths, fits and retention still need selection.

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
Full splay separates the opposing seam points by 52.0 mm in Z at that
opening. These spans measure points on the pads. The object must also
clear the rest of the fingers and palm.

A hemisphere on each end rounds the approach. On the
opposing pair the inside of each cap extends to the seam. This keeps the
thumb from dropping into the valley between two round tips.

The two medial faces are flat and meet without a key. Each continues
4.5 mm behind the cap centre so the fingers can slide past each other
as the differential takes up uneven travel. The rigid meshes slide in
both directions. Test real TPU for sticking under squeeze.

## Link assembly

The PETG struts are 7 mm wide (0.58 drum diameters) with 3 mm tangent
fillets. The TPU begins 6.5 mm from each axis, leaving 0.5 mm beyond
the drum. Local rounded covers over the fork ears bring the width along
the pin to 19.9 mm, leaving 1.7 mm between parallel fingers. The inside
corners are bevelled for the full 75° bend.

1. Fuse the rigid features of each link separately. Dry-fit the spring,
   cord and pins before bonding. Keep the pin bores and spring seats free.
2. Bring the two proximal TPU halves in from opposite sides in the curl
   plane. Bond them to the core and to each other along the split.
3. Slide the distal sleeve over the free end of the core, aligning the
   pocket with the strut and the flat cheek toward its mate. Bond in place.
4. Seat the springs and fit the curl pins from the outside of each fork.
   Check free return and sliding before applying load.

The sockets allow 0.1 mm per side. Check print tolerances and adhesive on
coupons. Mesh tests sample the installation paths and sweep curl and yaw
in one-degree steps. The pads clear the adjacent parent by at least
0.5 mm in the curl sweeps. Test bond peel, tendon rub, fatigue and creep
at the transitions on a fixture.

## Three pulls

| Station | Command | Mechanism | Nominal geometric stroke |
|---|---|---|---:|
| 2 | thumb | One flexor across both joints | 17.80 mm |
| 6 | pair | Floating pulley and continuous two-ended flexor | 17.80 mm |
| 4 | splay | Pull both rear tails together | 3.71 mm |

The [leader trigger](../src/robot/robots/leader.md) reaches pinch
at half travel (8.38 mm pull), splays the pair to 18° per side and then
curls all three fingers inward. The model reaches the −45° root stop at
57° distal bend. The last 1.88 mm of pull bends the tips to 75°, a total
turn of 120°. Release reverses the sequence. The mesh sweep samples the
unloaded path including the moving equalizer. Object contact, independent
trims and elastic deflection can change the clearances.

Fit the equalizer in the palm so both branches see the same long housing.
Each end receives half the input force. Pulley travel is the mean of the
two branch strokes, so either digit can keep closing after its mate lands.
A tied Y would constrain both strokes and fight adaptation. Route each
branch through its splay axis to minimize coupling. Each flexor needs
guides on the inside of both bends and a distal termination. The model
assumes constant 6 mm moment arms. Check guide rub, knot space and loss
throughout travel before committing to the cup and fork dimensions.

Longer forks and yokes put the curl pins 9 mm farther forward while
keeping the yaw pivots and lower guide fixed. This clears the travelling
sheave and gives each curl line 30.04 mm of straight lead. At full opening
the Ø4 × 6 mm disconnect ends 22 + 3 = 25 mm from the socket. It moves
toward the socket, leaving 22 − 3 − 17.80 = 1.20 mm at full curl.
The simulator adds up to 0.85 mm of drum movement at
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

Splay is ±18° about mirrored pivots 26 mm behind the roots. A 12 mm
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
pair could require 73.3 N against 78.5 N continuous. At release the lowest
estimate is 5.54 N, only 0.64 N above the idler's lower stop. Extra bends,
stiction and spring tolerances could consume that margin. Live `line_N`
uses ideal transmission. The separate study screens friction.

**Full fist exceeds the estimated continuous pair drive rating.** With
the distal springs at 75°, the ideal thumb and pair loads are 34.5 and
59.0 N. The sampled friction model predicts 65.4 and 112.3 N upstream.
The pair exceeds its continuous rating by 33.9 N. The simulator holds
under ideal line tension. There is no latch. Verify friction and revise
the spring or transmission design before attempting powered closure.

Estimated drum travel from open preload including idler compliance is
29.0 mm thumb, 38.5 mm pair and 8.5 mm splay. The centred [bank](bank.md)
allows 75 mm each way. The pair has 36.5 mm nominal winding reserve.
These extrapolated demands assume linear compliance even beyond the
continuous load limit and exclude knot, dead wrap and stretch allowances.

The PETG study totals about 127 g including mounting hardware, stops,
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

# 45° wrist reference and removable opposing hand

The [wide wrist](wide-wrist.md) is the six-line default. This document
describes the earlier 45° routing and the shared shaft stack and hand.

**Fit study. Hold fabrication and ordering.** The six-line arm keeps its
523 mm pitch station, forearm roll drive, three coupled wrist tendons and
three independently sensed finger angles. The bank provides all tension
readings. The two-finger benchmark, its fork, cut list and BOM stay separate.

Run `mise run wrist-reference` for the 45° comparison under
`build/wrist-reference/`. In Python use `spec.load(wide=False)`.
Run `neutral.json` or `receiver.json` in a fresh SolidCraft document.
These cutaways assign appearances only. Use the study for mass and inertia.
The GLBs show the receiver, neutral hand and 45° diagonal tilt. Follow
the lime green cords and purple housings. The last 32 mm of tube is cut away
above the axis for inspection. The two dark green `wrist_reader_reserve`
boxes are clearance and mass allowances only, 5 × 11 × 10 mm and 3 g each.
Their mounts, wiring and angle measurement remain open.

The reference model uses ideal intersecting hinges. It omits joint
play, shaft and housing elasticity, pin friction and idler spin.

## Shaft stack

Use ready-made parts, vendor-cut and formed profiles and finished prints. No shop
operations on shafts, bores or tube. The following parts are fit references
only. Confirm revision, stock, tolerances and the trial joint on a sample.

- goBILDA stainless 6 mm D-shafts [2101-0006-0050](https://www.gobilda.com/6mm-d-shaft-stainless-steel-50mm-length/)
  and [2101-0006-0020](https://www.gobilda.com/6mm-d-shaft-stainless-steel-20mm-length/).
  Allow 11 and 4.2 g respectively. The factory flat is 0.5 mm deep.
- Two [Pololu #1999 aluminum hubs](https://www.pololu.com/product/1999),
  each 6.8 g plus its two M3 set screws. The [drawing and STEP](https://www.pololu.com/product/1999/resources)
  give Ø25.4 × 9.2, a 5 mm flange and Ø12 boss. Use the STEP pitch radius
  9.525 mm, rounded to 9.5 on the drawing. Use alternate tapped holes.
  The CAD represents threads with smooth clearance envelopes.
- Yeebyee trial single joint from the proposed listing, Ø11 × 23 mm, two
  6 mm bores and two M4 set screws. Everything inside that envelope is a
  hypothesis, including the 11 g mass, blind shoulders, yoke relief, pin
  diameters, screw phase and the 5.5 mm usable depth in each end. The CAD
  separates the moving components of this purchased part for simulation.

All X stations are mm from the joint centre, positive toward the hand.
The 50 mm shaft runs from −56 to −6. The 20 mm shaft runs from +6 to +26,
through the moving plate into contact with the thrust disk. Each shaft
engages the full 9.2 mm of its hub. Hub-to-coupling gaps are 35.3 and
3.8 mm. The trial M4 centres are 2.75 mm from the joint ends, leaving
0.75 mm from the screw envelope to each end of the engagement.

Under compression the solid cap and disk bear directly on shaft ends.
This assumes both coupling sockets have solid internal stops clear of
the moving cross. The flats take reversing torque through set screws.
Reverse pullout relies on screw preload and friction. There is no positive
pullout lock. Check the actual stop depths, flat alignment at neutral,
screw reach, pullout, joint play and articulation before using the design.
If the bores run through or a screw misses a flat, change the coupling or
the supplied stack and repeat the screen. Never shorten a shaft to fit.

## Inertia and reach

The new stations preserve the 552.5 mm tube, −60.5 lip, +24.5 plate,
+32 tool face and +50.2 finger axes. Lip to tip stays 200.7 mm.
Relative to the forkless printed stations at 4254133, tube through tips
rises from **368.68 to 376.78 g**. The receiver alone with tube rises
from 310.44 to 318.54 g. Both totals exclude the roll drive and bank.

Whole-arm locked-axis inertia in kg m², including the bank and compact
roll drive in both versions, zero fold and roll, no payload. Pinch uses zero opening, open
uses 50° on all rotors and tilted pinch uses 30° on both wrist axes.

| Pose | Lift | Elbow | Roll | Pitch | Deviation |
|---|---:|---:|---:|---:|---:|
| Previous pinch | .782552 | .098611 | .002088 | .0002471 | .0002486 |
| Pinch | .791394 | .100797 | .002103 | .0002501 | .0002519 |
| Open | .791288 | .100739 | .002120 | .0002393 | .0002580 |
| Tilted pinch | .790183 | .100358 | .002151 | .0002161 | .0002519 |

Across these poses lift rises 1.1%, elbow 2.2%, roll 0.7%, pitch
1.2–1.5% and deviation 1.3%. With the hand removed neutral pitch rises
from .0000495 to .0000525 and deviation from .0000571 to .0000604.
The study also prints the tube-through-tip contributions separately.
Allow for box inertia approximations, estimated hardware and half the
housing mass at each seat. Newton lumps the beads and knots at their
neutral orientations on the plate. The clearance study moves them with
the cord. Weigh samples before drawing conclusions from small changes.

Each station previously had five pieces excluding knots and mounting
screws (printed bracket, wheel, pin, cup, keeper). The new six are two
formed cheeks, wheel, pin, eyelet and ball. Across three lines this adds
three pieces and replaces nine prints and three keepers. The same six
M3 screws and nuts clamp the feet, using shorter screws. Pin alignment
and fitting the eyelet take more care. The hand release stays independent.

## Assembly sequence

The trial assumes square finished tube ends and the following deburred
aluminum profiles from `profiles/`. All dimensions are mm. Check vendor
limits on cut holes, webs, slot widths, edge quality and flatness first.

| Profile | Count | Thickness |
|---|---:|---:|
| ferrule_seat | 1 | 1.5 |
| end_cap | 1 | 3 |
| idler_cheek | 3 per bend direction | 1.5 |
| anchor, thrust_disk | 1 each | 1.5 |
| finger_rib, lower | 2 each | 1.5 |
| shoe | 1 | 1 |

Use one collar and one each of stop0, stop1 and stop2 in `prints/`
(thumb, index, lower). They remain the tube clamp and finger housing
stops. The wrist pulleys and their load-bearing supports have no prints.

For `idler_cheek.dxf` specify bendable 5052-H32 aluminum and a vendor
90° return at the BEND line. Three feet turn each way. The flat assumes
1.5 mm inside radius and K = 0.4. Confirm bend allowance, minimum flange,
hole position and press fit with the vendor before cutting. Require
finished axle holes and deburred edges. All purchased wear parts below
are **stock fit targets with unverified availability and tolerances**.
Match supplier drawings and samples, then regenerate the profiles if
needed. No bench reaming, cutting, filing or tapping.

1. Fit the rear hub on the front of the end cap, with its radial screws
   pointing +Y. Pass three M3 × 8 from behind through ferrule seat and
   cap into the hub, giving 3.5 mm nominal thread engagement. Seat the
   long D-shaft on the cap. Face the flat toward both screws. Tighten
   the longer screw in the flange and shorter one in the boss now.
2. On the moving plate fit the hub from behind with its radial screws
   toward +Z. Sandwich the plate with the thrust disk from the front
   using three M3 × 6, giving 3 mm thread engagement. Seat the short
   shaft against the disk through the Ø6.2 clearance hole. Lock both hub
   screws before adding the beads. Check thread strength in both hubs.
3. Bring opposite cheeks together around the grooved eyelet and wheel,
   feet outward. Engage both pairs of tips in the waist. Support the
   holes while fitting a stock Ø2 × 8 pin through both cheeks. Specify
   retention in the cheek bores and check free wheel spin in the 4 mm gap.
   The model uses line-to-line pin fits. Reject loose pins or bowed cheeks.
   Place the split collar on the tube with its gap downward. Pass all six
   lines through the cap stack and seat it against the rim. Clock A to +Z.
   Fit one M3 × 12 through each foot, cap and collar tab into a rear nut,
   on 18 mm centres per pair. Snug the transverse M3 × 20 and nut, then
   tighten the six feet evenly. Check collar grip and creep on the 0.889 mm
   tube wall. Allow 0.1 mm radial fit gap and 2 mm split before clamping.
4. Slide each shaft fully into the trial joint at neutral. Check the
   first pin lies on Y and second on Z. Tighten the two coupling screws
   onto the flats before threading the moving runs. Mark the interfaces
   for slip checks. The study screens straight driver access in this
   order. Check real key lengths, nut access and torque on a mock-up.
5. Fit the M3 indexing screw, optional board and three housing stops.
   Thread the beads and housings as below. The [tool interface](tool.md)
   defines the mounting pattern, cable release and removal order.
6. Fit each hand rib to the shoe with its tabs seated. Use six M2 × 6
   screws from the rear with ordinary 4 mm across-flats nuts in the
   T slots. Check the 0.8 mm ledges at each 2.4 mm throat for crushing.
   Insert four M3 tool screws before fitting rotors.
7. Sandwich each drum between 1 mm PETG cheeks on a Ø4 × 18 pivot
   with two Ø3 polymer drive dowels. Pin each TPU finger between the
   cheeks with spacers and Ø3 polymer pins at 15 and 21 mm radii. Use
   finished length pins. Fit liners, returns, retainers and the three
   finger readers. Verify indexing, the Ø6 × 2 magnets and 1.5 mm face
   gaps. Check finger return and cable release by hand before loading.

## Pinch and bending

The thumb and index close in the same plane. The third rotor sits 28 mm
below the index. At 50° the pair opens 149.32 mm at the tips. Vertical rods
of diameter 4, 10 and 20 mm centred 45 mm ahead of the shafts contact at
2.57°, 6.51° and 13.41° respectively. A 10 mm tall rod clears the lower
digit. A 60 mm rod contacts all three. These are rigid tangencies. Test pad
compliance, grip stability, slip and independent force sharing on hardware.

Each printed TPU beam is 4 mm wide. Its free depth tapers from 8 to 4 mm
over the 66 mm beyond the clevis. For a transverse tip load, integrate
`(L−x)² / (E I(x))` along that span with `I = width × depth³ / 12`.
At a trial solid-print modulus of 45 MPa, initial compliance is 20.41 mm/N,
about 2 mm at 0.1 N. Do not extrapolate to full grip. Measure large bends,
print orientation, creep, fatigue and recovery. Newton checks contact at
the unloaded shape and has no distributed flexure model.

## Line path and checks

The [bank](bank.md) runs axially at radius 14.5. The rear disk has six
Ø2.6 cord passages. The 3 mm cap has six Ø3.2 holes. The alternating
housing ends seat against the rear disk. Their nominal clearance to the
Ø25.4 hub flange is just 0.30 mm. Check tube centring, cap registration,
housing tolerance and rubbing at the flange before applying tension.
The study measures this fixed seat fit separately from free cable clearance.

### Wrist lines 1, 3 and 5

Run the cord from its cap hole around an acetal Ø14 × 3.6 grooved
sheave on a Ø2 pin, with a Ø2.2 running bore and R6 pitch. Centre it
12 mm ahead of the lip at R20.5. The 53.15° in-plane turn gives 21.5 N
axle reaction for equal 24 N pulls. Two formed metal cheeks take that
reaction into the cap. Feed the cord through the polished ceramic eye
at X −28.5, R36, inclined 25° outward. Its flanges retain it between
cheeks. The trial envelope is Ø10 × 8 with Ø7.5 × 3.4 waist, Ø2.6 throat
and R5.5 flares. The route uses R6 centreline bends. Actual contact
depends on cord compression and the supplied lip profile. Check rocking,
ceramic edge chips, axle walk, cheek spreading and slack derailment.
A keeper could restrain slack only. Any rubbing under tension fails.

From behind, feed bare cord through the closed 2.6 mm radial relief and
into its Ø7.5 round end at R46. Thread a polished Ø8 aluminum through-ball
with smooth Ø3 bore onto the tool side. Tie a stopper beyond it and draw
the ball back onto the seat. The slot runs inward 8 mm centre to centre
for threading. Its narrow tail prevents the ball sliding along the spoke.
The stopper and cord keep the ball captive when slack. Check reseating
after unloading. The assumed Ø5.6 × 4.8 knot must resist pull-through.
Leave the tool clearance shown in [tool.md](tool.md).

The load passes through the ball to the plate rim. The ball must rock
freely so the bare cord clears the cut edge throughout tilt. Only **0.25 mm
radial overlap** remains before tolerances, deburring or wear. Proof-load
a sample seat and check hole growth, indentation, knot creep and cyclic
chafe. A jammed ball could force the cord around the bore lip. Confirm
clearance and free alignment with actual knots, tails and moisture.

Isolate the drives and unload the springs before threading. Leave tails
for adjustment. Start near mid travel, support the wrist at neutral and
take up slack slowly using the existing bank readings and a physical angle fixture.
Set drum references and repeat after bedding in. Coarse lengths still
need enough travel both ways. The study assumes 24 N mean tension and
does not implement automatic take-up.

### Finger lines 2, 6 and 4

Allow 230 mm of free Ø3 housing plus 3 mm insertion at each end,
236 mm overall. Verify actual ferrules before ordering finished lengths.
The upper pair and lower stop feed the three drum tangents directly.
The bottom housing approaches through the open notch. See the
[stop coordinates](tool.md#terminate-the-lines) and stroke checks.

The model uses two pairs of tangent arcs per constant-length service
loop. Changing the lower loop shape reduced the worst cumulative bend
from 478° to 450°. At the assumed sliding coefficient 0.08 this still
allows as little as 53% of bank tension to reach the drum in closure.
Test compression, friction, hysteresis and lift-out under the 13.5 N
equivalent return load. The housing centreline reaches about 113 mm
off axis. Check snagging and table contact, including at deep fold.

### Direct swivel comparison

`swivels.csv` compares 64 combinations of rear shaft (20 or 50), moving
radius (42–56 by 2) and axle advance from the cap station (0–6 by 2).
Keep the 20 mm front shaft. Sample tilt by 1° and azimuth by 2°. Assume
ideal frictionless steering about each axial inlet, no support obstacles
and the same bank limits, ball seats and 24 N mean pull. A negative
torque margin means even a zero-torque hold violates the tension limits.

The `flip` column checks continuous pitch toward alignment. At R46 the
projected radius reaches (46 − 27.39) cos 45° = 13.16 mm, crossing the
14.5 mm inlet. With no wrap there is no steering reaction. The best
non-flipping candidate, R56 on two 20 mm shafts at zero advance, gives
0.253 N·m with only 4.24° minimum wrap. Bearing drag, slack recovery and
the extra 20 mm of plate diameter make that a poor trade. The best
long-shaft direct candidate gives 0.028 N·m. Keep the fixed exits.

## Sweep and bench gates

| Tilt | Rigid gap (mm) | Moving cable gap (mm) | Housing bend (mm) | Torque disk (N·m) |
|---|---:|---:|---:|---:|
| 40° | 1.036 | .966 | 23.40 | .429 |
| 45° | .833 | .696 | 23.07 | .337 |
| 46° | .797 | .630 | 22.99 | .320 |
| 50° | .168 | .331 | 22.57 | .252 |

Sample tilt and azimuth every 5°, every degree around the 45° command
cone and another ring at 46°. Check the purchased joint independently.
Fixed cable clearance is 0.80 mm. At 45° the inlet has 18.50° margin,
the outlet 3.85° and the ball 37.09° to the support cone at the interrupted
seat. The 50° ring fails both 0.5 mm clearance targets. At 55° parts
intersect and the guide angle fails. See the separate [wide travel study](wide-wrist.md) for the default routing.

Use the tangent to the ball centre for the length Jacobian, bank
compliance 4/k and capstan factors exp(±μθ) on the two eyelet bends.
Ignore pulley and ball friction. For 0.25 N·m in any direction at 45°,
the static screen gives 6.89 N minimum wrist tension, 41.68 mm travel
reserve and 2.30 N finger bank margin. Available torque at the boundary
falls from .400 to .337 N·m. The model excludes dynamic payload.

Before powered use, support the hand, start well below 40° and check the
following with a restrained fixture. Keep the command cone at 45° or less.

- Check both senses and diagonals for binding with preload, then measure
  overtravel clearance before setting physical stops. Measure roll play
  under reversing load at neutral and tilt. A 150 mm pointer travels
  2.62 mm per degree. Compression cannot guarantee removal of roll lash.
- Neutral line compression is about 71 N. Sampling torque directions every
  5° gives peaks of 31.45 N transverse load and 0.52 N·m roll moment on
  the fixed side. These exclude impacts, payload reactions, gravity and
  the housings. Check pin thrust, wear, pullout and both shaft flats under
  reversing torque. Cycle and inspect witness marks before trusting grip.
- For a Ø6 shaft with a 0.5 mm flat the weak-axis second moment is about
  55 mm⁴. Treating the whole 56 mm from cap face to pivot as a cantilever
  at 190 GPa and 31.45 N gives 0.18 mm deflection and 96 MPa bending
  stress. This simple transverse load case omits local screw stress and
  joint compliance. Measure shaft flex, plate bow at the outer anchors,
  hub thread damage, collar creep and tube rotation before assigning loads.
- Confirm sensor access and wiring through tilt. Wrist sensing is deferred.
  Use only the existing bank sensors for tension. Calibrate finger force
  on real objects across wrist angles and both directions of travel.

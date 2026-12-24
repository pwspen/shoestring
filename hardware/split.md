# Split elbow and external tendons

**HOLD fabrication, purchasing and powered use.** This prototype
uses two finished 18 inch tubes and retains the 2:1 powered ratios,
three-finger hand and shared lift and elbow drives. Set the trial dimensions in
`[split]` in `src/robot/arm/arm.toml`. Standard remains the comparison arm.

Both links use the full 457.2 mm stock length (`tube.length`) of 1.5 inch OD × 0.035 inch
wall 6061-T6. The upper tube starts 33 mm behind lift and ends 6 mm
before the elbow, giving 430.2 mm between axes. The forearm starts
108.6 mm behind the elbow and ends 60.5 mm before the wrist guide and
fan assembly's pivot, giving 409.1 mm between axes. With the nominal
150 mm hand the sum is 989.3 mm. The horizontal closed pinch projects
976.0 mm forward. The carrier ends 128.05 mm forward of the elbow. The reserved sensor
spaces end at 180.05 mm, leaving 168.55 mm to the wrist seat.

The split elbow is the default for `uv run main sim` and `uv run main cad`.
Use `ROBOT_SPLIT=0 uv run main sim` or `ROBOT_SPLIT=0 uv run main cad` for
Standard. Split carries [two UVC cameras and an A010](vision.md). The rigid
hardware loads the hand and rolling forearm. USB leads are estimated
separately. The benchmark and standalone studies keep their reference designs.

CAD writes the following files under `build/` or beside a custom script path.
Use `--no-build` to skip SolidCraft. The dedicated `mise run split` task writes
the same inspection files under `build/split/` without invoking SolidCraft.

- Open `extended.glb` and `folded.glb` in a glTF viewer. The meshes use metres.
  Gold lines are bare cord. Violet arcs are the constant-length finger housings.
- Inspect `bank.glb` on a cropped tube and `station.glb` with one seat
  populated. Orange marks the keepers. Translucent cyan boxes reserve
  sensor space. The gold segments end at the nominal outlet positions.
- Run `assembly.json` as a SolidCraft batch in a fresh design for editable joints
  and colours. Use `forearm.json` for just the elbow hub through the palm.
  The editable scripts use simplified camera profiles and show the insertion
  of the carbon tubes in cutaway. Inspect the detailed sockets in the GLBs
  and HOLD meshes. The tendons show the neutral pose. `arm.json` adds materials,
  floor references and local print and save paths. Use the latter in a fresh
  material library. The shared print master is `pinion.json`.
  The one-piece fit mesh is `prints/HOLD_capstan_pinion.stl`.
- Read `report.md` for clearances, loads and the same-hand comparison.
  `bom.md` lists individual CAD bodies and allowances. `sheet/` and `prints/`
  are millimetre fit samples. Retain HOLD labels. Some printed envelopes are
  separate pieces of one part. These files cannot be sent directly to a shop.
- Run `uv run main sim --no-leader` or `mise run split-sim` for a hands-free
  Newton fold and return. Add `--solver kinematic` for exact commanded
  positions. Live wrist lines approximate the moving spans from their
  resting shapes. The inspection models use the solved routing.

## Capstan adjustment

Open `service.glb` to see both sockets engaged at zero lift and fold.
The motion views, installed CAD and Newton carry the parked hardware.
The elbow extension and sliding sleeve appear separately in the mass ledger.
The Split layout supersedes the shared [drum motor arrangement](elbow.md).
See `[split.tension]` for the trial dimensions.

The M4 × 0.7 screw supplies linear travel directly. A cam would need a
second lock and a changing lever ratio. Use the printed PETG cheek mount,
tube saddles and open guide as fit samples. Keep the screw, nut, jam nut
and sleeves steel. Each screw reacts about 519 N at preload and could see
926 N unlocked. The 0.231 N·m estimate excludes thrust friction. Confirm
continuous N20 output at the actual voltage before choosing a gearbox.
The estimated elastic travel is 6.0 mm for lift and 7.9 mm for elbow.
Start toward the loose end of the 14 mm slots. Half travel is insufficient
for the elbow. Check both sectors with actual splice lengths and creep.

- Support both links, isolate the main drives and unload the springs.
  The lift N20 sits on the turret. The elbow N20 sits 92 mm forward of
  lift on the upper arm. A permanent straight shaft crossed the folded
  servo bank. Removing the Ø4 mm aluminium extension after setup saves
  carrying it through that sweep. The installed layout saves about
  0.00235 kg m² about lift with both links horizontal.
- For a dry fit, lift the extension into the open guide from below, then
  slide into the motor socket. Slide each sleeve 41 mm toward its screw
  for 5 mm overlap at each end. The model assumes an axially fixed screw
  and traveling sector nut. Verify the socket flats, thrust support,
  nut carrier, access and alignment over travel. Round coupling and nut
  envelopes omit keying and hex corners. Check the sleeve's 0.30 mm
  elbow clearance and 1.10 mm lift clearance by hand. The screen covers
  nominal insertion and sliding, not tools, deflection or hand access.
- Use independent tension measurement. Provide positive sector locking,
  retract and retain the lift sleeve and remove the elbow tool before
  allowing joint motion. Check the mount bonds, lock and interlock.
  **HOLD fabrication and powered adjustment.** Neither round envelopes
  nor the fit prints establish a torque rating.

The +Y passive pair uses separate steel shim stacks behind captive cord
stops. Fit before closing the follower over its journal. The two `trim`
values are in negative then positive channel order. Equal changes tune
preload, differential changes shift angular registration. At the assumed
cord stiffness a 0.05 mm step on both sides changes each by about 7 N.
Only 0.136 mm of equal permanent stretch would consume the 19.5 N slack
reserve at peak. Verify 85 N per cord and phase after bedding and cycling.
Check swage slip, braid damage, seat strength and journal access. The
stops are envelopes and the adjustment requires unloading and disassembly.

## Pivot and stops

Two 18 mm trunnions replace the continuous axle in the opposed ears. The
two tabbed saddle plates bond to the stationary tube 93.5 mm above the pivot.
Both cheeks retain the six-hole drum pattern. Check the saddle bonds, tab shear
and the ligaments around the two cheek reliefs under bending and stall loads.
The front fork edge stays at x = 0, with ties at −64.6 and −6.6 mm.
The tube starts at −108.6 mm. Bank spindles remain at +87.4 mm.
Moving the winch and servo back 39 mm puts the drum at −120.65 mm.
Roll drive centres are 52.5 mm apart. The two elbow drum outlets
are staggered ±28° about 89.625° in the local XZ plane with the service
windows below. Check loaded payout, sector phasing, termination clearances,
guide lips and the tensioner lock through both extremes before fitting any line.

Command 0–180°. Each side has one moving fork plate and a separate fixed
pivot ear. There is no mechanical stop at extension. **HOLD powered use**
until overtravel protection is verified. The −1.75° lower bound limits
the solver and clearance study only. There the roll floor clears the upper
tube by 1.06 mm, about 0.56 mm at the bottom of the ±0.5 mm tension slots.
The other slot extreme leaves only 0.35 mm from winch to flange. Check
tension range and loaded flex.

The closed stop lands on a continuous tapered rim at +191 mm. Six spokes
pass between the lines to the outboard bearing cup. The rim turns with
the bank. Its generator meets both axial end rails at 181° for every
bank angle. Pad clearance at 180° is only 0.251 mm. At 3 rad/s with
1 kg and continued drive, 3 mm of crush on the 6 mm pad implies 845 N
mean force and roughly 881 N at the front 6708. The provisional 2 kN
static rating cannot establish impact capacity. Contact starts on a
line. Check local pressure, off-spoke bending, bearing shock, creep,
bond strength and tolerance before trusting the closed stop.

The stop now lands independently of roll. Keep indexing for hand clearance.
The guide blends roll, deviation and
finger opening to zero and pitch to +50° from 139° to 160° of flexion, at
any lift inside the screened band of 40° to 108° (`guided_lifts`). Inside
the band only the [absolute forearm floor](#fixed-gravity-springs) caps the
fold: lift plus 95° after the cushion margin, so the full 180° needs 85° of
lift and 60° of lift folds to 155°. Outside the band the fold stops at 139°.
The report sweeps the guided hand and forearm past the turret, springs and
pedestal at every degree of the band; they keep more than 5 mm throughout.
At 40° lift the guided hand reaches 72.6 mm below the mounting plane.
Check bench clearance before folding at low lift.
The demo uses 90° lift. These are command constraints. A tracking fault or
loss of indexing can still put the hand at risk. Add independent protection
before powering. Verify trunnion retention, cheek and saddle attachment, bracket
stiffness and the load path through the tube. The simulated cushion is a
single-coordinate spring and damper, with separate solver limits.

## Roll and actuation

The rear STS3215 (C047) drives two opposed 2 mm lines on Ø32 and Ø64 wheels.
Each line has its own groove and stopper pockets. The modeled preload is 50 N
per strand at half-wrap. The supported Ø8 jackshaft, four springs and
differential Hall reader follow [roll.md](roll.md). A short hub carries the
spring cage and output thrust collar on the 20 × 1 mm aluminum torque tube.
The structural tube stays fixed. One provisional 6804 bearing supports the
shaft at the rear and two spaced 32 mm apart support the wrist inside the
front end. The recessed nose transfers torque to the wrist seat and clears
the three screw heads. The nominal radial gap to the tube is 0.50 mm.
The nose clears the stationary bearing seat axially by only 0.10 mm.
Verify end float, retention, thermal growth and deflection before release.

**HOLD.** Verify machined bearing seats, axial retention and floating support,
three-bearing alignment, bonded hubs and saddle, local wrist bending and
shaft fatigue. The bearing masses are stationary envelopes. The wrist pair
takes bending locally through the shaft nose. Confirm race fits on thin-wall
stock, assembly order, flex routing and strain relief to the rotating reader.
The shaft measures 486.95 mm between modeled ends and weighs 78.5 g.
With G = 26 GPa it twists 0.48° at 2.4 N·m. In series with the 24 N·m/rad
pack this gives 22.16 N·m/rad. The reader senses pack deflection alone.
Newton uses the combined spring at the roll joint.

Retain 2:1 provisionally. At ±76° and 2.4 N·m the pinion retains 15.59°
of winding travel including elastic twist. Nominal slack-side tension is
8.33 N. A higher ratio consumes the remaining travel. Check anchorage,
coupling, overload protection, friction, printed groove wear and creep.
The differential reader and tension sensing remain unverified.

## Passive actuator bank

Six C047 cases sit at 60° intervals on one PETG carrier with 1.61 mm
between stations. Two 40 × 50 × 6 mm 6708 bearings start at +42.75 and
+182.05 mm. Bonded journals adapt the unpierced 38.1 mm tube to the
bores. The carrier and front extension seat the outer races. Each race
gets half the provisional bearing mass. **HOLD** journal and sleeve
fits, axial capture, extension joint, thin cup shoulder, runout and
assembly sequence around the rear drive and removable nose.

A stationary Hall reader faces a magnetic track across a nominal 1 mm
gap. An annular shear damper shares the rear rotor. Change fluid viscosity
to tune damping. Integrating Couette shear from 23 to 29 mm at 0.5 mm
gap with 27 Pa·s gives 0.0363 N·m·s/rad. The CAD reserves the two faces,
track and reader. Specify seals, fill, temperature range, encoder poles,
indexing, wiring and connectors before building. Allow ±105° of harness
travel provisionally. Verify cable twist and strain relief on the bench.

### Assembly

Each servo drives its winder directly. Insert the 24.7 mm cases radially
at 23 mm inner radius. Allow 0.2 mm per face and check two M2×35 cross
screws with locking nuts and Ø4 × 25.1 mm aluminum sleeves with 2.4 mm
bores. The sleeve ends set the spacing between posts. Check ears, plugs,
lead clearance, screw access, horn fit, printed post strength, creep
and motor heat on a physical sample.

### Downstream sensing provision

Each station has two axial M3 clearance holes 10 mm apart at 30 mm
radial offset in the forward flange. The reserved space is 52 mm along
the tube, 28 mm tangentially and 40 mm radially. The placeholders in CAD
and Newton represent mass and occupied space only. The line passes
through its own envelope to an exit fixed to the bank. See the generated
report for all six exit coordinates. The guide and internal routing are
open for either spring inductance sensing or a transverse spring and
Hall sensor. Verify fastener access and the chosen mechanism's stroke,
line deflection, hysteresis, calibration and clearances before use.

Allow 40 g for wiring and retention plus 10 g per sensor including its
guide and mounting hardware. The simulation assumes 0.1 mm/N effective
compliance per path and a 5 N minimum tension target. Force estimates
come from the model. No sensor resolution, range or feedback is assumed.
Of the 125 mm winder take-up, reserve 10 mm for compliance and sensor
motion. Each route retains its winder tangent to the rear face of the sensor
box. A second eye at x = 180.05 mm uses 30 mm radial and 5 mm tangential
offset in its station frame. The top strand turns again at the cap relief.
These are ideal points. The entry and exit guides need bend radii, support
and a friction test. The closest envelope edge leaves 2.99 mm. Peak departure
at the winder is 11.9°. Including roll, wrist winding has 23.00 mm left
and the fingers have 91.18 mm left including seating.

The winders show the root and flanges. Validate single-layer tracking
and multi-turn position control with the chosen servo firmware. The roll
drive stays single-turn. All six lines run outside the tube. Three go to
flared wrist inlets and [sliding V wheels](split-wrist.md). Three enter
short housings across the wrist. The moving spans clear the stop and bearing cup by 1.21 mm,
the tube by 1.99 mm and the guide plate by just 0.58 mm in the roll scan.
The splay barrel and its virtual transfer guide move forward together to clear
the adjacent wrist line. Resolve the actual tail guides and removable
couplings with the hand installed. The external runs need snag protection.
Newton attaches the tube to the elbow. The shaft and six-winder bank
have independent hinges. The bank has no motor. Each span runs from a
carrier exit to a wrist eye. Its change in length sets payout. Tension
times the derivative with respect to relative roll produces equal and
opposite torques. Rerun redraws the spans. CAD shows neutral routing.
The kinematic viewer assumes perfect following. Only dynamics tests lag.

### Dynamic comparison

Run `mise run split-bank` for the Newton Lox study and
`build/split/bank.plot.json`. Lock the same hardware to isolate bank
motion. Start at the joint centres with neutral tilt, no payload or
contact. Change thumb and pair commands together at −76°. The wrist uses
nominal preload with a compliance correction for payout error. Finger
pulls come from simulated winders. Allow 10 ms bank encoder delay,
0.003 N·m smoothed friction, 0.002 N·m·s/rad extra drag and 0.01 N·m/rad
wiring stiffness. All are estimates. The solver retains numerical
armature on the wrist. The free bank uses its own inertia alone.

| Trial | Locked | Passive |
|---|---:|---:|
| 10° correction, last outside ±0.5° | 150 ms | 146 ms |
| +76° to −76° in 0.9 s, peak drive during ramps | 0.97 N·m | 0.49 N·m |
| Peak tracking error during ramps | 34.5° | 31.1° |
| Peak absolute span change during ramps | 9.06 mm | 0.58 mm |
| Grip change, peak drive | 1.12 N·m | 0.018 N·m |

The bank trails by about 7.8° during ramps. The speed demand still
outruns the drive. A 2° sinusoidal sweep from 1 to 10 Hz in nine seconds
gives peak bank amplitude about 1.12 times command with oil and 5.3 times
without oil near 5 Hz. These transient ratios need a loaded frequency
sweep and measured friction, delay and damping. Keep the 2:1 drive provisional.

With the bank locked, ±76° costs up to 9.04 mm of payout and 0.376 N·m
at 10 N per line. Free pinch with modeled wrist bias reaches 1.547 N·m,
leaving 0.219 N·m continuous before gravity. Full fist reaches 2.163 N·m.
The relative-angle screen excludes a jam with wrist and bank at opposite
extremes. Provide tracking and tension fault handling before power.

## Direct drum and shoulder frame

The two fork plates rotate on the fixed upper tube ears. The −Y fork
clamps straight against a continuous Ø39.8 mm cut-sheet journal. Five
4 mm layers reach the inner sector. Two 6708s straddle the powered
drum. The fixed ears extend back to the three ties through both
bearing brackets. Put the first tie 87 mm behind the pivot. The sleeves
are Ø12 mm with spans of 17.775 and 23.65 mm. Check availability, shim
fit, crush under preload and bracket deflection. This geometry removes
the long drive spacers. Stiffness under load remains unverified.

Install the low heads inside both fork plates before closing the fork.
The provisional 0.9 mm heads have 0.525 mm clearance after axial play.
Fit the clips before sliding on the drums. The central Ø18 mm opening
and the bolt circle need a physical plier and socket trial. Confirm
M3×60 and ×25 low heads, thread length, locking, clamp load and shear.
Use stock threaded rod with outside nuts for the fork ties, bearing
brackets and cross tubes. Bearing fits and stock grooved pins remain
HOLD. Check the laser-cut seats on coupons.

The −Y motor follows the drum inward. The lift motor stays at +80 mm
cable offset to clear the spring eye. The two journal layers run in a
separate lift bearing. Two 3.175 mm profiles form the return plate.
The outer profile clears the shoulder clamp heads. The coaxial rotating
ends have 3.6 mm between them before fastening. Verify low head retention,
axial play and service sequence there. Both powered pinions use the same
one-piece RH grooved print for **fit only**. Do not tension printed
journals or rely on their creep strength. The metal pinion in the Standard
study is excluded.

| Measure | Extended plates | Tube uprights |
|---|---:|---:|
| Shaft spacing (mm) | 344 | 304 |
| Turret solids including fastener envelopes | 96 | 137 |
| Turret mass (kg) | 3.917 | 3.998 |
| Pan inertia (kg m²) | 0.04077 | 0.04342 |
| Moving mass beyond turret (kg) | 3.466 | 3.517 |
| Upper shaft flex, rigid supports (mm) | 0.678 | 0.369 |
| Upper shaft bending stress (MPa) | 97.5 | 75.5 |

Motor width remains 263.70 mm over 183.70 mm face separation. Raising the
lower shaft saves 40 mm at the rear. The lift motor still sets the lower
edge and the elbow strand passes within 2.08 mm of the upper shaft at
108° lift. Both shaft estimates distribute lift pull over the actual
±28.7 mm lanes and forearm pull at +57 mm.

### Frame fabrication study · HOLD

Inspect `build/split/shoulder.glb` after `mise run split`. Blue 30 × 20 ×
1.5 mm rectangular aluminium tubes run vertically with their outer faces
flush to the motor plates. Orange 3.175 mm flat brackets bridge the joint
with two rows of M4 studs 76 mm apart. The lift and elbow plates now fit
122 × 256 and 122 × 127 mm blanks, down from 189 × 371 and 189 × 368.
The three 2 mm pulley ribs remain, shortened from 368 to 328 mm.

| Affected sheet profiles | Old nest cm² | New nest cm² | Old cut m | New cut m |
|---|---:|---:|---:|---:|
| 4.763 mm motor plates | 1210 | 489 | 2.599 | 1.755 |
| 3.175 mm brackets | — | 159 | — | 0.626 |
| 2 mm ribs | 1077 | 982 | 2.934 | 2.694 |
| Total | 2287 | 1630 | 5.533 | 5.075 |

Estimates from installed outlines including holes in cut travel. Nest each
gauge separately on a 1 mm grid with 1.8 mm profile padding. Place each
successive outline at the smallest combined rectangular area over quarter
turns and translations, lift side first. No allowances for lead-ins, sheet
sizes or minimum charges. The 29% sheet and 8% cut reductions have to pay
for the extra gauge, sawing, drilling, sleeves, studs and assembly.

`HOLD_upright_drill.dxf` shows the 328 mm broad face from the rear bottom
corner, +X forward. The upper and lower M6 holes take Ø10 mm sleeves in
Ø10.1 mm bores through both walls. Bracket studs take Ø8 mm sleeves in
Ø8.1 mm bores. Check corner radii, drill alignment, the 4.95 mm minimum
edge ligament, actual sleeve length against tube width and seating under
preload. The Ø14 mm cross tubes seat between the inner faces, 153.3 mm
apart. Assemble ribs, return pulleys and anchor lugs before closing the
second upright. Support the arm and restrain and unload all springs before
removing pins. Verify tool access, pulley spacers and pin retention.

The lower eyes sit 134 mm below lift and the returns 156 mm above.
The fitted McMaster lines give nominal eye spacing
of 155.5–250.6 mm on lift and 156.4–240.6 mm on the forearm. The coils
clear the new side hardware by at least 5 mm. The fixed cable planes give
a 22.27 mm axial clearance bound to the nearest side stud. Lift hooks
have 29.4 mm to the return pitch circle at maximum extension.

The upper shaft screen applies 290 N per lift lane and 264 N at the
forearm, 843 N combined, with no credit for the steel stud. Separately,
applying the larger support reaction (468 N) transversely to a gross
upright fixed at its top bolt row predicts 0.347 mm tip flex and 57 MPa.
Sweeping that reaction through in-plane directions gives a 1.37 kN per
bolt bound and 108 MPa bracket bearing. These isolated cases exclude lower anchor and front
guide reactions, joint compliance, local wall bending, shock and fatigue.
Verify the coupled frame, stud shear, slip, retention and loaded cord
clearances before fabrication. The static clearances assume rigid parts.

## Fixed gravity springs

![Holding torque over lift and fold](split-holding.svg)

Regenerate with `uv run python -m robot.arm.split.holding`. The grid includes
whole degrees and both modeled travel limits. Grey excludes
lift minus fold below −98°. This is a gravity study with a straight wrist,
closed pinch and other joints locked. The deep fold guide, contact, friction,
stops and collision checks are excluded. Dashed lines give distance from
the shoulder axis to the pinch. The 250 g load is a point at that pinch.

An open pair of opposed 2 mm cords runs on equal Ø64 mm pitch wheels
at +43 mm, independent of forearm roll. Each run has its own axial
channel and stopper pocket at each end. Set half a turn of wrap at
mid-fold. The shortest wrap at either modeled limit is 88.625°.
The driver turns with the +Y fork. The free shoulder follower turns by
the same −fold relative to the upper tube. The spring eye tracks lift
minus fold with a 44.5° advance. The front sheaves sit on ribs between the
motor plates, one rib per line. Two lift lines pull extended tabs on both
straps, so the pair of 5667N15 coils acts as one spring of twice the rate
with each line carrying one coil’s load. The elbow
cable pulls the follower flange.

For lift assistance A and forearm assistance B, the joint torques applied
are (A+B, −B). Expressed in positive-elevation drive coordinates the
assistance is (A+B/2, B). The total is the sum of absolute residual drive
torques at the outputs. It measures holding effort, not electrical power.
At 2:1 reduction ideal motor shaft torques are half these output values.

| Axis | McMaster spring | Rate N/m | Post mm | Eye radius mm | Working line mm | Group pull N |
|---|---|---:|---:|---:|---:|---:|
| Lift | 2 × 5667N15, one per strap | 2977.2 | 81 | 56.8 | 318.3 | 42.3–325.3 |
| Forearm | 5667N15 | 1488.6 | 80 | 45 | 328.8 | 22.5–147.8 |

The fit uses the mounted three-finger assembly’s first moments. The lift
and forearm gravity curves separate in absolute coordinates, and a pinch
payload adds a term of the same shape to each, so each line is fitted to
the `bias` load in `[split.counterweight]`, 250 g at the pinch. This shares
the holding effort between empty and 500 g. `mise run split-springs` reports
the best working line for the installed geometry and screens nearby eye
radii, guide heights and phases. The tests reject installed lines that
drift from that fit.
The [McMaster replacement](balance.md) has the same OD and free length
but higher stiffness. No working line at the original 58 mm lift eye
keeps both preload and the load limit under the assumed tolerances.
The previous 57 mm eye and 78 mm post left only 0.059 N per lift coil at the
stiff corner. Moving the eye to 56.8 mm and the post to 81 mm preserves
the 1 N per coil fitting reserve and clears the journal plate. The rating
limits how far we can shorten the line. Peak lift error is 1.347 N·m at
250 g and 0.891 N·m empty. The 45 mm forearm eye and 44.5° phase retain
the −98° floor and give 1.301 N·m peak forearm error at 250 g.

| Peak output N·m | Lift | Elbow | Total at one pose |
|---|---:|---:|---:|
| Empty | 1.73 | 1.78 | 3.51 |
| 250 g | 2.00 | 1.30 | 3.29 |
| 500 g | 3.16 | 2.45 | 5.61 |

At up to 0.60 m reach with 250 g the median total is 1.67 N·m and the
maximum is 2.53 N·m, weighting angle pairs equally. Empty they are 2.03
and 3.17 N·m.

**HOLD.** With the previous ±10% rate and ±3.05 mm free-length screening
assumptions, nominal initial tension gives 364.51 N against 366.62 N for
the lift pair and 165.96 N against 183.31 N for the forearm at the short,
stiff corner. Only 1.055 N remains per lift coil. At the long corner the
minimum extensions are 0.088 mm and 0.976 mm. These margins cannot cover
unknown initial tension, hook fit or assembly variation.
Measure all three springs and trim the lines before testing. The
spring cable from the follower eye to the front sheave sets the **absolute
forearm floor** (`crank_min`, lift minus fold): it keeps 1.5 mm (`cable_gap`)
to the sweep of the lift journal spacers down to −98° and would touch them
at −101.2°. The retired rod eyes played no part. The floor follows the eye
phase one degree per degree, so folding deeper at low lift means relocating
the eye or the sheave and refitting the spring. The tube clears the lift rib
by 1.65 mm, the lift lines clear the journal plate by 1.27 mm and the upper
reference cord clears the elbow rib by 3 mm. At 85 N preload the stronger
forearm assistance gives 19–151 N in the two reference runs, so the slack
side needs watching. Check line stretch, adjustability, pocket retention
and creep.
The shoulder follower inertia rides on the upper arm in Newton. Wrap
mass is distributed along the straight runs. The CAD eye is at zero fold.
The inspection poses and live spring line use the ideal 1:1 angle.

Including the new loop preload, the aligned static load estimates are
1.29 kN at the elbow and 1.53 kN at lift with 1 kg. The prior 0.62
and 1.24 kN estimates omitted the passive drive pull and second spring.
These are different load cases. Confirm actual bearing load sharing.

## Limits of the checks

The comparison uses the same closed pinch, locked axes and point payload
in both arms. It omits reflected inertia, cable elasticity and active lift
assistance. The actuator allowance is 100 g here and 150 g on Standard.
The extended comparison uses 18° lift and fold. The GLB instead shows
zero lift and fold to make both links easy to inspect.

The 612.1 g bank has 0.001137 kg m² of independent roll inertia.
Its inertia still loads the tendons during acceleration. The rotating
carrier and rim use mesh tensors. Both versions below use the internal
shaft and closed pinch. The passive revision also includes the new
uprights, McMaster springs and rigid camera assemblies. The portable revision
has 854 bodies with lines. See [camera inertia](vision.md#inertia-at-horizontal-extension)
for the isolated change at zero lift and fold.

| Measure | Locked predecessor | Passive |
|---|---:|---:|
| CAD bodies excluding tendons | 612 | 717 |
| Mass beyond turret (kg) | 3.417 | 3.517 |
| Shaft roll inertia (kg m²) | 0.000285 | 0.000668 |
| Elbow inertia (kg m²) | 0.091786 | 0.103354 |
| Lift inertia (kg m²) | 0.752526 | 0.814890 |

The swept bank clears the elbow drum by at least 5.93 mm. The straight cord
screen encloses each bank part and sensor allowance in a full-roll cylinder.
It samples the fold and both ends of helix travel and subtracts half the
spacing between cord samples. The remaining 0.445 mm is too small to
establish clearance under sag, flex or tolerance.

With both links horizontal and zero roll, the fixed springs and 15 N·m
continuous drive limits give 2.31 kg at lift and 2.89 kg at the elbow.
The straight wrist limits the static point load to 2.18 kg in that pose.
The lowest sampled wrist limit is 0.582 kg at −80° pitch, zero deviation
and −76° roll for wrist tension alone. Including gravity and tendon
reaction at prescribed relative angles −8°, 0° and +8° leaves that minimum
unchanged. With the bank locked, the minimum drops to 0.353 kg at
the same pose. All 7,683 locked samples pass at 250 g and 1,316 fail at 1 kg.
This assumes a free pinch and adjustable preload. Pad seating, grip
contact, slip, friction at the new guides and acceleration are excluded.

The wrist load check combines every sampled tilt with every sampled roll
at horizontal extension. It solves for a common line preload that keeps
all three lines above the minimum tension and within continuous motor limits after friction.
A 1 kg point load exceeds this envelope at some extreme wrist and roll
combinations. Neither the straight-arm hold nor the impact case establishes
a payload rating. The lift drive calculation includes half the signed elbow
joint torque and subtracts lift plus half the forearm assistance.

The report samples the indexed approach at 1° intervals, roll separately
at 2° intervals for the spans and 4° for loads, adjacent fixed servo and sensor spaces,
and 197 pitch/deviation combinations. It checks selected mesh pairs at nominal dimensions.
Mating seats, intended wraps, flexing leads and the full Cartesian product
of joint angles are outside that check.
The housing curves are kinematic estimates. Measure friction, sag, wear,
actual guide clearance and available tension through reversals. The finger
release estimate uses the reverse capstan friction factor. Pinch and
[full fist](fingers.md) use forward friction at their respective free
strokes. Neither includes object contact or pad seating force. Full fist
exceeds the pair motor's continuous rating by 38 N of line pull. Keep powered closure on hold. The fold guide returns the hand
to pinch and the simulator requires full splay for any curl past pinch.

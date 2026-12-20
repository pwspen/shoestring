# Split elbow and external tendons

**HOLD fabrication, purchasing and powered use.** This prototype
retains the 2:1 powered ratios, 530 mm upper tube, 523 mm elbow-to-wrist station,
three-finger hand and shared lift and elbow drives. Set the trial dimensions in
`[split]` in `src/robot/arm/arm.toml`. Standard remains the comparison arm.

The split elbow is the default for `uv run main sim` and `uv run main cad`.
Use `ROBOT_SPLIT=0 uv run main sim` or `ROBOT_SPLIT=0 uv run main cad` for
Standard. The benchmark and standalone studies keep their reference designs.

CAD writes the following files under `build/` or beside a custom script path.
Use `--no-build` to skip SolidCraft. The dedicated `mise run split` task writes
the same inspection files under `build/split/` without invoking SolidCraft.

- Open `extended.glb` and `folded.glb` in a glTF viewer. The meshes use metres.
  Gold lines are bare cord. Violet arcs are the constant-length finger housings.
- Inspect `bank.glb` on a cropped tube and `carriage.glb` with the plates
  and tube hidden. Orange marks the keepers and cyan marks the square rails.
- Run `assembly.json` as a SolidCraft batch in a fresh design for editable joints
  and colours. The cables show the neutral pose. `arm.json` adds materials,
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

## Pivot and stops

Two 18 mm trunnions replace the continuous axle in the opposed ears. The
bearing plates hold the roll axis 93.5 mm above the pivot. The flat bank-facing
edge of each fork ear lies on the common perpendicular between the two
axes (x = 0). Both cheeks carry the six-hole drum pattern. The roll ties
sit at −64.6 and −6.6 mm and the tube starts at −108.6 mm. The 6.6 mm
edge land shifts the roll assembly 37.6 mm aft. Move just the servo bank
40 mm back toward the wrist to clear the powered wheel, putting the
spindles at +87.4 mm at mid stroke and the rear plate 42.75 mm from the fork.
Roll drive centres are 53.5 mm apart. The two elbow drum outlets
are staggered ±28° about 89.625° in the local XZ plane with the service
windows below. Check loaded payout, sector phasing, termination clearances,
guide lips and the tensioner lock through both extremes before fitting any line.

Command 0–180°. The ideal mechanical limits are −1.75° and 181°. The open
crossbar meets a saddle 130 mm from the pivot, behind the roll winch.
At nominal adjustment the roll floor clears the upper tube by 1.24 mm at
bottom-out. Shifting the drive down the full 1 mm of slot travel leaves
only 0.24 mm. The open pad clears the crossbar by 0.56 mm at 0°.
Verify both gaps at the tension slot limits and under load. Check the
longer crossbar supports for bending before relying on the stop.
The collar near the wrist straddles the lower cable and lands against
the shoulder-side saddle at 380 mm. Two backing rails limit compression
on each pad. The faces are
parallel at bottom-out. The 6 mm elastomer has an assumed 3 mm working
stroke. The pressure calculation assumes uniform contact. Edge loading,
impact peaks and material behaviour need measurement.

The closed stop requires indexed roll. The guide blends roll, deviation and
finger opening to zero and pitch to +50° from 139° to 160° of flexion, at
any lift inside the screened band of 40° to 108° (`guided_lifts`). Inside
the band only the [absolute forearm floor](#fixed-gravity-springs) caps the
fold: lift plus 95° after the cushion margin, so the full 180° needs 85° of
lift and 60° of lift folds to 155°. Outside the band the fold stops at 139°.
The report sweeps the guided hand and forearm past the turret, springs and
pedestal at every degree of the band; they keep more than 5 mm throughout.
Below 58° of lift the hand passes under the mounting plane, as it already
does at shallower folds, so establish bench clearance before folding there.
The demo uses 90° lift. These are command constraints. A tracking fault or
loss of roll indexing can miss the pad. Add independent protection before
powering. Verify trunnion retention, cheek and saddle attachment, bracket
stiffness and the load path through the tube. The simulated cushion is a
single-coordinate spring and damper, with separate solver limits.

## Roll and actuation

The STS3215 (C047) drives two opposed 2 mm lines on Ø32 and Ø64 printed wheels.
Each line has its own groove and stopper pockets. Assemble at half-wrap
and 50 N tension per line. CAD shows the free spans. The model retains
the supported Ø8 jackshaft, spring pack and differential reader from
[roll.md](roll.md). The simulated output is capped at 2.4 Nm to preserve
slack-side tension and wrap. The mechanical spring travel exceeds the
allowed winding range. A stalled servo or external overload can unload
or overrun a channel. Check stopper strength, shaft keying, coupling,
bearing reactions, friction, printed groove wear and creep under preload.

## Tube-guided hand servos

The six C047 cases share one axial station at 60° intervals. Allowing
0.5 mm between corners, the 24.7 mm wide cases need an inner radius of
21.9 mm. They would overlap if seated directly on the 19.05 mm radius tube.
Turning the shafts tangentially puts 35 mm around the circumference and
requires a 30.8 mm inner radius, or 43.2 mm to the case centre. Keeping
radial shafts gives a 40.5 mm centre radius with 3.95 mm under each case
for the sliding shoe and clearances.

Fit each servo radially between the end fences and side beams before
assembling the ring. Two M2×35 cross screws with locking nuts hold Ø4 mm
aluminium sleeves above each case. Each sleeve has a 2.4 mm bore and
25.1 mm length. The screws clamp against the sleeves. Allow 0.2 mm per
face at the case. Verify the actual ears, plug, moving lead, horn and
fastener access on a C047 sample. Test screw bending, printed ear strength
and retention under shock before relying on the restraints.

The two curved lands ride on the tube. A 4 mm square aluminium rail
through each carriage sets its angle. Allow 0.15 mm per face for sliding.
Seat the rails in the 3 mm deep blind sockets in the rear webbed plate,
slide on the captured servos, then fit the springs and front plate.
Each plate has a provisional Ø2 mm pin through the tube. Check pin
retention, tube weakening, socket wear, print tolerances and binding.

At the estimated 10 N/mm rate the 0.5 mm preload gives 5 N at the rear
stop and 105 N when the guide nose bottoms after 10 mm. Check solid
height. At 98.1 N the offset line pull can load **each** end of the
65.3 mm guide by about 46 N. With an assumed friction coefficient of
0.15 that could add 13.8 N of drag, enough to mask low tensions. This
estimate assumes axial pull and full guide span. Calibrate Hall output
against a load cell in both directions under side load. The ideal spring
model and wrist tension limits exclude slide drag.

The winders show the root and flanges. Validate single-layer tracking
and multi-turn position control with the chosen servo firmware. The roll
drive stays single-turn. All six lines run outside the tube. Three go to
flared wrist inlets and [sliding V wheels](split-wrist.md). Three enter
short housings across the wrist. The
splay barrel and its virtual transfer guide move forward together to clear
the adjacent wrist line. Resolve the actual tail guides and removable
couplings with the hand installed. The external runs need snag protection.
Newton carries the slides at mid travel and reports ideal spring displacement
from estimated line force. The wrist still uses equivalent joint drives.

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

| Measure | Previous Split | Direct drums, twin lift springs |
|---|---:|---:|
| Overall width at motors (mm) | 282.35 | 263.70 |
| Motor face separation (mm) | 202.35 | 183.70 |
| Elbow cable offset (mm) | 80 | 61.35 |
| Shoulder return discs | 6 | 2 |
| Independent tube clamp rails | 2 | 0 |
| Elbow drive spacers | 6 × 26.65 mm | 0 |
| Turret solids | 88 | 96 |
| Turret mass (kg) | 4.077 | 4.172 |
| Pan inertia (kg m²) | 0.04562 | 0.04490 |
| Moving mass beyond turret (kg) | 3.395 | 3.479 |

Counts include new fastener envelopes. Much of the turret saving comes
from using polymer for fit checks. Both side plates extend to two Ø14 mm
cross tubes. The upper tube carries both return pulleys and the lower
carries both spring anchors. Two ribs support the front pulley pins.

Fit the ribs, anchor lugs and return pulleys before closing the second
side plate. The rear stays open for access to both lower pins without
reaching under the old deck. Support the arm and fully unload and restrain
the springs before removing pins. Return pulley service requires freeing
a shaft end. Verify tool access and the spring hook fit on a mock-up.

Moving the spring axes forward 36 mm and lowering the anchors to 174 mm
below lift shortens the required lines. Nominal eye spacing runs from
189.2 to 286.1 mm on each lift coil and 163.3 to 249.6 mm on the forearm.
At full stretch the lift hooks have 38 mm to the return pitch circle. The
upper tube carries peak return loads of 344 N at each lift lane and 263 N
at the forearm lane, 952 N in all. Treated as a simply supported Ø14 mm
aluminium tube over its M6 stud, with no credit for the stud, it deflects
an estimated 0.86 mm at 145 MPa. Verify tube deflection, end nuts,
axial spacers, pin retention, lug and plate fatigue before fabrication,
and consider a steel tube or a third support.

## Fixed gravity springs

![Holding torque over lift and fold](split-holding.svg)

Regenerate with `uv run python -m robot.arm.split.holding`. The grid includes
whole degrees and both padded travel limits. Grey excludes
lift minus fold below −98°. This is a gravity study with a straight wrist,
closed pinch and other joints locked. The deep fold guide, contact, friction,
stops and collision checks are excluded. Dashed lines give distance from
the shoulder axis to the pinch. The 250 g load is a point at that pinch.

An open pair of opposed 2 mm cords runs on equal Ø64 mm pitch wheels
at +43 mm, independent of forearm roll. Each run has its own axial
channel and stopper pocket at each end. Set half a turn of wrap at
mid-fold. The shortest wrap at either padded limit is 88.625°.
The driver turns with the +Y fork. The free shoulder follower turns by
the same −fold relative to the upper tube. The spring eye tracks lift
minus fold with a 44° advance. The front sheaves sit on ribs between the
motor plates, one rib per line. Two lift lines pull extended tabs on both
straps, so the pair of LE125 coils acts as one spring of twice the rate
with every line, sheave and eye inside its single-coil rating. The elbow
cable pulls the follower flange.

For lift assistance A and forearm assistance B, the joint torques applied
are (A+B, −B). Expressed in positive-elevation drive coordinates the
assistance is (A+B/2, B). The total is the sum of absolute residual drive
torques at the outputs. It measures holding effort, not electrical power.
At 2:1 reduction ideal motor shaft torques are half these output values.

| Axis | Lee spring | Rate N/m | Post mm | Eye radius mm | Working line mm | Pull N |
|---|---|---:|---:|---:|---:|---:|
| Lift | 2 × LE125JK09M, one per strap | 3118 | 85 | 58 | 331.4 | 84.7–386.7 |
| Forearm | LE093G11M | 1349 | 80 | 46 | 367.3 | 30.3–146.7 |

The fit uses the mounted three-finger assembly’s first moments. The lift
and forearm gravity curves separate in absolute coordinates, and a pinch
payload adds a term of the same shape to each, so each line is fitted to
the `bias` load in `[split.counterweight]`, 250 g at the pinch. The empty
arm and 500 g then share the residual. `mise run split-springs` reports
the best working line for the installed geometry and screens nearby eye
radii, guide heights and phases; the tests reject installed lines that
drift from that fit. One LE125 ran out of load at a 75 mm eye, so a second
coil on the −y strap doubles the lift group. A 55 mm eye grazes the
journal plate; 58 mm clears it by 2.1 mm. The forearm line must stay
1.5 mm off the lift spacer sweep, which forces the eye phase to 44° and
limits that group to about 1.5 N·m at its bias load whichever stock
spring is fitted. Keep wrap, preload at the long free-length corner,
stroke, clearance to the return and the short, stiff pull limit.
The assembly report checks the final installed masses and the coupled drives.

| Peak output N·m | Lift | Elbow | Total at one pose |
|---|---:|---:|---:|
| Previous split, empty, 130 mm fixed lift only | 4.25 | 2.40 | 6.65 |
| Deck pair, empty | 1.80 | 0.97 | 2.42 |
| Deck pair, 250 g | 3.66 | 2.16 | 5.82 |
| Shoulder frame, empty | 1.81 | 0.97 | 2.43 |
| Shoulder frame, 250 g | 3.67 | 2.16 | 5.83 |
| Direct drums, single LE125 fitted empty, empty | 2.39 | 0.96 | 3.26 |
| Direct drums, single LE125 fitted empty, 250 g | 4.35 | 2.41 | 6.77 |
| Twin lift springs fitted at 250 g, empty | 2.31 | 1.91 | 4.22 |
| Twin lift springs fitted at 250 g, 250 g | 0.98 | 1.48 | 2.46 |
| Twin lift springs fitted at 250 g, 500 g | 2.66 | 2.84 | 5.49 |

At up to 0.60 m reach with 250 g the median total is 1.61 N·m and the
maximum is 2.17 N·m, weighting angle pairs equally; empty they are 2.78
and 3.34 N·m. The bias trades about 1 N·m of empty holding effort for
4 to 5 N·m less at every load from 250 g to 1 kg.

**HOLD.** At the short, stiff corner with nominal initial tension the lift
pair reaches 428.5 N of 530.2 N allowed and the forearm spring 164.3 N of
177.9 N. Measure all three springs and trim the lines before testing. The
spring cable from the follower eye to the front sheave sets the **absolute
forearm floor** (`crank_min`, lift minus fold): it keeps 1.5 mm (`cable_gap`)
to the sweep of the lift journal spacers down to −98° and would touch them
at −101.2°. The retired rod eyes played no part. The floor follows the eye
phase one degree per degree, so folding deeper at low lift means relocating
the eye or the sheave and refitting the spring. The tube clears the lift rib
by 1.65 mm, the lift lines clear the journal plate by 2.1 mm and the upper
reference cord clears the elbow rib by 3 mm. At 85 N preload the stronger
forearm assistance gives 17–153 N in the two reference runs, so the slack
side needs watching. Check line stretch, adjustability, pocket retention
and creep.
The shoulder follower inertia rides on the upper arm in Newton. Wrap
mass is distributed along the straight runs. The CAD eye is at zero fold.
The inspection poses and live spring line use the ideal 1:1 angle.

Including the new loop preload, the aligned static load estimates are
1.29 kN at the elbow and 1.39 kN at lift with 1 kg. The prior 0.62
and 1.24 kN estimates omitted the passive drive pull and second spring.
These are different load cases. Confirm actual bearing load sharing.

## Limits of the checks

The comparison uses the same closed pinch, locked axes and point payload
in both arms. It omits reflected inertia, cable elasticity and active lift
assistance. The actuator allowance is 100 g here and 150 g on Standard.
The extended comparison uses 18° lift and fold. The GLB instead shows
zero lift and fold to make both links easy to inspect.

The bank weighs 666.4 g including the allowance. At 18° lift and fold
the estimated locked-axis inertias in kg m² change as follows. Carriages
are at mid stroke. Component inertia uses bounding boxes and annuli.

| Axis | Previous Split | Direct drums |
|---|---:|---:|
| Roll | 0.001627 | 0.001627 |
| Elbow | 0.118903 | 0.122315 |
| Lift | 1.076680 | 1.137998 |

The roll sweep gives 3.28 mm between bank and drum. The straight cord
screen encloses each slide part in a full-roll cylinder spanning both
stroke limits. It samples the fold and both ends of helix travel and
subtracts half the spacing between cord samples. The remaining 0.33 mm
is too small to establish clearance under sag, flex or tolerance.

The wrist load check combines every sampled tilt with every sampled roll
at horizontal extension. It solves for a common line preload that keeps
all three lines within the sensor and continuous motor limits after friction.
A 1 kg point load exceeds this envelope at some extreme wrist and roll
combinations. Neither the straight-arm hold nor the impact case establishes
a payload rating. The lift drive calculation includes half the signed elbow
joint torque and subtracts lift plus half the forearm assistance.

The report samples the indexed approach at 1° intervals, roll separately
at 4° intervals, adjacent slides at equal and opposite stroke limits,
and 197 pitch/deviation combinations. It checks selected mesh pairs at nominal dimensions.
Mating seats, intended wraps, flexing leads and the full Cartesian product
of joint angles and independent carriage states are outside that check.
The housing curves are kinematic estimates. Measure friction, sag, wear,
actual guide clearance and available tension through reversals. The finger
release estimate uses the reverse capstan friction factor. Pinch and
[full fist](fingers.md) use forward friction at their respective free
strokes. Neither includes object contact or pad seating force. Full fist
exceeds both the pair motor's continuous rating and the slide sensing
range. Keep powered closure on hold. The fold guide returns the hand
to pinch and the simulator requires full splay for any curl past pinch.

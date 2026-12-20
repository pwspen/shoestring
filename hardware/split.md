# Split elbow and external tendons

**HOLD fabrication, purchasing and powered use.** This prototype
retains the Standard frame, 530 mm upper tube, 523 mm elbow-to-wrist station,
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
  material library. The shared pinion master is `pinion.json`.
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
axes (x = 0). It blends around the bearing and, on the driven side, the
six drum bolts. The opposite relief clears the first upper-arm clamp screw.

The 6.6 mm land beyond the wrist-side ties sets the axial position of
the entire roll assembly. The reference stations in `[split]` and
`[compact]` move 37.6 mm aft together. This puts the ties at −64.6 and
−6.6 mm, the rear of the tube at −108.6 mm and the six hand spindles at
+47.4 mm at mid stroke. The rear bank plate clears the fork by 2.75 mm.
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
finger opening to zero and pitch to +50° from 139° to 160° of flexion.
The demo uses 90° lift. This is a command constraint. A tracking fault or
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

## Limits of the checks

The comparison uses the same closed pinch, locked axes and point payload
in both arms. It omits reflected inertia, cable elasticity and active lift
assistance. The actuator allowance is 100 g here and 150 g on Standard.
The extended comparison uses 18° lift and fold. The GLB instead shows
zero lift and fold to make both links easy to inspect.

Compared with the previous split prototype (`c2343e4`) at that same
18° pose, the bank drops from 676.5 to 666.4 g including the allowance.
Mass beyond the turret falls from 3.274 to 3.234 kg. Estimated locked-axis
inertias in kg m² change as follows. Carriages are at mid stroke. The model
uses approximate bounding boxes for the slides and annuli for the plates.

| Axis | Previous split | Tube-guided split |
|---|---:|---:|
| Roll | 0.001730 | 0.001594 |
| Elbow | 0.119793 | 0.114026 |
| Elbow with 1 kg | 0.565014 | 0.557989 |
| Lift | 1.131101 | 1.045103 |

Empty elbow gravity torque drops from 2.464 to 1.797 Nm. The lift drive
hold estimate including assistance drops from 4.308 to 3.823 Nm.

The wrist load check combines every sampled tilt with every sampled roll
at horizontal extension. It solves for a common line preload that keeps
all three lines within the sensor and continuous motor limits after friction.
A 1 kg point load exceeds this envelope at some extreme wrist and roll
combinations. Neither the straight-arm hold nor the impact case establishes
a payload rating. The lift drive calculation includes half the signed elbow
joint torque and subtracts the fixed-post lift spring assistance.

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

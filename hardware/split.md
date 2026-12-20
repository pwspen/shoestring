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
bearing plates hold the roll axis 100 mm above the pivot. The rotating bank
starts on the wrist side, leaving the roll drive aft. The two drum outlets
are staggered ±28° about 88.5° in the local XZ plane with the service windows
below. Check loaded payout, sector phasing, termination clearances, guide
lips and the tensioner lock through both extremes before fitting any line.

Command 0–180°. The ideal mechanical limits are −4° and 181°. The open
crossbar meets a saddle 87 mm from the pivot. The collar near the wrist
straddles the lower cable and lands against the shoulder-side saddle at
380 mm. Two backing rails limit compression on each pad. The faces are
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

Six radial-shaft servos travel on paired axial rails. One spring carries
the line force directly. At the estimated 10 N/mm rate the 0.5 mm preload
gives 5 N at the first stop and 105 N after 10 mm. Calibrate each Hall
strip and magnet on loading and unloading. Check spring solid height,
guide binding, retention, rail sockets, servo restraints and harness travel.
These interfaces still include unfastened envelopes. The winders show
the root and flanges. Validate single-layer tracking and multi-turn position
control with the chosen servo firmware. The roll drive stays single-turn.

The lines leave the tube bore free. Three go to flared wrist inlets and
transverse sleeves. Three enter short housings across the wrist. The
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

The wrist load check combines every sampled tilt with every sampled roll
at horizontal extension. It solves for a common line preload that keeps
all three lines within the sensor and continuous motor limits after friction.
A 1 kg point load exceeds this envelope at some extreme wrist and roll
combinations. Neither the straight-arm hold nor the impact case establishes
a payload rating. The lift drive calculation includes half the signed elbow
joint torque and subtracts the fixed-post lift spring assistance.

The report samples the indexed approach at 1° intervals, roll separately
at 4° intervals, adjacent slides at both ends, and 197 pitch/deviation
combinations. It checks selected mesh pairs at nominal dimensions.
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

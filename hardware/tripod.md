# Three-line wrist and sensed hand

**Fit study. Hold fabrication.** Run `mise run wrist` to screen the
[standard six-channel arm](bank.md#six-line-wrist-and-hand). In
`build/wrist/`, run `neutral.json` in an empty SolidCraft document
for a static inspection with the six paths. The two GLBs show neutral
and 45° diagonal tilt with individually selectable solids. Purple marks
the housings and gold the wrist lines in those views. The inspection
script uses material colours. Use the mass report for weight estimates.

`uv run main cad` generates the articulated `build/tripod.json`. This
includes the rigid seats and assigns half the housing mass to each end.
Flexible paths are drawn separately in [Rerun](../src/robot/robots/leader.md)
so the housing does not behave like a rigid link. The two-finger purchase
list, reference inertia benchmark and fold study remain separate.

## Why three short shafts

The index and middle fingers are coaxial. The thumb opposes them on a
parallel axis 32 mm away. Each finger turns a short 8 mm OD, 5 mm ID
carbon shaft in two polymer-lined carbon cheeks. The two outer cheeks
support just one shaft each. The inner pair also supports the thumb.
Index and middle magnets face outward. The thumb reader occupies the
unused side of the upper inner cheek. No wires run onto moving fingers.

| Candidate | Estimated hand | Tip opening at 50° |
|---|---:|---:|
| Three short rotors | 63.85 g | 149.32 mm |
| Fixed axle for index and middle, separate thumb | 64.74 g | 149.32 mm |
| One fixed axle for all three | 59.30 g | 137.89 mm |

The alternatives are optimistic mass budgets. Keep the same finger,
seat and electronics allowances. Substitute a full-width carbon axle,
individual plain sleeves and annular magnets with independent radial
readheads. The centre rotor has no exposed shaft end. Allow no extra
space or mass for fitting those heads. A single spinning shaft keyed to
all three fingers would couple their angles.

With the contact edges meeting at zero, the 90 mm fingers open by
2 × (90 sin θ + 16 (1 − cos θ)) mm. A shared axis removes the second
term even assuming the roots can be reshaped to preserve closed contact.
That costs 11.43 mm at full opening. The paired alternative pays for
the unused span past the thumb and larger magnets. Its 0.89 g difference
is within estimate uncertainty. The short rotors also allow the same
end reader on every joint.

## What moves

| Assembly | Mass (g) | Lift inertia (kg m²) | Elbow inertia (kg m²) |
|---|---:|---:|---:|
| Previous hand | 143.04 | 0.175310 | 0.048264 |
| Sensed hand | 63.85 | 0.078265 | 0.021562 |
| Previous hand plus wrist | 201.02 | 0.238896 | 0.064027 |
| Sensed hand plus wrist | 113.82 | 0.132999 | 0.035117 |

Values are contributions with the arm straight, zero roll, fingers at
zero and no payload. Use the same parallel-axis calculation for the old
geometry (09d744a) and new, with sheet centroids and box inertia estimates.
Hand includes everything that tilts with the palm. Wrist adds the cross,
pins, pitch bearings, forearm-side guide, seats and reader. Exclude the
unchanged metal yoke and tube. The largest savings come from the
1.5 mm carbon plates and relieved cheeks replacing thick PETG and the
short tubes replacing two full-width aluminium pins.

Each joint has an MT6701 package envelope facing a 6 × 2 mm diametric
magnet across a nominal 1.5 mm gap. The pitch pin turns with the cross
under a round reader bridging the 625 bearing on the forearm. The yaw
magnet turns with the perpendicular stub relative to the board on the
palm lug. A palm MCU reads yaw and three digits. Reserve power and CAN
across the wrist. Mass allowances include populated boards, wiring,
spring returns and terminations. The 5 g per finger remains a target.
Verify shaft retention, adhesive lands, load capacity, radial runout,
stray fields and sensor gaps. Electronics are packaging estimates.

## Tilt, routing and limits

The belt rolls the entire forearm. The intersecting hinges then apply
pitch and local deviation. Commands preserve pointing azimuth at the
cone boundary, with cos(tilt) = cos(pitch) cos(deviation). Independent
hinge stops in CAD and Newton bound each axis. The combined limit is in
software. Dynamic overshoot remains possible.

Wrist guides are 29 mm behind the cross and anchors 31 mm ahead, both
on a 49 mm radius. Three interleaved 125 mm housing sections bow outward
between swivelling rim seats. Each circular arc has fixed length and
lies in the plane of the chord and projected mean radial direction.
The housing is 3 mm OD with an assumed 22 mm minimum bend. The model
covers the free spans. Socket bodies reserve space for articulating
ends. The entrance bends, bare cable runs to the bank and finger drums,
retainers and power loom still need detailing. Check exposed loops for
snagging, table contact and deep folds.

The study samples every 5° of tilt through 60°, every 5° in azimuth,
every degree around the command boundary and a ring 1° beyond it.
It checks cable meshes against one another and nearby parts, excludes
their own seats and sweeps the fingers in 10° steps. Nominal minimum
clearance is 0.5 mm. This is a local sample screen without tolerances.

| Tilt | Rigid gap | Cable gap | Tightest bend | Available torque |
|---|---:|---:|---:|---:|
| 40° | 1.99 mm | 0.85 mm | 24.68 mm | 0.58 Nm |
| 45° | 0.51 mm | 0.58 mm | 23.68 mm | 0.47 Nm |
| 46° | 0.22 mm | 0.52 mm | 23.49 mm | 0.45 Nm |
| 60° | Contact | Contact | 20.91 mm | Infeasible |

The yoke and palm lug set the first rigid limit. At 60° some directions
also require negative tension. Keep commands inside 45° pending tests.
The 45° margin above the clearance criterion is small.

At 24 N mean wrist tension, invert the line-length Jacobian with a
fixed tension sum. Each row's force gain bounds tension changes over a
0.25 Nm disk of joint torques. Available torque is the smallest disk
radius reaching a sensing or continuous drive limit across poses.
At 45° at least 34.67 mm of the assumed ±75 mm travel remains including
spring motion. A two-leg idler takes up 4 ΔT / k at the drum.

For a 9 N equivalent finger return, scale upstream tension by exp(±μL/R)
during closing and opening, with μ = 0.08 assumed. Measure both directions
under load. Direct angle sensing cannot remove stiction, detect fingertip
force or validate sheath stiffness. Test those effects and the extra wrist
torque from bending the housings before choosing a payload.

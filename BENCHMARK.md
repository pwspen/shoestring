# Arm benchmark against Seeed reBot B601

**Rear** is the [through-tube CAD study](hardware/elbow.md). **Standard** is the
current simulation geometry. Both are estimates from the mounted, closed assembly.
The rear study keeps the original 510 mm upper arm and inherits the standard springs. The [crank sizing study](#crank-spring-sizing)
varies their geometry and rate separately. None of our results are hardware ratings.

## Payload workspace in metres

![Rated payload for both orientations and three spring configurations](hardware/workspace-rated.svg)

Each column uses the same rear arm. **Unassisted** removes the spring torques
while retaining the hardware. **Fixed** holds both guides at their datum.
**Active** assumes both guides can settle independently for each pose and
load. This is an upper bound on what the [automatic controller](hardware/balance.md#automatic-adjustment-in-the-simulator)
can achieve. **Neutral** keeps the wrist straight.
**Downward** points the closed fingers vertically down at the sampled point.
Both use elbow-up poses and zero roll. The arm is viewed from the side with
forward distance and height measured from the base origin.

**Supported area in m²** counts cell centres that can hold every load from empty
through the column heading. The region is 1.20 m forward by 0.80 m high
(0.96 m²), split into 20 mm squares. One cell contributes 0.0004 m². Edge
cells make these estimates sensitive to grid spacing. Brief values use the
peak torque limits only. They say nothing about allowable duration.

<!-- benchmark coverage -->
| Hand | Springs | Budget | Empty | 0.5 kg | 1 kg | 1.3 kg | 1.5 kg | 2 kg | 2.5 kg |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|
| Neutral | Unassisted | Rated | 0.4312 | 0.3568 | 0.0920 | 0.0228 | 0.0096 | 0.0000 | 0.0000 |
| Neutral | Unassisted | Brief | 0.5104 | 0.5104 | 0.5104 | 0.5104 | 0.5104 | 0.5104 | 0.5080 |
| Neutral | Fixed | Rated | 0.5104 | 0.5104 | 0.5104 | 0.2280 | 0.1144 | 0.0224 | 0.0032 |
| Neutral | Fixed | Brief | 0.5104 | 0.5104 | 0.5104 | 0.5104 | 0.5104 | 0.5104 | 0.5104 |
| Neutral | Active | Rated | 0.5104 | 0.5104 | 0.5104 | 0.5104 | 0.2280 | 0.0528 | 0.0116 |
| Neutral | Active | Brief | 0.5104 | 0.5104 | 0.5104 | 0.5104 | 0.5104 | 0.5104 | 0.5104 |
| Downward | Unassisted | Rated | 0.2812 | 0.2412 | 0.2132 | 0.0684 | 0.0368 | 0.0080 | 0.0000 |
| Downward | Unassisted | Brief | 0.3184 | 0.3184 | 0.3184 | 0.3184 | 0.3184 | 0.3184 | 0.3184 |
| Downward | Fixed | Rated | 0.3184 | 0.3184 | 0.3184 | 0.3184 | 0.3184 | 0.0740 | 0.0232 |
| Downward | Fixed | Brief | 0.3184 | 0.3184 | 0.3184 | 0.3184 | 0.3184 | 0.3184 | 0.3184 |
| Downward | Active | Rated | 0.3184 | 0.3184 | 0.3184 | 0.3184 | 0.3184 | 0.1424 | 0.0496 |
| Downward | Active | Brief | 0.3184 | 0.3184 | 0.3184 | 0.3184 | 0.3184 | 0.3184 | 0.3184 |
<!-- end -->

The lightest grey is outside geometric or joint travel on this branch.
Darker grey is excluded by the command margins, deep-fold hand guide or
a singular tip Jacobian. Maroon marks failure to hold the empty arm within
that budget. The [rear study](hardware/roll.md) has no physical elbow stops.
We retain the nominal cushion margins for comparison. Every coloured point
is a **torque estimate**. Table and object collisions, grip, structural limits,
route clearance to the pose and physical fit of alternative springs remain unverified.

[Brief payload map](hardware/workspace-brief.svg) ·
[First limiting drive for both budgets](hardware/workspace-limits.svg)

### What active adjustment can add

![Available change in spring torque for lift and crank](hardware/workspace-authority.svg)

Decrease and increase are positive distances from the fixed torque to the
lower and upper signed torque bounds. The total span measures adjustment
authority. A stronger spring can shift both bounds up without adding much span.

At every pose, sample each slide in both directions from datum to the travel
limits at intervals of at most 2 mm. Stop at slack or a stalled screw.
The sampled extrema include reversed leverage and interior peaks. Between
them the taut spring torque varies continuously. With spring range [L, H] and
motor budget T, the supported gravity or contact demand is [L − T, H + T].
Intersect the six intervals along the applied load direction. For holding
and heating, trim each drive's assist to the nearest achievable torque to
its demand. The residual force uses those same empty-hand settings.

The following check uses the neutral wrist. **Short** restricts both guides
to finish at least 10 mm below their upper stops. All payloads are in kg.
An ideal steady hold can use more assistance than the moving arm. The
controller waits for sustained effort and can pause for speed, low leverage
or small residuals. The maps omit that lag, motor heating in the screws and
the effects of slide motion on inertia.

<!-- benchmark reach -->
| Layout | Forward / height m | Fixed rated | Short rated | Active rated | Active brief | Rated limit |
|---|---:|---:|---:|---:|---:|---|
| Rear | 0.600 / 0.300 | 1.422 | 1.598 | 1.643 | 4.126 | Crank |
| Rear | 1.100 / 0.300 | 1.215 | 1.361 | 1.376 | 3.590 | Wrist pitch |
| Rear | 1.161 / 0.391 | 1.176 | 1.301 | 1.301 | 3.532 | Wrist pitch |
| Standard | 0.600 / 0.300 | 1.389 | 1.570 | 1.617 | 4.169 | Crank |
| Standard | 1.100 / 0.300 | 1.141 | 1.289 | 1.328 | 3.546 | Crank |
| Standard | 1.177 / 0.379 | 1.075 | 1.202 | 1.235 | 3.431 | Crank |
<!-- end -->

### Force, acceleration and balance

The maps below use the same grid. Legend marks are thresholds. The outer
colours include values beyond the last marks. Force and acceleration maps
use an empty hand and both signs of each direction. Static force allows
**active** adjustment to the applied load. Acceleration freezes the guides
at the settings for the unloaded hold immediately before the motion.

| Quantity | Maps | Interpretation |
|---|---|---|
| Tip force | [Rated](hardware/workspace-force-rated.svg) · [Brief](hardware/workspace-force-brief.svg) | N exerted along one axis after supporting the arm |
| Acceleration from rest | [Rated](hardware/workspace-acceleration-rated.svg) · [Brief](hardware/workspace-acceleration-brief.svg) | m/s² with the other two Cartesian accelerations zero |
| Effective mass | [Three axes](hardware/workspace-mass.svg) | kg for straight-line motion, independent of spring setting |
| Residual imbalance | [All spring settings](hardware/workspace-balance.svg) | Magnitude in N of the tip force needed to hold the empty arm with the three turret drives passive and wrist locked |
| Relative winding loss | [Empty and 1 kg](hardware/workspace-heating.svg) | Largest squared ratio of holding torque to rated torque across the six arm drives, including overloads |

At each sample the required torque is the empty gravity load minus spring
assist plus a linear term in the applied load. Intersect the positive and
negative torque bounds of all six drives. For force the slope is Jᵀ times
the force direction. For acceleration it is the first three columns of M
times the inverse of the first three columns of J times the direction.
Both include wrist reactions and the lift/crank coordinate change. Wrist
angles are held at their initial values during this instantaneous motion.
Drive inertia, friction, controller response and speed limits are omitted.

The heating comparison assumes torque proportional to current at constant
resistance for each motor. A value of 2 means twice that motor's estimated
rated copper loss. It cannot establish total watts, temperature or hold time.

## Crank spring sizing

These rear-arm experiments keep the lift spring and slide travel unchanged.
Each variant rebuilds the crank geometry. The torque span is the signed
crank assistance available with the forearm horizontal. The rated areas in
m² cover a straight wrist at 1.5 kg and a downward grasp at 2 kg. The reserve
column repeats the 2 kg task with 10% of each drive’s rated torque held back.
The last column measures median empty-hand imbalance over the neutral grid.
Lower is better for that column.

<!-- benchmark sizing -->
| Trial | Eye mm / ° | Rate N/m / cable mm | Low / high N·m | Rod gap mm | Peak N / screw N·m | Neutral 1.5 kg | Down 2 kg | With reserve | Empty N |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Current | 38.0 / 38.63 | 1314.8 / 530.3 | 1.307 / 2.414 | 8.85 | 145 / 0.212 | 0.2280 | 0.1424 | 0.0988 | 0.95 |
| Previous | 38.0 / 38.63 | 438.3 / 456.7 | 1.749 / 2.053 | 8.85 | 86 / 0.127 | 0.1140 | 0.0704 | 0.0412 | 0.77 |
| Longer eye | 47.5 / 38.63 | 438.3 / 456.7 | 2.186 / 2.549 | 5.05 | 90 / 0.132 | 0.1808 | 0.1064 | 0.0656 | 1.61 |
| Longer + rephased | 47.5 / 25.75 | 438.3 / 456.7 | 2.516 / 2.983 | 15.22 | 91 / 0.135 | 0.1796 | 0.0984 | 0.0556 | 1.73 |
| Rate only | 38.0 / 38.63 | 657.4 / 456.7 | 2.483 / 2.947 | 8.85 | 125 / 0.183 | 0.2280 | 0.1444 | 0.0928 | 2.17 |
| Current + rephased | 38.0 / 19.32 | 1314.8 / 530.3 | 2.042 / 3.328 | 21.23 | 150 / 0.221 | 0.2280 | 0.1604 | 0.0928 | 1.48 |
<!-- end -->

Current triples the previous rate and adds 73.61 mm of cable to limit
preload, retaining the same eye. The longer-eye trials start from Previous
and increase radius by 25%. The second also reduces phase by a third.
Rate only raises the previous stiffness by 50%. The last trial halves
the current phase.

The rod column screens the eye pin against the A rod with the existing
[balance clearance model](src/robot/arm/clearance.py). Overlap excludes a
trial. Peak cable tension and absolute raising torque use 1° crank increments
and at most 2 mm of guide travel per sample across the mechanical ranges.
These are sizing estimates with the original spring mass and envelope.
Positive rod clearance alone cannot establish fit. Check the plate, routing,
spring stock, fatigue, anchor loads, screw drive and braking before changing
the hardware. The workspace above uses Current throughout.

**Design implication.** On the rear design the wrist pitch servo already
sets the extended payload ceiling with the slides at full assist. Changing
the crank has more leverage on downward grasps, where the payload hangs
directly below the wrist. A high rate with a longer cable gives a larger
adjustment range without as much unloaded bias as a rate increase alone.
Moving the eye as well trades more empty-hand effort and cable load for
more 2 kg coverage. Compare peak screw torque with the [adjuster speed
curve](hardware/balance.md#balance-and-adjustment) before assuming full
trim speed.

## How much work do the springs save?

The two motors on the turret control upper-arm lift and **absolute** forearm
elevation through the crank. Each spring can cancel one gravity curve. The
crank angle is lift minus elbow fold. A serial B601 shoulder has to support the
moment of everything outboard, including the forearm.

These are the largest empty-arm torques left for the two motors, in N·m.
Each pair is lift / crank. The calculation sweeps each drive's mechanical angle
range in 1° steps with a neutral wrist, ignoring collisions and cable friction.

<!-- benchmark springs -->
| Layout | Post mm | Rates N/m | Cables mm | Crank eye ° | Worst residual N·m |
|---|---:|---:|---:|---:|---:|
| Standard | 135 | 1005.000 / 1314.800 | 455.050 / 530.280 | 38.63 | 0.068 / 0.731 |
| Rear as drawn | 135 | 1005.000 / 1314.800 | 455.050 / 530.280 | 38.63 | 0.179 / 0.875 |
| Rear retuned | 135 | 987.336 / 373.320 | 455.192 / 459.845 | 55.28 | 0.067 / 0.004 |
<!-- end -->

The hypothetical empty-hand retune starts with the previous spring pair
matched to standard gravity at datum. It scales each force curve by the change
in gravity amplitude and rotates the crank eye to match the new first moment.
It requires different springs, cable lengths and anchor geometry. Fit,
tension limits and clearances remain unverified.

## Torque available and required

All figures are N·m at the drive output. The rated column is our continuous
design budget. The last column is the positive static torque available at that
budget, including the highest available spring torque at the extended pose.
The opposite limit uses the lowest spring torque minus rated torque. **Sustained zero-speed thermal limits
are unverified** for all three arms. Brief or stall torque cannot establish them.

**Extended** uses equal lift and fold at the minimum commanded fold,
17° for Rear and 18° for Standard. The forearm is level, the wrist neutral
and the fingers closed. Gravity is 9.81 m/s². All payloads are points at the fingertip
centre. Active assistance is chosen separately for each load.

<!-- benchmark limits -->
| Rear drive | Rated | Brief limit | Rated + spring |
|---|---:|---:|---:|
| Pan | 7.500 | 22.000 | 7.500 |
| Lift | 7.500 | 22.000 | 18.714 |
| Crank | 7.500 | 22.000 | 9.914 |
| Forearm roll | 1.766 | 5.027 | 1.766 |
| Wrist pitch | 1.962 | 5.884 | 1.962 |
| Wrist roll | 0.981 | 2.942 | 0.981 |
| Gripper | 3.924 | 11.768 | — |
<!-- end -->

[Motor sheets](hardware/datasheets/README.md) supply the [design inputs](src/robot/arm/arm.toml).
The [roll drive](hardware/roll.md) includes belt efficiency and spring travel
limits. Tendon transmission is ideal. Gripper torque is the combined output
referred to one jaw's travel. Grip demand needs friction, contact location and
squeeze force, which a point payload cannot supply.

### Rear with active compensation, extended

Signed motor torque after spring assistance. Negative means the motor resists
excess assist. The last column compares absolute demand with the rated budget.
Values above 100% are overload cases.

<!-- benchmark hold -->
| kg | Pan | Lift | Crank | Forearm roll | Wrist pitch | Wrist roll | Highest use |
|---:|---:|---:|---:|---:|---:|---:|---|
| 0 | 0.000 | -0.070 | -0.214 | -0.041 | 0.048 | 0.000 | Crank 3% |
| 0.5 | 0.000 | 0.481 | 1.981 | -0.041 | 0.784 | 0.000 | Wrist pitch 40% |
| 1 | 0.000 | 2.873 | 5.282 | -0.041 | 1.519 | 0.000 | Wrist pitch 77% |
| 1.5 | 0.000 | 5.266 | 8.583 | -0.041 | 2.255 | 0.000 | Wrist pitch 115% |
| 2.5 | 0.000 | 10.050 | 15.185 | -0.041 | 3.727 | 0.000 | Crank 202% |
<!-- end -->

Each column below gives the centred payload in **kg** at which that drive alone
reaches its rated torque in this pose. The smallest is the first constraint.
“Over empty” means the unloaded arm already exceeds that drive’s budget.

<!-- benchmark capacity -->
| Extended | Lift | Crank | Wrist pitch |
|---|---:|---:|---:|
| Unassisted | Over empty | 0.970 | 1.301 |
| Fixed | 1.603 | 1.176 | 1.301 |
| Active | 1.967 | 1.336 | 1.301 |
<!-- end -->

### Same arm with and without assistance

Each pair is lift / crank in N·m. The shared point is 600 mm forward and 300 mm
above the base origin, elbow up. Wrist joints stay at zero, so tool orientation
differs across arms. The springs have no direct effect on wrist torque.

<!-- benchmark comparison -->
| Pose | kg | Unassisted | Fixed | Active | Wrist pitch |
|---|---:|---:|---:|---:|---:|
| Extended | 0 | 9.303 / 1.094 | -0.167 / -0.267 | -0.070 / -0.214 | 0.048 |
| Extended | 0.5 | 11.695 / 4.395 | 2.225 / 3.035 | 0.481 / 1.981 | 0.784 |
| Extended | 1 | 14.087 / 7.696 | 4.617 / 6.336 | 2.873 / 5.282 | 1.519 |
| Extended | 1.5 | 16.479 / 10.997 | 7.009 / 9.637 | 5.266 / 8.583 | 2.255 |
| Extended | 2.5 | 21.264 / 17.599 | 11.794 / 16.239 | 10.050 / 15.185 | 3.727 |
| Shared point | 0 | 0.088 / 1.845 | -0.003 / -0.805 | 0.000 / -0.736 | 0.037 |
| Shared point | 0.5 | 0.110 / 4.766 | 0.020 / 2.115 | 0.017 / 0.823 | 0.607 |
| Shared point | 1 | 0.133 / 7.686 | 0.042 / 5.036 | 0.039 / 3.744 | 1.177 |
| Shared point | 1.5 | 0.155 / 10.607 | 0.065 / 7.956 | 0.062 / 6.664 | 1.747 |
| Shared point | 2.5 | 0.200 / 16.448 | 0.110 / 13.797 | 0.107 / 12.505 | 2.887 |
<!-- end -->

### B601 comparison

[Seeed][seeed] recommends working within 70% of reach for both six-axis
arms with grippers. Their published specifications are below.

| Model | Reach | Payload | Weight | Repeatability | Supply |
|---|---:|---:|---:|---:|---:|
| B601-DM | 767 mm | 1.5 kg | ≈4.5 kg | < ±0.2 mm | 24 V |
| B601-RS | 754 mm | 2.5 kg | ≈6.7 kg | < ±0.1 mm | 48 V |

Seeed’s [DM V4 holding test][test] ended
in thermal protection with 1.5 kg after **3 min at 100% extension** and
**18 min at 70%**. That fixture and these poses differ. Our model cannot
predict hold time, coil temperature, electrical power or backdrivability.

Motor family figures in N·m, rated / peak, from the [DM BOM][dm-bom],
[RS BOM][rs-bom], [Damiao table][damiao], [RS06][rs06] and [RS00][rs00].
These are nominal motor specifications. Version, voltage, controller and
cooling matter. RS ratings are at 100 rpm. The gripper column is motor torque.

| Model | J1 pan | J2 shoulder | J3 elbow | J4 pitch | J5 yaw | J6 roll | Gripper |
|---|---:|---:|---:|---:|---:|---:|---:|
| B601-DM | 9 / 27 | 9 / 27 | 9 / 27 | 3 / 7 | 3 / 7 | 3 / 7 | 3 / 7 |
| B601-RS | 11 / 36 | 11 / 36 | 11 / 36 | 5 / 14 | 5 / 14 | 5 / 14 | 5 / 14 |

Absolute gravity load from the URDFs, in N·m, with no passive assist modeled.
DM / RS pairs use the same centred payload convention. Pan demand is zero.
Wrist yaw and roll stay below 0.03 N·m in these poses. Some modeled loads exceed
even peak limits. These rows describe demand, not demonstrated payloads.

| Pose | kg | Shoulder DM / RS | Elbow DM / RS | Pitch DM / RS |
|---|---:|---:|---:|---:|
| Extended | 0 | 15.29 / 14.52 | 7.18 / 6.98 | 1.98 / 1.88 |
| Extended | 0.5 | 19.00 / 18.17 | 9.66 / 9.52 | 3.26 / 3.30 |
| Extended | 1 | 22.72 / 21.81 | 12.13 / 12.06 | 4.55 / 4.72 |
| Extended | 1.5 | 26.43 / 25.46 | 14.60 / 14.60 | 5.83 / 6.14 |
| Extended | 2.5 | 33.85 / 32.75 | 19.55 / 19.68 | 8.40 / 8.98 |
| Shared point | 0 | 10.00 / 9.01 | 7.35 / 7.27 | 1.97 / 1.89 |
| Shared point | 0.5 | 12.84 / 11.85 | 9.79 / 9.81 | 3.20 / 3.25 |
| Shared point | 1 | 15.68 / 14.70 | 12.24 / 12.35 | 4.43 / 4.62 |
| Shared point | 1.5 | 18.53 / 17.54 | 14.68 / 14.89 | 5.66 / 5.98 |
| Shared point | 2.5 | 24.22 / 23.23 | 19.58 / 19.97 | 8.11 / 8.72 |

## Mass, reach and inertia

[Explore all modeled parts](src/robot/dashboard/parts.html) by assembly or individual
solid. Open the file locally or follow **Arm mass and inertia** on the dashboard.
The chart ranks the top five parts by share of total mass and each joint’s
empty, extended inertia. Fixed parts add mass and zero joint inertia.

![Largest part contributions for Standard and Rear](hardware/contributions.svg)

Masses are from CAD or URDF and differ from catalogue weights. X is the
extended fingertip position from the base origin, not a maximum reach rating.
Pan includes the turret. Beyond turret includes our crank and rods. Elbow
outward starts with the moving fork and excludes the rods.

<!-- benchmark mass -->
| Model | X mm | Total kg | Pan kg | Beyond turret kg | Elbow outward kg |
|---|---:|---:|---:|---:|---:|
| B601-DM | 777 | 4.929 | 4.093 | 3.931 | 2.605 |
| B601-RS | 763 | 6.550 | 5.349 | 4.883 | 2.919 |
| Rear | 1161 | 7.986 | 7.365 | 2.952 | 1.547 |
| Standard | 1177 | 7.953 | 7.331 | 2.918 | 1.501 |
<!-- end -->

Each triple is pan / shoulder / relative elbow inertia in kg·m², with the
other joint angles fixed. These are the diagonals of the rigid-body mass
matrix. They exclude reflected motor inertia. Sheet inertias use box estimates.
The bent pose uses 90° lift and 90° fold. A longer arm magnifies the payload
term even when the empty links are lighter.

<!-- benchmark inertia -->
| Model | Extended empty | Extended +1 kg | Bent empty |
|---|---:|---:|---:|
| B601-DM | 0.883 / 0.874 / 0.262 | 1.487 / 1.463 / 0.518 | 0.282 / 0.566 / 0.262 |
| B601-RS | 0.778 / 0.779 / 0.244 | 1.361 / 1.352 / 0.518 | 0.259 / 0.527 / 0.244 |
| Rear | 0.707 / 0.767 / 0.117 | 2.054 / 2.185 / 0.583 | 0.144 / 0.763 / 0.117 |
| Standard | 0.793 / 0.856 / 0.107 | 2.178 / 2.306 / 0.568 | 0.138 / 0.768 / 0.107 |
<!-- end -->

**How heavy does the empty hand feel in motion?** At the shared point, each
value is the equivalent mass in kg for a straight displacement along one axis,
with the wrist locked and the other two tip coordinates constrained. This is
the diagonal of J⁻ᵀ M J⁻¹ for the first three joints, excluding friction and
drive inertia. Add the point payload in kg to each entry.

<!-- benchmark tip -->
| Model | Lift / fold ° | Forward / sideways / up kg |
|---|---:|---:|
| B601-DM | 72.05 / 88.26 | 2.945 / 1.230 / 1.169 |
| B601-RS | 74.70 / 90.68 | 3.161 / 1.075 / 1.015 |
| Rear | 89.48 / 128.70 | 1.858 / 0.358 / 1.001 |
| Standard | 87.74 / 126.83 | 1.754 / 0.374 / 0.957 |
<!-- end -->

## Reproduction and sources

Run `mise run benchmark` to refresh our rows from the [mechanical model](src/robot/arm/metrics.py).
Edit prose, headings and reference data here. Our table rows between markers
are generated. B601 figures are frozen at [Seeed revision cf9f669][seeed].
In the [DM][dm] and [RS][rs] URDFs use zero joint coordinates except J2 and
J3, which are respectively 180° minus lift and 180° minus fold, both negated
for DM. Use the fixed end_link or gripper_end origin. Sum each link's
m Jᵥᵀ Jᵥ + Jωᵀ I Jω with the inertia rotated into world axes. Gravity demand is
the sum of 9.81 m times the vertical row of each centre-of-mass Jacobian.

[seeed]: https://github.com/Seeed-Projects/reBot-DevArm/tree/cf9f6695d736c58e909be8670c1706ddee0177cc
[test]: https://github.com/Seeed-Projects/reBot-DevArm/blob/cf9f6695d736c58e909be8670c1706ddee0177cc/hardware/reBot_B601_DM/performance_testing/Performance_Testing.md
[dm]: https://github.com/Seeed-Projects/reBot-DevArm/blob/cf9f6695d736c58e909be8670c1706ddee0177cc/Rebot_Arm_description/DM/urdf/ReBot_Arm_DM.urdf
[rs]: https://github.com/Seeed-Projects/reBot-DevArm/blob/cf9f6695d736c58e909be8670c1706ddee0177cc/Rebot_Arm_description/RS/urdf/ReBot_Arm_RS.urdf
[dm-bom]: https://github.com/Seeed-Projects/reBot-DevArm/blob/cf9f6695d736c58e909be8670c1706ddee0177cc/hardware/reBot_B601_DM/readme.md
[rs-bom]: https://github.com/Seeed-Projects/reBot-DevArm/blob/cf9f6695d736c58e909be8670c1706ddee0177cc/hardware/reBot_B601_RS/README.md
[damiao]: https://wiki.seeedstudio.com/damiao_series/
[rs06]: https://www.robstride.com/products/robStride06
[rs00]: https://www.robstride.com/products/robStride00

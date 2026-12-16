# Arm benchmark against Seeed reBot B601

**Rear** is the [through-tube CAD study](hardware/elbow.md). **Standard** is the
current simulation geometry. Both are estimates from the mounted, closed assembly.
The rear study inherits the standard springs. A third calculation explores resizing
them for the new mass distribution. None of our results are hardware ratings.

## Payload workspace in metres

![Rated payload for both orientations and three spring configurations](hardware/workspace-rated.svg)

Each column uses the same rear arm. Switching the springs off removes their
torque and leaves their hardware in place. **Neutral** keeps the wrist straight.
**Downward** points the closed fingers vertically down at the sampled point.
Both use elbow-up poses and zero roll. The arm is viewed from the side with
forward distance and height measured from the base origin.

**Supported area in m²** counts cell centres that can hold every load from empty
through the column heading. The region is 1.20 m forward by 0.80 m high
(0.96 m²), split into 20 mm squares. One cell contributes 0.0004 m². Edge
cells make these estimates sensitive to grid spacing. Brief values use the
peak torque limits only. They say nothing about allowable duration.

<!-- benchmark coverage -->
| Hand | Springs | Budget | Empty | 0.5 kg | 1 kg | 1.5 kg | 2.5 kg |
|---|---|---|---:|---:|---:|---:|---:|
| Neutral | No springs | Rated | 0.4312 | 0.3568 | 0.0920 | 0.0096 | 0.0000 |
| Neutral | No springs | Brief | 0.5104 | 0.5104 | 0.5104 | 0.5104 | 0.5080 |
| Neutral | As drawn | Rated | 0.5104 | 0.5104 | 0.5104 | 0.1232 | 0.0032 |
| Neutral | As drawn | Brief | 0.5104 | 0.5104 | 0.5104 | 0.5104 | 0.5104 |
| Neutral | Retuned | Rated | 0.5104 | 0.5104 | 0.5104 | 0.0640 | 0.0004 |
| Neutral | Retuned | Brief | 0.5104 | 0.5104 | 0.5104 | 0.5104 | 0.5104 |
| Downward | No springs | Rated | 0.2812 | 0.2412 | 0.2132 | 0.0368 | 0.0000 |
| Downward | No springs | Brief | 0.3184 | 0.3184 | 0.3184 | 0.3184 | 0.3184 |
| Downward | As drawn | Rated | 0.3184 | 0.3184 | 0.3184 | 0.3184 | 0.0232 |
| Downward | As drawn | Brief | 0.3184 | 0.3184 | 0.3184 | 0.3184 | 0.3184 |
| Downward | Retuned | Rated | 0.3184 | 0.3184 | 0.3184 | 0.1844 | 0.0124 |
| Downward | Retuned | Brief | 0.3184 | 0.3184 | 0.3184 | 0.3184 | 0.3184 |
<!-- end -->

The lightest grey is outside geometric or joint travel on this branch.
Darker grey is excluded by the command margins, deep-fold hand guide or
a singular tip Jacobian. Maroon marks failure to hold the empty arm within
that budget. The [rear study](hardware/roll.md) has no physical elbow stops.
We retain the nominal cushion margins for comparison. Every coloured point
is a **torque estimate**. Table and object collisions, grip, structural limits,
route clearance to the pose and physical fit of the retune remain unverified.

[Brief payload map](hardware/workspace-brief.svg) ·
[First limiting drive for both budgets](hardware/workspace-limits.svg)

### Force, acceleration and balance

The maps below use the same grid. Legend marks are thresholds. The outer
colours include values beyond the last marks. Force and acceleration maps
use the **as-drawn** springs, an empty hand and both signs of each direction.

| Quantity | Maps | Interpretation |
|---|---|---|
| Tip force | [Rated](hardware/workspace-force-rated.svg) · [Brief](hardware/workspace-force-brief.svg) | N exerted along one axis after supporting the arm |
| Acceleration from rest | [Rated](hardware/workspace-acceleration-rated.svg) · [Brief](hardware/workspace-acceleration-brief.svg) | m/s² with the other two Cartesian accelerations zero |
| Effective mass | [Three axes](hardware/workspace-mass.svg) | kg for straight-line motion, independent of spring setting |
| Residual imbalance | [All spring settings](hardware/workspace-balance.svg) | Magnitude in N of the tip force needed to hold the empty arm with the three turret drives passive and wrist locked |
| Relative winding loss | [Empty and 1 kg](hardware/workspace-heating.svg) | Largest squared ratio of holding torque to rated torque across the six drives, including overloads |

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
| Standard | 135 | 1110.000 / 553.800 | 454.330 / 452.860 | 46.50 | 0.075 / 0.004 |
| Rear as drawn | 135 | 1110.000 / 553.800 | 454.330 / 452.860 | 46.50 | 1.211 / 0.997 |
| Rear retuned | 135 | 987.697 / 372.827 | 455.222 / 459.872 | 55.29 | 0.067 / 0.003 |
<!-- end -->

The retune scales each spring's force curve by the change in gravity amplitude
and rotates the crank eye to match the new first moment. It requires different
springs, cable lengths and anchor geometry. Fit, tension limits and clearances
remain unverified. This is **not** a slide adjustment on the existing machine.

## Torque available and required

All figures are N·m at the drive output. The rated column is our continuous
design budget. The last column is the positive static torque available at that
budget, including signed spring assistance at the extended pose. The opposite
limit is spring torque minus rated torque. **Sustained zero-speed thermal limits
are unverified** for all three arms. Brief or stall torque cannot establish them.

**Extended** uses 17° lift and 17° fold, level forearm, neutral wrist and
closed fingers. Gravity is 9.81 m/s². All payloads are points at the fingertip
centre. The springs stay at their empty-arm settings throughout.

<!-- benchmark limits -->
| Rear drive | Rated | Brief limit | Rated + spring |
|---|---:|---:|---:|
| Pan | 7.500 | 22.000 | 7.500 |
| Lift | 7.500 | 22.000 | 17.957 |
| Crank | 7.500 | 22.000 | 9.459 |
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

### Rear as drawn, extended

Signed motor torque after spring assistance. Negative means the motor resists
excess assist. The last column compares absolute demand with the rated budget.
Values above 100% are overload cases.

<!-- benchmark hold -->
| kg | Pan | Lift | Crank | Forearm roll | Wrist pitch | Wrist roll | Highest use |
|---:|---:|---:|---:|---:|---:|---:|---|
| 0 | 0.000 | -1.154 | -0.866 | -0.041 | 0.048 | 0.000 | Lift 15% |
| 0.5 | 0.000 | 1.238 | 2.435 | -0.041 | 0.784 | 0.000 | Wrist pitch 40% |
| 1 | 0.000 | 3.630 | 5.736 | -0.041 | 1.519 | 0.000 | Wrist pitch 77% |
| 1.5 | 0.000 | 6.023 | 9.037 | -0.041 | 2.255 | 0.000 | Crank 120% |
| 2.5 | 0.000 | 10.807 | 15.639 | -0.041 | 3.727 | 0.000 | Crank 209% |
<!-- end -->

Each column below gives the centred payload in **kg** at which that drive alone
reaches its rated torque in this pose. The smallest is the first constraint.
Excess empty-arm assist can help with a payload. A perfect empty balance
doesn't necessarily maximize loaded capacity.

<!-- benchmark capacity -->
| Extended | Lift | Crank | Wrist pitch |
|---|---:|---:|---:|
| Rear as drawn | 1.81 | 1.27 | 1.30 |
| Rear retuned | 1.57 | 1.14 | 1.30 |
<!-- end -->

### Same arm with and without assistance

Each pair is lift / crank in N·m. The shared point is 600 mm forward and 300 mm
above the base origin, elbow up. Wrist joints stay at zero, so tool orientation
differs across arms. The springs have no direct effect on wrist torque.

<!-- benchmark comparison -->
| Pose | kg | No springs | As drawn | Retuned | Wrist pitch |
|---|---:|---:|---:|---:|---:|
| Extended | 0 | 9.303 / 1.093 | -1.154 / -0.866 | -0.002 / 0.002 | 0.048 |
| Extended | 0.5 | 11.695 / 4.394 | 1.238 / 2.435 | 2.390 / 3.303 | 0.784 |
| Extended | 1 | 14.087 / 7.695 | 3.630 / 5.736 | 4.782 / 6.604 | 1.519 |
| Extended | 1.5 | 16.479 / 10.996 | 6.023 / 9.037 | 7.175 / 9.905 | 2.255 |
| Extended | 2.5 | 21.264 / 17.598 | 10.807 / 15.639 | 11.959 / 16.507 | 3.727 |
| Shared point | 0 | 0.088 / 1.844 | -0.012 / -0.983 | -0.001 / 0.001 | 0.037 |
| Shared point | 0.5 | 0.110 / 4.765 | 0.010 / 1.938 | 0.021 / 2.922 | 0.607 |
| Shared point | 1 | 0.133 / 7.685 | 0.033 / 4.858 | 0.044 / 5.842 | 1.177 |
| Shared point | 1.5 | 0.155 / 10.606 | 0.055 / 7.778 | 0.066 / 8.762 | 1.747 |
| Shared point | 2.5 | 0.200 / 16.447 | 0.101 / 13.619 | 0.112 / 14.603 | 2.887 |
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

Masses are from CAD or URDF and differ from catalogue weights. X is the
extended fingertip position from the base origin, not a maximum reach rating.
Pan includes the turret. Beyond turret includes our crank and rods. Elbow
outward starts with the moving fork and excludes the rods.

<!-- benchmark mass -->
| Model | X mm | Total kg | Pan kg | Beyond turret kg | Elbow outward kg |
|---|---:|---:|---:|---:|---:|
| B601-DM | 777 | 4.929 | 4.093 | 3.931 | 2.605 |
| B601-RS | 763 | 6.550 | 5.349 | 4.883 | 2.919 |
| Rear | 1161 | 7.984 | 7.362 | 2.949 | 1.547 |
| Standard | 1161 | 8.225 | 7.604 | 3.191 | 1.797 |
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
| Standard | 0.847 / 0.936 / 0.122 | 2.194 / 2.364 / 0.593 | 0.141 / 0.881 / 0.122 |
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
| Standard | 89.91 / 130.45 | 2.114 / 0.392 / 1.038 |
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

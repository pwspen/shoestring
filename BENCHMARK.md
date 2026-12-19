# Arm benchmark against Seeed reBot B601

**Standard** includes the [fixed-servo actuator bank](hardware/bank.md) at
mid stroke on the rolling forearm. **Rear** is the [through-tube CAD study](hardware/elbow.md)
with its own three servo mockups. Both use the mounted, closed assembly
with the two-finger hand. Newton uses the same bank with the three-finger hand.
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
| Neutral | Unassisted | Rated | 0.4344 | 0.3592 | 0.0932 | 0.0232 | 0.0096 | 0.0000 | 0.0000 |
| Neutral | Unassisted | Brief | 0.5104 | 0.5104 | 0.5104 | 0.5104 | 0.5104 | 0.5104 | 0.5084 |
| Neutral | Fixed | Rated | 0.5104 | 0.5104 | 0.5104 | 0.2264 | 0.1100 | 0.0220 | 0.0028 |
| Neutral | Fixed | Brief | 0.5104 | 0.5104 | 0.5104 | 0.5104 | 0.5104 | 0.5104 | 0.5104 |
| Neutral | Active | Rated | 0.5104 | 0.5104 | 0.5104 | 0.5104 | 0.2264 | 0.0512 | 0.0104 |
| Neutral | Active | Brief | 0.5104 | 0.5104 | 0.5104 | 0.5104 | 0.5104 | 0.5104 | 0.5104 |
| Downward | Unassisted | Rated | 0.2852 | 0.2440 | 0.2140 | 0.0696 | 0.0372 | 0.0088 | 0.0000 |
| Downward | Unassisted | Brief | 0.3184 | 0.3184 | 0.3184 | 0.3184 | 0.3184 | 0.3184 | 0.3184 |
| Downward | Fixed | Rated | 0.3184 | 0.3184 | 0.3184 | 0.3184 | 0.3184 | 0.0716 | 0.0216 |
| Downward | Fixed | Brief | 0.3184 | 0.3184 | 0.3184 | 0.3184 | 0.3184 | 0.3184 | 0.3184 |
| Downward | Active | Rated | 0.3184 | 0.3184 | 0.3184 | 0.3184 | 0.3184 | 0.1384 | 0.0476 |
| Downward | Active | Brief | 0.3184 | 0.3184 | 0.3184 | 0.3184 | 0.3184 | 0.3184 | 0.3184 |
<!-- end -->

The lightest grey is outside geometric or joint travel on this branch.
Darker grey is excluded by the command margins, deep-fold hand guide or
a singular tip Jacobian. Maroon marks failure to hold the empty arm within
that budget. Standard and the [rear study](hardware/roll.md) use virtual travel limits.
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
| Rear | 0.600 / 0.300 | 1.415 | 1.593 | 1.634 | 4.117 | Crank |
| Rear | 1.100 / 0.300 | 1.216 | 1.362 | 1.376 | 3.587 | Wrist pitch |
| Rear | 1.161 / 0.391 | 1.185 | 1.301 | 1.301 | 3.534 | Wrist pitch |
| Standard | 0.600 / 0.300 | 1.494 | 1.676 | 1.685 | 4.271 | Wrist pitch |
| Standard | 1.100 / 0.300 | 1.051 | 1.122 | 1.169 | 3.694 | Lift |
| Standard | 1.177 / 0.379 | 0.852 | 0.948 | 1.004 | 3.616 | Lift |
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
| Current | 35.0 / 39.86 | 1349.0 / 504.5 | 1.417 / 2.427 | 9.37 | 150 / 0.211 | 0.2264 | 0.1384 | 0.0940 | 1.00 |
| Datum fit | 35.0 / 39.86 | 496.6 / 446.4 | 1.739 / 2.051 | 9.37 | 94 / 0.134 | 0.1196 | 0.0724 | 0.0440 | 0.84 |
| Longer eye | 43.8 / 39.86 | 496.6 / 446.4 | 2.172 / 2.545 | 5.69 | 98 / 0.139 | 0.1880 | 0.1104 | 0.0704 | 1.63 |
| Longer + rephased | 43.8 / 26.57 | 496.6 / 446.4 | 2.533 / 3.012 | 15.31 | 99 / 0.142 | 0.1924 | 0.1036 | 0.0608 | 1.80 |
| Rate only | 35.0 / 39.86 | 744.9 / 446.4 | 2.364 / 2.844 | 9.37 | 133 / 0.188 | 0.2280 | 0.1412 | 0.0900 | 2.04 |
| Current + rephased | 35.0 / 19.93 | 1349.0 / 504.5 | 2.122 / 3.323 | 21.08 | 155 / 0.219 | 0.2280 | 0.1516 | 0.0860 | 1.54 |
<!-- end -->

Current uses a stock spring and sets cable length to maintain preload.
The longer-eye trials start from the hypothetical datum fit
and increase radius by 25%. The second also reduces phase by a third.
Rate only raises the fitted stiffness by 50%. The last trial halves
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
Each pair is lift / crank. The calculation sweeps each drive's simulated angle
range in 1° steps with a neutral wrist, ignoring collisions and cable friction.

<!-- benchmark springs -->
| Layout | Post mm | Rates N/m | Cables mm | Crank eye ° | Worst residual N·m |
|---|---:|---:|---:|---:|---:|
| Standard | 130 | 1559.000 / 1349.000 | 421.000 / 504.500 | 39.86 | 3.314 / 1.152 |
| Rear as drawn | 130 | 1559.000 / 1349.000 | 421.000 / 504.500 | 39.86 | 0.815 / 0.820 |
| Rear retuned | 130 | 1288.765 / 417.246 | 407.669 / 452.363 | 54.93 | 0.057 / 0.006 |
<!-- end -->

On Standard the bank adds lift load and counterweights the hand about
the elbow. With the forearm horizontal, minimum crank assistance exceeds
empty demand by 0.74 N·m. See [balance](hardware/balance.md#balance-and-adjustment).

The hypothetical empty-hand retune starts with least-squares spring curves
fitted to the original bare linkage with the solid roll shaft. It scales each force curve by the change
in gravity amplitude and rotates the crank eye to match the new first moment.
It requires different springs, cable lengths and anchor geometry. Fit,
tension limits and clearances remain unverified.

### Automatic spring sizing for Standard

The search uses the empty two-finger assembly at neutral wrist, including
the actuator bank. Each row is the best passing trial for one catalog
spring on one axis. Lower remaining torque ranks first. Each trial allows
the guide to settle independently at each angle. The residual is the
largest absolute motor torque still required with nominal spring properties.
Margin is the continuous motor budget left after that effort. A negative
value rules out continuous holding at some poses. The search leaves
installed springs and purchase quantities unchanged.

<!-- benchmark auto-springs -->
| Axis | Part | Eye mm / ° | Cable mm | Guide mm | Peak N | Screw N·m | Remaining N·m | Margin N·m |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| Lift | LE125JK09M | 74.1 / 0.00 | 432 | 130–135 | 264.1 | 0.166 | 2.034 | +5.466 |
| Lift | LE093G11M | 57 / 0.00 | 476 | 130–135 | 177.5 | 0.122 | 7.094 | +0.406 |
| Crank | LE093G11M | 28 / 73.60 | 514 | 130–199.5 | 128.2 | 0.181 | 0.006 | +7.494 |
| Crank | LE125JK09M | 28 / 65.17 | 489 | 130–175 | 138.2 | 0.155 | 0.306 | +7.194 |
<!-- end -->

Peak force and screw torque include catalog rate and free-length tolerances
at nominal initial tension. The [search method and limits](hardware/balance.md#automatic-spring-sizing)
describe the clearance, preload and travel checks.

**Spring targets for sourcing.** At the installed radius and datum height,
fit a linear pull curve to the gravity moment, allowing the eye phase to
change freely. Force spans the required working stroke. A negative rod
gap means the ideal crank eye collides with the linkage. These targets
would require a fresh layout and load check before use.

<!-- benchmark spring-targets -->
| Axis | Eye mm / ° | Rate N/mm | Stroke mm | Force N | A rod gap mm |
|---|---:|---:|---:|---:|---:|
| Lift | 57 / 0.00 | 1.815 | 92.3 | 135.1–302.6 | — |
| Crank | 35 / 73.60 | 0.428 | 52.9 | 40.8–63.4 | -4.54 |
<!-- end -->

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
| Lift | 7.500 | 22.000 | 17.979 |
| Crank | 7.500 | 22.000 | 9.927 |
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
| 0 | 0.000 | -0.525 | -0.324 | -0.041 | 0.048 | 0.000 | Lift 7% |
| 0.5 | 0.000 | 1.101 | 1.967 | -0.041 | 0.784 | 0.000 | Wrist pitch 40% |
| 1 | 0.000 | 3.493 | 5.268 | -0.041 | 1.519 | 0.000 | Wrist pitch 77% |
| 1.5 | 0.000 | 5.886 | 8.569 | -0.041 | 2.255 | 0.000 | Wrist pitch 115% |
| 2.5 | 0.000 | 10.670 | 15.171 | -0.041 | 3.727 | 0.000 | Crank 202% |
<!-- end -->

Each column below gives the centred payload in **kg** at which that drive alone
reaches its rated torque in this pose. The smallest is the first constraint.
“Over empty” means the unloaded arm already exceeds that drive’s budget.

<!-- benchmark capacity -->
| Extended | Lift | Crank | Wrist pitch |
|---|---:|---:|---:|
| Unassisted | Over empty | 0.970 | 1.301 |
| Fixed | 1.677 | 1.185 | 1.301 |
| Active | 1.837 | 1.338 | 1.301 |
<!-- end -->

### Same arm with and without assistance

Each pair is lift / crank in N·m. The shared point is 600 mm forward and 300 mm
above the base origin, elbow up. Wrist joints stay at zero, so tool orientation
differs across arms. The springs have no direct effect on wrist torque.

<!-- benchmark comparison -->
| Pose | kg | Unassisted | Fixed | Active | Wrist pitch |
|---|---:|---:|---:|---:|---:|
| Extended | 0 | 9.188 / 1.093 | -0.525 / -0.324 | -0.525 / -0.324 | 0.048 |
| Extended | 0.5 | 11.580 / 4.394 | 1.867 / 2.977 | 1.101 / 1.967 | 0.784 |
| Extended | 1 | 13.972 / 7.695 | 4.260 / 6.278 | 3.493 / 5.268 | 1.519 |
| Extended | 1.5 | 16.365 / 10.996 | 6.652 / 9.579 | 5.886 / 8.569 | 2.255 |
| Extended | 2.5 | 21.149 / 17.598 | 11.436 / 16.181 | 10.670 / 15.171 | 3.727 |
| Shared point | 0 | 0.087 / 1.831 | 0.004 / -0.766 | 0.002 / -0.766 | 0.037 |
| Shared point | 0.5 | 0.109 / 4.751 | 0.027 / 2.154 | 0.025 / 0.875 | 0.607 |
| Shared point | 1 | 0.132 / 7.672 | 0.049 / 5.075 | 0.047 / 3.796 | 1.177 |
| Shared point | 1.5 | 0.154 / 10.592 | 0.072 / 7.995 | 0.070 / 6.716 | 1.747 |
| Shared point | 2.5 | 0.199 / 16.433 | 0.117 / 13.836 | 0.115 / 12.557 | 2.887 |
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
| Rear | 1161 | 8.019 | 7.481 | 2.872 | 1.529 |
| Standard | 1177 | 8.721 | 8.183 | 3.574 | 2.218 |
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
| Rear | 0.712 / 0.762 / 0.116 | 2.059 / 2.180 / 0.583 | 0.154 / 0.756 / 0.116 |
| Standard | 0.882 / 0.972 / 0.130 | 2.267 / 2.422 / 0.591 | 0.169 / 1.044 / 0.130 |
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
| Rear | 89.48 / 128.70 | 1.841 / 0.384 / 0.992 |
| Standard | 87.74 / 126.83 | 2.426 / 0.405 / 1.506 |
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

# Compact shoulder, counterbalance and stops

The default [split arm](split.md#fixed-gravity-springs) uses fixed
pulleys and a 1:1 belt for forearm assistance. The adjustable frame
below is the Standard study. Its historical two-guide calculations
predate the [shared capstans](elbow.md). Only lift is active on Standard.

**Prototype. Hold fabrication and powered testing.** Joint travel limits are virtual.
No impact capacity, spring rating or safe speed has been verified.

`uv run main cad` generates the shared assembly script, DXFs and BOM.

## Automatic adjustment in the simulator

This reference study has both spring guides engaged. The installed arm
has both disengaged. The reference physics model starts both guides
at 130 mm and trims lift. Use `--payload 1` for a 1 kg fingertip load.
For fixed targets use `--balance-mm 155 150` (lift and crank, mm above the
shoulder) or call `ArmSim.set_balance(lift_mm, crank_mm)` during a run.
Both disable automatic adjustment and respect the same travel and drive
limits. Kinematic mode has no motor effort and defaults to the datum.

Each guide averages 120 ms of sustained signed motor torque after the
motor limits. Positive crank elevation opposes the elbow motor direction.
The controller samples spring torque on either side of the current height
and commands half the height change predicted to remove the mean effort.
It pauses above 0.25 rad/s on that axis, below 2 N·m/m of leverage or
within 0.10 N·m of zero effort. Unloading can reverse the adjustment.
Sustained contact or pushing against a stop can also look like a payload.

Rerun shows the moving routes and logs each guide's `height_mm`, signed
`stepper_rpm`, required shaft torque `stepper_Nm` and `stepper_limited`
(1 when the torque curve slows or stalls the drive). `raise_Nm` always
reports the raising requirement. `ideal_Nm` is the gravity demand at the
current pose of the three-finger model, including the configured payload.
`residual_Nm` subtracts the current spring assistance. The [turret
controller](../src/robot/robots/damping.md) requests this difference even
at zero position error. The crank motor turns opposite to positive
elevation. Use `torque/shoulder_lift` and `torque/elbow_flex` for actual
motor effort after feedback and limits.

At the center command with the empty hand, the lift guide reaches
160 mm and the motor still supplies about 3.04 N·m in Featherstone.
The same pose with a 1 kg thumb payload takes about 7.05 N·m after
1.5 s, below the 7.5 N·m continuous budget. Tracking a command in
simulation does not establish sustained holding capacity.

## Automatic spring sizing

`mise run benchmark` regenerates the [Standard spring
screen](../BENCHMARK.md#automatic-spring-sizing-for-standard) from the
mounted two-finger model. It uses the lift first moment and both forearm
first moments, including the bank. The crank eye's ideal angle follows
the direction of that moment. The search tries five angles from the
installed phase toward the ideal and scales each eye radius using
`balance.trial_scales`. It accounts for changes to the strap and crank
masses.

Each axis keeps its lower stop and searches upper stops through the
mount travel, including the installed limit. Guide and cable increments
come from `trial_guide_step` and `trial_cable_step`. For each catalog spring
and eye, the shortest cable path must preload even the longest free
spring. The longest path must respect stock length, return clearance
and the short, stiff spring's force rating. Initial tension is nominal.
The screw must stay below stall at both tension extremes. The search
screens moving cables, rods, springs, slides and the rolling bank using
the existing clearance sweeps and `trial_gap`.

The score uses the closest achievable nominal assistance at each angle
over the guide sweep, sampled at the guide increment and at most 1° of
arm travel. It includes vertical eye positions for extension extrema.
The guides may settle between poses. The search keeps the lowest-error
cable for each upper stop before clearance checks, breaking ties between
routes by screw torque. It reports the best surviving route per part.
It can miss a usable setting between samples or a second cable choice.
The sourcing targets fit torque by least squares at the installed radius
and datum, without stock or interference constraints.

Treat trials as independent studies. Recheck the combined design,
spring tolerances, stop contact, structural loads and hardware before
adopting any result. The simulation uses the installed hardware.

## Why the guides are upright

We compared the same slide assembly rotated about the datum front pulley.
Leaning 30° back to follow the former 120° lift line moves the return
from 138 to 183 mm aft and the motor centre from 96 mm aft to 10 mm
forward, inside the U. Even 18° puts the motor centre only 33 mm aft.
At 30° the lift spring would contribute about 1.35 N·m at vertical at
the high setting. The motor interference drove the decision.

Keep the guides upright and incline the forward edge of the frame along
the raised arm. Two cut 4 mm aluminium webs fit in the 15.4 mm gap between
the motors. They support the returns and tie the guides together. Four triangular cutouts per web save weight.
The 6.35 mm deck reaches 176.6 mm aft. The fixed return sits 270 mm
above the shoulder, 160 mm back to the spring centreline. Keep the
guide hardware narrow where it passes between tube and rods. Only the
rear coils have room for the wider stock diameters. No separate outboard
pan bearing is assumed. Verify the added overturning load on the pan drive.

## Assembly and sourcing

- The [pan platform](lift-study.md#slot-6-bench-platform) uses 2040 rails
  bolted down from below. Confirm the motor rear mounting face, driver
  clearance and bench anchors before cutting.
  The deck ends at the forward edge of the U.
- Sandwich the deck between the boss and the U with six M3×16 screws and
  1 mm of washers each. Nominal engagement is 3.887 mm. Verify thread depth,
  pan bearing moment capacity and clamp slip. The shoulder axis is 221.20 mm above the bench.
- Bend the four identical web angles at the marked
  lines. Pair the web plates and fasten the toe through both the U floor
  and the deck. Fasten the heel through the deck beside the spring feet.
  Verify small-flange bend feasibility,
  bolt access, tear-out, twist and out-of-plane stiffness with the cutter.
- Use 250 mm TR8×8 screws with stock ends. The 300 mm screws on hand are
  too long for the diagonal cables. Keep them intact if buying short units.
  Motors have provisional 42×42×48 mm envelopes and a 31 mm rear pattern.
  Verify actual guide shoe, nut and stepper interfaces before cutting.
  The cheek assumes 18 mm horizontal M3 pairs, a 12 mm wide sliding assembly
  and Ø20 pitch sheaves on M4 × 20 socket head axles with nylocs. A Ø20
  sheave cannot house a 625 (16 mm OD), so the sheaves stay on plain bolts.
  The deck, angle and web bolts are kit socket heads sized on the modelled
  stacks: M3 × 10 stepper feet (estimated 4.5 mm flange thread), M4 × 16
  rear angle feet, M4 × 20 brace feet, web ties and sheave axles. Only the
  two guide ties and the shared return axle wait for the guide brackets.
  Those are targets, not sourced parts.
  Check the cantilever axle and guide moment at peak pull and the fastener
  heads behind the moving cheeks. The adjusters need thrust bearings,
  positive locking against backdrive, end switches and travel stops.
- Extend the lift strap to 57 mm and put the crank eye at 35 mm and 39.86°.
  The phase was set on the bare linkage. The shorter radius keeps the eye
  clear of the A rod by an estimated 10.85 mm.
  Finish the three negative strap pilots to Ø2.5 mm and tap
  M3 × 0.5 through. M3 × 55 screws reach 4.2 mm into the 6.35 mm strap,
  leaving 2.15 mm to its rear face. CAD ends the visible shank at the
  tapped face and includes the hidden thread mass, as for the fork core.
  **Hold preload** until usable engagement after chamfer and runout,
  aluminium stripping strength, retention and tube crush are verified.
  One diameter of nominal engagement is only a geometry check. The 2 mm lines run at ±28.7 mm. Verify cable guards,
  bend life, terminations and the crank clevis. Contain broken springs.
- New custom parts are cut or bent sheet. The inherited linkage still has
  supplier finishing, bearing fits and tapped rod ends. See [elbow.md](elbow.md).

## Balance and adjustment

The front pulley follows the nut. The fixed return directs the line
down to the spring. The incoming tangent, two wraps, common tangent and
drop to the foot less the working line length give the eye separation.
Below free length the line goes slack. The model assumes rigid supports
and frictionless pulleys. Values below include the mid-stroke actuator bank.

The [McMaster hook-end spring steel list](../src/robot/arm/mcmaster-extension.tsv)
is a user-supplied snapshot of 168 parts. Lengths include hooks. The first
four columns are free length, OD, wire diameter and maximum length.
Forces are in lbf and the rate carries its own denominator. Prices are
USD per pack at the time of the snapshot. Use `catalog.hook_springs()` for SI
values. Keep the source rows intact, including questionable rates such as
5667N325 (0.5 lbf/in does not reproduce the stated end load). Confirm
force curves, hook geometry and ratings before qualifying a new part.
Only entries with mass and tolerance assumptions in `catalog.toml` feed
the automatic sizing study.

Matching the former Lee free lengths and ODs to 0.01 mm and requiring at
least their load ratings and installed maximum lengths leaves one match
each. 5667N328 matches LE125JK09M to rounding in rate and initial pull.
5667N15 replaces LE093G11M with 10.35% more stiffness. The archived datum
studies offset the reference cable by the change in initial force divided
by the reference rate to preserve their original force curves.

| Linkage study, one extension spring per axis | [Lift 5667N328](https://www.mcmaster.com/5667N328/) | [Crank 5667N15](https://www.mcmaster.com/5667N15/) |
|---|---:|---:|
| OD × free length, mm | 28.575 × 177.8 | 19.05 × 152.4 |
| Rate, N/mm | 1.559 | 1.489 |
| Initial tension, N | 24.510 | 16.503 |
| Catalog maximum length, mm | 337.57 | 264.41 |
| Catalog maximum load, N | 272.45 | 183.31 |
| Nominal working line, mm | 423 | 506.5 |
| Guide heights, mm | 130–160 | 130–199 |
| Modeled eye separation, mm | 217.9–319.1 | 156.4–249.9 |
| Modeled pull, N | 87.0–244.7 | 22.5–161.6 |
| Peak raising thrust, N | 87 | 89 |
| Peak motor torque at 50% efficiency, N·m | 0.221 | 0.228 |
| Peak unloaded error at datum, N·m | 3.489 | 1.163 |
| Best fit at maximum height relative to gravity | 79% | 172% |

The nominal crank offers 1.45–2.57 N·m with the forearm horizontal.
Empty demand there is 0.55 N·m with the bank counterweight. At maximum
height, crank assistance differs from the 172% scale fit by up to
1.87 N·m and from gravity by up to 2.54 N·m. Horizontal lift needs
13.60 N·m and receives at most 11.12 N·m. Guide travel alone cannot
balance the empty arm. Current Standard has only the lift takeoff.
See [Split](split.md#fixed-gravity-springs) for the fixed three-coil design.

**HOLD.** The list gives no tolerances. Retain the previous ±2.36 / ±3.05 mm
free-length and ±10% rate assumptions for screening only. Adding 2 mm to
each working line keeps the short, stiff estimates at 270.77 / 181.08 N
with nominal initial tension. Use measured free length, initial tension
and rate with `balance.cable_allowance` and check preload at both stops.
There is 9.4 mm above the nominal lift eye. Keep the adjuster outside the
sheave path.

These are static catalog limits. Obtain cyclic travel and hook ratings,
confirm tolerances and check spring containment before operating. Check
the drive and support loads after any substitution. The 8 mm lead and
300 rpm ceiling give at most 40 mm/s, at least 0.75 and 1.73 s end to end.

The [catalog](../src/robot/arm/catalog.toml) uses an **estimated** stepper
curve of 0.45 N·m at stall, 0.25 N·m at 300 rpm and zero at 600 rpm.
The simulator interpolates the maximum sustainable rpm at the current
screw load, stopping at stall. Raising divides ideal screw torque by
50% efficiency. Holding and assisted lowering assume the same efficiency
in reverse and multiply ideal torque by 50%. This quasi-static model
assumes the guide stays put on overload and omits acceleration, lost
steps and uncontrolled backdrive. Verify the curve with the actual
motor, driver, supply and screw before relying on these figures.

Peak estimated lift return moment about the rear web edge is 75 N·m.
Spring masses of 220 and 95 g are estimates. Verify frame stiffness
and pan inertia with purchased parts.

CAD shows zero-angle hardware envelopes. The straight assembly reference
is outside elbow travel, so use the simulator for working poses. The
simulator lumps slider mass at the guide and spring mass at its foot.
Moving lines are visual and do not collide in Newton.

## Independent stops

**The arm has no physical pan, lift, elbow or crank end stops.** The
simulator retains the existing command margins, virtual cushions and
solver limits. Design overtravel protection into the load-bearing geometry
and verify it before powered operation. Keep pan wiring inside the allowed
travel. The lower crank limit protects the outer rod eye from the turret neck.
On [Split](split.md#fixed-gravity-springs) it keeps the forearm spring cable
off the lift spacers instead; the value is the same −98°.

| Coordinate | Command limits | Simulated limits |
|---|---:|---:|
| Pan | ±144° | ±148° |
| Lift | −26° to 105° | −29° to 108° |
| Elbow flexion | 18° to 174° | 16° to 176° |
| Crank (lift minus flexion) | ≥−95° | ≥−98° |

The virtual cushions use a lumped spring of 100 N/mm and compression
damping of 500 N·s/m. The independent solver limits can still overshoot
during impacts. Slide travel and the tendon bank's captive plungers have
separate limits.

### Impact sizing

A 4° grid of the earlier 146 mm offset model at neutral wrist, using the diagonal of
the joint inertia matrix with other joints held, gave the following
approximate maxima. The crank column assumes lift held. It has the same
inertia as flexion under that assumption.

| Axis | Empty kg·m² | Loaded kg·m² (1 kg) | Loaded at 3 rad/s | Mean force over stroke |
|---|---:|---:|---:|---:|
| Pan | 1.05 | 2.44 | 11.0 J | 3.66 kN |
| Lift | 1.04 | 2.44 | 11.0 J | 3.65 kN |
| Crank | 0.15 | 0.62 | 2.8 J | 0.93 kN |
| Elbow | 0.15 | 0.62 | 2.8 J | 4.66 kN |

Use half the inertia times speed squared, plus applied torque times
stopping angle. These examples omit motor work, gravity and coupled motion.
Peak loads can be higher. The simulated spring term stores only 0.45 J at
3 mm and 0.018 J at the elbow's 0.6 mm. At an illustrative 300 N mean
resisting force the loaded lift would need 37 mm at 3 rad/s.
**A runaway impact could break the assembly.** Before powered operation, establish independent
overspeed and end switches, braking and power-loss support. Verify stopping
distance at maximum payload and simultaneous motion. Provide longer rated
absorbers if the residual energy exceeds the tested capacity. Guard the
sweep, test with a restrained fixture and provide a supported park pose.

## Scope of checks

The CAD command runs [linkage checks](elbow.md), local cable screens and
a combined lift/fold grid at 1° with slide intervals ≤5 mm. Each diagonal
is swept independently. The outer bank cylinder bounds every roll. A box
encloses all hand orientations through the guide transition. At 154° and
beyond, the hand and yoke checks against the base assume the [guided
pose](roll.md#close-in-work). Pan rotates the linkage and frame together.
Sampled gaps include 6.12 mm from the rods to the deck,
3.17 mm from cheek to spring and 2.30 mm axially from crank line to strap
(4.45 mm to the recessed screw tips).
These checks omit tolerances, cable sag, fastener detail, deflection,
environment contact and general self-collision. Recheck with purchased parts.

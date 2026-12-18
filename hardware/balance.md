# Compact shoulder, counterbalance and stops

**Prototype. Hold fabrication and powered testing.** The geometry establishes
nominal travel. No impact capacity, spring rating or safe speed has been verified.

`uv run main cad` generates the shared assembly script, DXFs and BOM.

## Automatic adjustment in the simulator

With physics, `uv run main sim --robot arm` starts both guides at 130 mm
and trims them independently. Use `--payload 1` for a 1 kg fingertip load.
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
masses. A crank must still have a tangent for the stop face.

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
the motors. They support the returns, tie the guides together and take
the upper lift stop into the U. Four triangular cutouts per web save weight.
The 6.35 mm deck reaches 176.6 mm aft. The fixed return sits 270 mm
above the shoulder, 160 mm back to the spring centreline. Keep the
guide hardware narrow where it passes between tube and rods. Only the
rear coils have room for the wider stock diameters. No separate outboard
pan bearing is assumed. Verify the added overturning load on the pan drive.

## Assembly and sourcing

- The ground disc carries four stacked pan stop plates. Confirm the actual
  motor rear mounting face, driver clearance and bench pattern before adding
  the mounting holes. Fit the three moving plates under the deck at 27° to
  clear the lower lift stop feet. Keep the fasteners out of the swept volume.
- Sandwich the deck between the boss and the U with six M3×16 screws and
  1 mm of washers each. Nominal engagement is 3.887 mm. Verify thread depth,
  pan bearing moment capacity and clamp slip. The shoulder axis is 124.85 mm up.
- Bend the six identical web angles and one wider crank angle at the marked
  lines. Pair the web plates and fasten the toe through both the U floor
  and the deck. Fasten the heel through the deck beside the spring feet.
  The remaining pair of small angles flank the lower lift chock. The wide
  angle mounts the crank chock inboard. Verify small-flange bend feasibility,
  bolt access, tear-out, twist and out-of-plane stiffness with the cutter.
- Use 250 mm TR8×8 screws with stock ends. The 300 mm screws on hand are
  too long for the diagonal cables. Keep them intact if buying short units.
  Motors have provisional 42×42×48 mm envelopes and a 31 mm rear pattern.
  Verify actual guide shoe, nut and stepper interfaces before cutting.
  The cheek assumes 18 mm horizontal M3 pairs, a 12 mm wide sliding assembly
  and Ø20 pitch sheaves with M4 axles. Those are targets, not sourced parts.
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

| One music-wire extension spring per axis | [Lift LE125JK09M](https://www.leespring.com/node/265701) | [Crank LE093G11M](https://www.leespring.com/node/263321) |
|---|---:|---:|
| Lee Spring OD × free length, mm | 28.58 × 177.8 | 19.05 × 152.4 |
| Rate, N/mm | 1.559 | 1.349 |
| Initial tension, N | 24.510 | 15.569 |
| Catalog maximum length, mm | 332.16 | 272.80 |
| Catalog maximum load, N | 265.11 | 177.93 |
| Nominal working line, mm | 421 | 504.5 |
| Guide heights, mm | 130–160 | 130–199 |
| Modeled eye separation, mm | 219.9–321.1 | 158.4–251.9 |
| Modeled pull, N | 90.2–247.9 | 23.7–149.7 |
| Peak raising thrust, N | 88 | 83 |
| Peak motor torque at 50% efficiency, N·m | 0.224 | 0.211 |
| Peak unloaded error at datum, N·m | 2.983 | 1.214 |
| Best fit at maximum height relative to gravity | 83% | 152% |

The lift spring would apply too much initial force at the crank's short
setting. The crank spring cannot supply the lift load. Two parallel
[LEM200HB04M](https://www.leespring.com/node/274201) springs nearly match
the earlier 1.005 N/mm target but give only 214 N combined catalog capacity
and need a spreader for two Ø22 bodies. Separate single springs keep the
anchors in their existing lanes. See the [crank study](../BENCHMARK.md#crank-spring-sizing)
for adjustment under load. The nominal crank offers 1.42–2.43 N·m with
the forearm horizontal. Empty demand there is 0.68 N·m with the
bank counterweight. The crank gravity phase has shifted to 71.15° while
the eye stays at 39.86°. At maximum height, crank assistance differs from
the 152% scale fit by up to 1.67 N·m and from gravity by up to 2.09 N·m.
Horizontal lift needs 13.27 N·m and receives at most 11.29 N·m from the
spring. Guide travel alone cannot balance
the empty arm. Revisit spring sizing and eye geometry before fabrication.

**Allow line adjustment before ordering fixed terminations.** At the short
free-length tolerance (−2.36 / −3.05 mm) and +10% rate, nominal initial
tension gives 274.3 / 167.7 N. The lift exceeds its rating. In that case,
15.4 mm extra working line restores nominal peak lift force. Reserve at
least 16 mm of adjustable length plus termination stock. The actual
correction depends on the measured spring. Use the measured free length,
initial tension and rate with `balance.cable_allowance`, check both stops,
and rerun the balance sweep with the measured values. A longer cable
reduces assistance throughout travel. Check minimum tension at the low
stop and clearance for the termination at the return. Only 7.4 mm remains
above the nominal lift eye. Keep the adjuster outside the sheave path.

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

Peak estimated lift return moment about the rear web edge is 76 N·m.
Spring masses of 220 and 95 g are estimates. Verify frame stiffness
and pan inertia with purchased parts.

CAD shows zero-angle hardware envelopes. The straight assembly reference
is outside elbow travel, so use the simulator for working poses. The
simulator lumps slider mass at the guide and spring mass at its foot.
Moving lines are visual and do not collide in Newton.

## Independent stops

| Coordinate | Command limits | Metal limits | Contact radii |
|---|---:|---:|---:|
| Pan | ±144° | ±148° | 52–78 mm |
| Lift | −26° to 105° | −29° to 108° | 82–100 mm |
| Elbow flexion | 18° to 174° | 16° to 176° (virtual only) | no physical stop |
| Crank (lift minus flexion) | ≥−95° | ≥−98° | 73–86 mm |

The lower crank stop prevents the outer rod eye reaching the turret neck.
The moving split collar bears against the centre webs or lower chocks.
Verify collar availability, slip and local tube ovalisation. Only on the alternate stopped fork, two
dogs land against the flared fixed ears. Both must seat together. Fit the
through ties with spacing sleeves and verify nut and head clearance to rods.
Keep the pan wiring inside its travel allowance.

Bond microcellular urethane to the inner half of each stop face. Leave
the other half bare. Use a 3 mm cut recess with a 6 mm strip at pan,
lift and crank. The alternate elbow uses a 0.6 mm recess and a 1.2 mm strip. At
18 mm radius the first corner contacts about 1.91° before metal. That
leaves only 0.09° nominal margin at the command limit. Confirm the strip, adhesive
and shallow laser-cut step on a coupon. Calibrate each stop and reduce the
command if tolerances eat that margin. The metal limits
remain with the pads missing. The simulator uses a lumped spring of
100 N/mm and compression damping of 500 N·s/m per stop. These estimates
need measurements. Limit commands before first corner contact. The solver's
separate joint limits can still overshoot during impacts.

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
Peak loads can be higher. The estimated spring term stores only 0.45 J at
3 mm and 0.018 J at the elbow's 0.6 mm. At an illustrative 300 N mean
resisting force the loaded lift would need 37 mm at 3 rad/s.
**These are low-speed cushions. A runaway impact
could break the assembly.** Before powered operation, establish independent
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
The tests intersect cut meshes on either side of each metal stop.
These checks omit tolerances, cable sag, fastener detail, deflection,
environment contact and general self-collision. Recheck with purchased parts.

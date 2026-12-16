# Compact shoulder, counterbalance and stops

**Prototype. Hold fabrication and powered testing.** The geometry establishes
nominal travel. No impact capacity, spring rating or safe speed has been verified.

`uv run main cad` generates the shared assembly script, DXFs and BOM.

## Automatic adjustment in the simulator

With physics, `uv run main sim --robot arm` starts both guides at 135 mm
and trims them independently. Use `--payload 1` for a 1 kg fingertip load.
For fixed targets use `--balance-mm 180 150` (lift and crank, mm above the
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
reports the raising requirement. `residual_Nm` compares the spring with
unloaded neutral-wrist gravity. Use `torque/shoulder_lift` and
`torque/elbow_flex` for actual motor effort.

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
The 6.35 mm deck reaches 165 mm aft, down from 237 mm. The highest edge is
395 mm above the bench datum, down from 465 mm. The frame, slides and
pitch stop blocks weigh about 2.57 kg centred 99 mm aft. Their static
weight moment is about 2.5 N·m, previously 3.94 N·m. The whole rotating
assembly model including links is about 7.60 kg. Fasteners, drivers and
wiring are incomplete. No separate outboard pan bearing is assumed.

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
- Extend the lift strap to 72 mm and put the crank eye at 38 mm and 46.43°.
  The phase follows the mounted assembly. The shorter radius keeps the eye
  clear of the A rod by an estimated 4.23 mm.
  Use M3×55 clamp screws with thin flange barrel nuts in the negative strap.
  Confirm 6 mm sleeves, flange height ≤1 mm, thread engagement, retention
  and tube crush. The 2 mm lines run at ±28.7 mm. Verify cable guards,
  bend life, terminations and the crank clevis. Contain broken springs.
- New custom parts are cut or bent sheet. The inherited linkage still has
  supplier finishing, bearing fits and tapped rod ends. See [elbow.md](elbow.md).

## Balance and adjustment

The front pulley follows the nut. A fixed return directs the line down to
the spring anchored 148 mm aft. Length is the sum of the incoming tangent,
both wraps, the common tangent and the drop to the foot, less the line
length. The initial tension is 8 N and the line goes slack below free length.
The force model assumes frictionless pulleys and rigid supports.

| Model target | Lift | Crank |
|---|---:|---:|
| Rate in N/mm | 1.110 | 1.6614 |
| Free eye separation in mm | 90 | 100 |
| Working cable length in mm | 454.33 | 530.28 |
| Peak pull over working range in N | 230 | 177 |
| Peak raising thrust in N | 125 | 101 |
| Peak motor torque at 50% efficiency in N·m | 0.317 | 0.257 |
| Peak unloaded error at datum in N·m | <0.08 | <0.87 |
| Best fit at 199 mm relative to gravity | 119% | 160% |

These estimates use the standard arm. The [residual curves](vertical-balance.plot.json)
compare the 135 and 199 mm settings with 100% and 120% of neutral-wrist
unloaded gravity respectively. The crank's 160% fit averages over angle.
It misses by up to 0.84 N·m even against that scaled target.

The [crank sizing study](../BENCHMARK.md#crank-spring-sizing) trades passive
balance for more adjustment under load. With the forearm horizontal, the
crank spring supplies 1.21–2.48 N·m. Empty balance needs 1.96 N·m, near
174 mm guide height. At some downward angles even the lowest setting
overcompensates, so the motor has to push back. Moving the guide takes
time after a pickup or release. More steady torque margin alone does
not establish faster settling or better disturbance rejection.

Guide heights are
130–199 mm above the pivot. The 8 mm lead and 300 rpm command ceiling
give at most 40 mm/s, at least 1.73 seconds end to end.

The [catalog](../src/robot/arm/catalog.toml) uses an **estimated** stepper
curve of 0.45 N·m at stall, 0.25 N·m at 300 rpm and zero at 600 rpm.
The simulator interpolates the maximum sustainable rpm at the current
screw load, stopping at stall. Raising divides ideal screw torque by
50% efficiency. Holding and assisted lowering assume the same efficiency
in reverse and multiply ideal torque by 50%. This quasi-static model
assumes the guide stays put on overload and omits acceleration, lost
steps and uncontrolled backdrive. Verify the curve with the actual
motor, driver, supply and screw before relying on these figures.

The peak crank raising torque slightly exceeds the 300 rpm estimate.
The model slows the screw to about 289 rpm there. The crank spring spans
104–201 mm eye to eye. Its minimum extension leaves only about 4 mm
before slack, including all cable and termination tolerances. Verify that
a spring within the assumed 12 mm diameter and 40 g mass can sustain the
stroke and peak load.

Peak lift return moment about the
rear web edge is about 77 N·m. The lift spring reaches about 290 mm long
in a 12 mm envelope. Confirm allowable extension, fatigue, preload and
hook strength before committing to this arrangement. The assisting moments
are independent. A payload does not scale them equally.

CAD shows zero-angle hardware envelopes. The straight assembly reference
is outside elbow travel, so use the simulator for working poses. The
simulator lumps slider mass at the guide and spring mass at its foot.
Moving lines are visual and do not collide in Newton.

## Independent stops

| Coordinate | Command limits | Metal limits | Contact radii |
|---|---:|---:|---:|
| Pan | ±144° | ±148° | 52–78 mm |
| Lift | −26° to 105° | −29° to 108° | 82–100 mm |
| Elbow flexion | 17° to 180° | 15° to 182° (virtual only) | no physical stop |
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
leaves only 0.09° nominal margin at parallel. Confirm the strip, adhesive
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
is swept independently. Roll envelopes bound the servos. A box
encloses all hand orientations through the guide transition. At 160° and
beyond, the hand and yoke checks against the base assume the [guided
pose](roll.md#close-in-work). Pan rotates the linkage and frame together.
Sampled gaps include 5.82 mm from the rods to the deck,
1.44 mm from cheek to spring and just 1.3 mm axially at a barrel flange.
The tests intersect cut meshes on either side of each metal stop.
These checks omit tolerances, cable sag, fastener detail, deflection,
environment contact and general self-collision. Recheck with purchased parts.

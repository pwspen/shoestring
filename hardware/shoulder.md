# Shoulder mount load estimates

> The [shared capstan design](elbow.md) supersedes the bent U, crank and
> second spring in this study. Only lift receives spring assistance.
> The original frame calculations do not qualify the new carriers.

The one-piece U is 4.763 mm 5052-H32 with a 76 mm base and legs.
Each 52.7 mm radius motor pad blends into its leg with R6 fillets.
See the [stack](arm.md#brackets-and-assembly) and [travel limits](elbow.md#verification-and-limits).
The flat weighs about 342 g. The assembled model uses three flat faces
and approximates the two bends, so its mass is about 7 g higher.

These are static screening estimates. Assume E = 70 GPa, G = 26.3 GPa
and yield = 160 MPa for the sheet. Confirm the temper, bend direction,
inside radius and material certificate before relying on these figures.

## Bending of one leg

Model a straight cantilever from the top of the base to the motor axis,
L = 73.74 mm, breadth b = 76 mm and thickness t = 4.763 mm. Treating the
whole height as a uniform strip neglects the motor, the opening and
fasteners. Use section moduli tb²/6 = 4585 mm³ in the plane of the leg
and bt²/6 = 287 mm³ across it.

| Load on one leg | Nominal bending stress at root | Movement at motor axis |
|---|---:|---:|
| 22 N·m peak motor reaction in plane | 4.8 MPa | 0.005 mm |
| Add peak pan torque as a force couple across the legs | 7.5 MPa total | 0.007 mm total |
| Separate 50 N sideways push on one leg | 12.8 MPa | 0.139 mm |

The pan couple gives 22,000 / 128.84 = 171 N per leg, adding 12.59 N·m
at the root in the adverse direction. For an end moment M and a force F,
use (M + FL)/Z for stress and ML²/(2EI) + FL³/(3EI) for movement, with
I = tb³/12 or bt³/12 respectively for strong or weak bending.
The 50 N side load is a sensitivity case, roughly 5 kgf on one motor.
Combining the two bending directions at the worst corner gives about
20.4 MPa, **7.8× nominal margin to yield**. The 105.4 mm wide strip would
deflect 0.101 mm under the same 50 N. Verify stiffness against the
1.8 mm nominal radial gap between the outer rod eyes and the motor pads
with the complete U clamped to the pan boss.

## Twist of the base

The horizontal sheet also transmits motor reaction torque to the pan
mount. Approximate one half as a rectangular strip from the Ø50 boss edge
to the leg centre, about 39.4 mm, assuming full clamping over the boss.
For b/t ≈ 16, J ≈ bt³(1 − 0.63t/b)/3 = 2629 mm⁴.
Use TL/(GJ) for twist and (3 + 1.8t/b)T/(bt²) for peak shear.

| Torque through one half | Twist | Shear | Yield / (√3 × shear) |
|---|---:|---:|---:|
| 7.5 N·m continuous | 0.24° | 13.5 MPa | 6.8× |
| 22 N·m peak | 0.72° | 39.7 MPa | 2.3× |

Base twist deserves a bench check first. If effective restraint is only
at the centreline, the peak estimate rises to 1.17°. Measure movement
under known loads in both directions and check gaps with the real stack.
The strip models omit local stresses at holes, bends and fillets, mount
slip, bearing compliance, spring reactions, impacts and fatigue. They do
not establish a payload rating or the strength of the [fork pins](elbow.md#load-and-cost-estimates).

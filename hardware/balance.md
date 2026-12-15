# Adjustable gravity balance

This is a simulation prototype. The two 300 mm TR8×8 screws are on hand.
The motor envelope, guide, spring and pulley dimensions are estimates.
The production CAD, DXFs and BOM still describe the original assembly.

## Try the slides

```sh
uv run main sim --robot arm --no-leader --balance-mm 205 152
```

Both guides start 170.5 mm above the shoulder. The two arguments command lift
then crank, clipped independently. Omit the flag to keep the datum. For
experiments during a run, call `ArmSim.set_balance(lift_mm, crank_mm)`.
Kinematic mode moves the guides and reports geometry without applying forces.
Rerun draws lift in blue and crank in amber. Add the two series in
`residual_Nm` to a time plot to see how much torque is left for the motors
at neutral wrist, unloaded. Positive residual calls for more lifting torque.
Actual motor loads also include wrist motion, payload, dynamics and tracking.

## Attachment and packaging

- Insert a 6.35 mm aluminium plate between the pan boss and the U. The
  shoulder rises to 124.85 mm. Reuse the six M3 holes on the 25 mm circle.
  M3×16 through 1 mm of washers and 4.763 + 6.35 mm of plate gives 3.887 mm
  engagement in nominal 5 mm threads. Measure usable depth before assembly.
- Put both motors 126 mm aft on the same plate at y = ±28.7 mm. Each
  vertical TR8×8 has a guide 32 mm behind it. The estimated 42 × 42 × 48 mm
  motors assume 31 mm rear mounting patterns. Check the actual mounting face.
  A slim nut or custom slider must fit the 12 mm wide guide envelope.
- Fix each spring's lower eye 10 mm above the plate, 180 mm aft. The spring
  pulls down on the cable over a fixed return pulley 330 mm above the shoulder
  and 170 mm aft. The return sits on a 40 × 6.35 mm aluminium mast. The
  plate ends 237 mm aft. The return rim reaches 465 mm above the pan base.
- Only the front pulley travels with the nut. Both pitch radii are 10 mm.
  The front centre is 10 mm aft, making the tangent vertical through the
  pivot when the moving eye is directly above it. The diagonal cable passes
  over the screw tip. A fixed high return gives the spring room to extend
  and takes some of the vertical load off the screw.
- Extend the +y upper-arm strap to an eye 90 mm from the pivot. The 42 mm
  bolt route passes through the journal plate. The longer tab also cuts the
  nominal horizontal pull from about 180 to 92 N.
- Keep the −y crank hole at 60 mm and 15.92° above the forearm. Bring the
  eye inward from the crank face by 19.8 mm. The line would hit the current
  shoulder nuts. The prototype taps the −y strap and uses M3×55 screws
  with about 4.2 mm engagement. Verify retention and clamp strength.
- Run 2 mm lines at y = ±28.7 mm, between the straps and the inner rod pin
  heads. `clearance.balance_gaps` samples lift and flexion at 1° intervals
  at both limits and the datum. It checks the journal plate, bridge, cable
  lanes, crank eye versus inner rod, towers and spring travel. At their
  closest the diagonal cables clear the screw tips by 12.3 mm and the
  lift spring ends 11.5 mm below the return rim. The smallest screened
  gap is 2.3 mm beside the incoming lines. The old 42 mm route fails this check.
  These local checks omit flex, tolerances, fittings and general self-contact.
- **Deep fold can foul the diagonal cable.** At 120° lift, 175° flexion
  and zero forearm roll, `clearance.transfer_gap` gives 7.2 mm clearance
  at 170.5 mm but an 8.6 mm overlap with a forearm servo at 205 mm. At
  165° flexion and 249.5 mm the same check gives 10.2 mm clearance.
  These are individual poses. Map roll, joint and slide limits together
  before hardware use. The sim does not resolve cable contact.
- Keep the existing −47° hardware floor from [arm.md](arm.md). At that
  angle the tab clears the U by 15.9 mm. At the simulated −60° limit the
  new tab overlaps the U by 2.6 mm (`clearance.lift_tab_gap`). The tube
  already hits the base before that. The simulator allows those poses.

## Force model

The spring length equals the cable path from the moving eye to the fixed
foot minus the inextensible cable length. With equal pulleys the diagonal
span is the distance between centres. The two wraps sum to π minus the
incoming contact angle β. At front height h the span is
√(160² + (330 − h)²) mm. Raising the front pulley shortens this span,
so the spring extends less than it would with a moving rear pulley.

Below free length the line goes slack. Otherwise tension is initial tension
plus rate times extension. Torque about −y is x·Fz − z·Fx at the moving eye.
Kamino and LOX use the measured crank angle. Featherstone maps the crank
moment into equal and opposite lift and fold contributions. The model
assumes rigid supports and frictionless pulleys.

| Estimated quantity | Lift | Crank |
|---|---:|---:|
| Rate (N/mm) | 0.479 | 0.265 |
| Initial tension (N) | 8 | 8 |
| Free length (mm) | 110 | 125 |
| Cable length (mm) | 562.5 | 561.5 |
| Moving pulley height (mm) | 155–249.5 | 145–249.5 |
| Spring eye separation over full range (mm) | 170–377 | 198–357 |
| Peak tension at datum (N) | 121 | 61 |
| Peak tension over full range (N) | 136 | 69 |
| Peak screw thrust (N) | 75 | 40 |
| Estimated peak raising torque (N·m) | 0.19 | 0.10 |
| End-to-end time at 300 rpm (s) | 2.36 | 2.61 |

## How closely does it balance?

[Calculation across the joint ranges](vertical-balance.plot.json), using
the mounted closed linkage at neutral wrist, sampled every 0.1° for the
peaks below. The plot shows samples every 3°. Positive error calls for
additional lifting torque. The tree has a separate ideal reference because
it lumps part of the rod drive onto the turret.

| Height | Target as a fraction of unloaded gravity | Peak lift error | Peak crank error |
|---|---:|---:|---:|
| 170.5 mm | 100% | 0.031 N·m | 0.032 N·m |
| 249.5 mm | 120% | 0.479 N·m | 0.097 N·m |

A least-squares fit across elevation at the top setting gives 118.7% lift
and 120.2% crank. With the ribbed hand and fork ties the ideal crank phase
is 16.06°, 0.14° ahead of the 15.92° hole. The extra tension changes the
torque curve with angle.
A real payload changes the two gravity moments by different amounts, so the
120% comparison describes adjustment range only. Set the slides separately.

## Checks before building

1. At 8 mm/rev, 300 rpm gives 40 mm/s. A 16 mm nut and 12 mm end allowance
   each side leave 260 mm mechanical travel. The screw starts 30.5 mm below
   the pivot. Lower stops preserve cable wrap on the front pulleys (at least
   7.7° on lift and 16.8° on crank). Verify retention and fit end stops.
   The sim assumes the motor follows commands at constant speed and holds position.
2. The incoming strand pulls down on the carriage while the diagonal pulls
   up. Raising torque is net thrust × lead / (2π × efficiency), including
   carriage weight at 50% estimated efficiency. Check running torque at
   300 rpm, independent thrust support and screw stability. Assume backdrive
   on power loss. Peak frictionless reverse torques are about 0.095 and
   0.050 N·m. Provide a brake or positive lock before loading.
3. The fixed return now takes substantial load. At full assist the lift
   return sees about 121 N forward and 197 N downward, about 57 N·m at
   the mast foot. Rerun reports the static moment under `mast_Nm`. Check
   the base joint, mast bracing, guide side loads and deflection before
   trusting the clearances. The simulated assembly grows from about 4.27 to
   6.95 kg.
   Each 140 g carriage is lumped at the guide at datum and each 40 g
   spring at its fixed eye for inertia.
4. Verify spring force, fatigue and permissible extension with a supplier.
   In particular, the lift spring reaches 3.4 times its free length in
   a 12 mm outer envelope. These are design targets. Verify cable bend
   life, terminations, sheave supports and the crank eye clevis (about
   1.38 N·m bending at the plate). The drawn fittings are schematic.

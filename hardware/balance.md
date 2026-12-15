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
- Put the motors upright on the rotating plate, 275 mm aft and 53 mm each
  side of centre, with a parallel guide 32 mm behind each screw. The
  provisional 42 × 42 × 48 mm boxes assume rear mounting feet on 31 mm
  centres. Check the actual motor mounting face and provide brackets as needed.
  The guide takes side force and moment. The screw moves the nut vertically.
- A carriage carries a beam over the shoulder, a 10 mm pitch-radius pulley
  and the fixed spring eye 495 mm aft. The pulley centre is 10 mm aft so its
  vertical tangent passes through the pivot in side view. Pulling directly
  to the rear screw would introduce a large moment with the link vertical.
- Extend the +y upper-arm strap to an eye 90 mm from the pivot. The 42 mm
  bolt route passes through the journal plate. The longer tab also cuts the
  nominal horizontal pull from about 176 to 91 N.
- Keep the −y crank hole at 60 mm and 15.81° above the forearm. Bring the
  eye inward from the crank face by 19.8 mm. The line would hit the current
  shoulder nuts. The prototype taps the −y strap and uses M3×55 screws
  with about 4.2 mm engagement. Verify retention and clamp strength.
- Run 2 mm lines at y = ±28.7 mm, between the straps and the inner rod pin
  heads. `clearance.balance_gaps` samples lift and flexion at 1° intervals
  at both limits and the datum. It checks the journal plate, bridge, cable
  lanes, crank eye versus inner rod, spring tails and rear supports. Minimum
  screened clearance is 2.3 mm. The old 42 mm route fails this check.
  These local checks omit flex, tolerances, fittings and general self-contact.
- Keep the existing −47° hardware floor from [arm.md](arm.md). At that
  angle the tab clears the U by 15.9 mm. At the simulated −60° limit the
  new tab overlaps the U by 2.6 mm (`clearance.lift_tab_gap`). The tube
  already hits the base before that. The simulator allows those poses.

## Force model

The moving eye pulls a fixed length of cable around a frictionless pulley.
The spring runs from the cable end to the rear eye. Its length is the straight
tangent plus the changing pulley arc plus the horizontal run minus cable length.
Below free length the line goes slack. Otherwise tension is initial tension
plus rate times extension. Torque about −y is x·Fz − z·Fx at the moving eye.
Kamino and LOX use the measured crank angle. Featherstone maps the crank
moment into equal and opposite lift and fold contributions.

| Estimated quantity | Lift | Crank |
|---|---:|---:|
| Rate (N/mm) | 0.479 | 0.265 |
| Initial tension at 155 mm (N) | 15 | 20 |
| Cable length (mm) | 377 | 421.2 |
| Pulley height range (mm) | 135–249.5 | 145–249.5 |
| Spring eye separation over full range (mm) | 169–454 | 165–389 |
| Peak tension at datum (N) | 121 | 61 |
| Peak screw thrust over full range (N) | 159 | 84 |
| Estimated peak raising torque (N·m) | 0.41 | 0.21 |
| End-to-end time at 300 rpm (s) | 2.86 | 2.61 |

At the datum the sampled closed-model residual is below 0.05 N·m on each
axis. The reference uses the mounted masses, including the extended strap.
The tree has its own ideal reference because it lumps part of the rod drive
onto the turret. Both use the same physical spring settings.

## Checks before building

1. At 8 mm/rev, 300 rpm gives 40 mm/s. A 16 mm nut and 12 mm end allowance
   each side leave 260 mm mechanical travel. The screw starts 30.5 mm below
   the pivot. The lower working limits keep both springs tensioned. The sim
   assumes the motor follows commands at constant speed and holds position.
2. Raising torque is thrust × lead / (2π × efficiency), assuming 50% efficiency.
   Check **running torque at 300 rpm** at the actual current and voltage.
   Size separate thrust bearings and verify screw stability. Assume backdrive
   on power loss. Peak frictionless reverse torques are about 0.20 and
   0.11 N·m. Provide a brake or positive lock and end stops before loading.
3. The guide must react roughly 44 N·m from 159 N at a 275 mm offset.
   Check rail spacing, column stiffness, beam deflection, plate bending
   and pan bearing limits. The simulated assembly grows from about 4.27 to
   6.65 kg. Each 240 g carriage is lumped at the guide at datum for inertia.
4. Verify spring force, fatigue and permissible extension with a supplier.
   The 12 mm coil envelopes are packaging targets. Verify cable bend life,
   pulley bearings, terminations and tab stresses. In particular, 82 N on
   the offset crank eye gives about 1.6 N·m bending moment at the plate.
   Design a supported clevis before relying on the existing M3 hole.
   The drawn eyes, pulley supports and coils are schematic.

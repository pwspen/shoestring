# Two-loop wrist reference

For the three-line tilt wrist and independent fingers see the
[six-station bank study](bank.md#six-line-wrist-and-hand).

Two STS3215 servos near the elbow drive wrist pitch and wrist roll with two
independent 2 mm UHMWPE loops down the forearm tube. No gears: the roll loop
is routed around the pitch axis, which couples the two kinematically, and the
coupling is removed in software. The hand carries no motors, only the gripper.

An earlier version used a bevel differential (two input pulleys with bevels,
output bevel on the roll axis, pitch = mean, roll = difference). It summed
both servos for pitch but needed three bevel gears with shimmed lash and
shared one range budget between the axes. The tendon version below replaces
it; the bevel layout remains an option if roll range turns out insufficient.

## Layout

```
forearm tube ──► yoke ═╤════════ pitch axis ════════╤═
                       │ pitch drum (80 mm)         │ roll idlers (2× 625)
                       │     on the carrier         │   on the pitch axis
                       │          ┌─────────┐       │
                       │          │ carrier │─ roll drum (40 mm), hollow
                       │          └────┬────┘
                       │               │ hand (roll)
```

- The forearm tube ends in a **yoke**; a 5 mm pin clamped to the carrier
  turns in a 625 in each yoke arm and carries the **carrier** on the pitch
  axis (bearing rules in [arm.md](arm.md#bearings-and-pins)).
- **Pitch loop:** 40 mm pinion at the servo, 80 mm sector drum fixed to the
  carrier (2:1). Pitch ≈ ±82° for one servo turn, ≈ 2 N·m sustained.
- **Roll loop:** 40 mm pinion, two small idlers whose axles lie on the pitch
  axis (one per strand, on the yoke), 40 mm hollow drum on the roll shaft in
  the carrier (1:1). The Bowden passes through the hollow drum and roll shaft.
- All drums come from the standard capstan generator in [arm.md](arm.md).

## Kinematics

With servo pinion angles θP (pitch loop) and θR (roll loop), and r = 2 for
the pitch reduction:

- pitch φ = θP / r
- roll ψ = θR − φ (the roll strands wrap the pitch axis, so pitching the hand
  rolls it by the same angle; the sign depends on which side the strands
  pass and is fixed at build time)
- τ_pitch = r · τP, τ_roll = τR (no mixing)

The hub commands θR = ψ_target + φ. Roll range is ±165° less the current
pitch; pitch range does not depend on roll.

## Series springs and sensing

Springs at the servo end: horn → preloaded opposing spring pair → pinion
shaft on its own bearings → loop. An MT6701 across each spring gives τP and
τR. Cable preload is internal to each loop and does not appear in the
deflection. Optional joint-side MT6701s: a magnet on the end of the pitch
pin (it turns with the carrier) read from the yoke, and one on the roll
shaft, to bypass cable stretch.

## Backlash and compliance

No gears, so no backlash. Compliance is cable stretch (two 0.45 m strands
per loop, ≈ 20–40 N·m/rad per loop at these radii) plus the intentional
springs; both are upstream of the joint sensors if fitted.

## Gripper Bowden

Runs through the hollow roll drum and shaft, so roll does not bend it. Pitch
is crossed with a service loop beside the carrier, entering the hollow roll
shaft from the rear.

## Mass

Yoke, carrier, two drums, idlers and bearings ≈ 120 g at the wrist; the hand
is the gripper mechanism alone (≈ 100 g).

## Build order

1. Test rig: two STS3215, printed drums and yoke, no springs. Verify the
   coupling sign, ranges, and that the idlers keep the roll strands clear of
   the pitch drum through full pitch.
2. Add spring pairs and MT6701s; check τ_pitch and τ_roll against weights.

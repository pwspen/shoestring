# Differential wrist

Two STS3215 servos near the elbow drive wrist pitch and wrist roll through a
bevel differential at the end of the forearm. Turning both servos the same way
pitches the hand; turning them opposite ways rolls it. The hand itself then
carries no motors, only the gripper mechanism, and both servos add their
torque to pitch, the joint with the most gravity load.

## Layout

```
forearm tube ──► yoke ═╤═══════ pitch axis ═══════╤═
                       │ L pulley + bevel         │ R pulley + bevel
                       │      ╲   carrier   ╱      │
                       │       ╲   ┌───┐   ╱       │
                       │        ╲──┤ O ├──╱        │   O = output bevel on the
                       │           └─┬─┘           │       roll axis, hollow bore
                       │             │ hand (roll)  │
```

- The forearm tube ends in a **yoke** with two arms. Each arm carries a fixed
  **stub shaft** on the pitch axis. No through-shaft: the centre stays open.
- On each stub, on bearings (6800): an **input pulley** with a **bevel gear**
  facing inward. Left is L, right is R.
- A **carrier** (C-frame) also turns on the stubs, inboard of the pulleys. It
  holds the **output shaft** on the roll axis, perpendicular to the pitch axis,
  with the **output bevel** meshing with both L and R. The hand bolts to the
  output shaft.
- Each input pulley is a cable drum: a sector with both ends terminated and a
  split-drum tensioner, driven by its own 2 mm UHMWPE loop from a pinion on a
  servo near the elbow. The pulley plane contains the forearm axis, so the two
  strands of each loop simply run straight down the inside of the tube and
  wrap over and under the pulley like a belt.

## Kinematics

With input angles θL, θR, bevel ratio k = Z_input / Z_output:

- pitch φ = (θL + θR) / 2
- roll ψ = k · (θL − θR) / 2
- τ_pitch = τL + τR
- τ_roll = (τL − τR) / k

Range is shared: the servo covers one turn, so with ~330° usable and a 1:1
pinion-to-pulley ratio each input spans ±165° and the reachable set is
|φ| + |ψ|/k ≤ 165°. With k = 2, pitch ±90° still leaves roll ±150°.

Ratios to start with: pinion 40 mm and input pulley 40 mm (1:1), bevels
Z_in = 30, Z_out = 15 (k = 2), module 1. Pitch gets two servos at full speed,
≈ 2 N·m sustained, the same as the earlier 1:2 belt plan but twice as fast;
roll gets k× speed at 1/k torque, which is fine since roll carries little load.
Change the pulley diameter if the range budget turns out wrong.

## Series springs and sensing

Springs sit at the servo end, where there is room and nothing moves far:
horn → preloaded opposing spring pair → pinion shaft on its own bearings
(the cable side load must not reach the servo's output bearing) → cable.
A 14-bit SPI angle sensor across each spring gives τL and τR; pitch and roll
torques follow from the equations above. Cable preload is internal to each
loop and does not appear in the spring deflection.

Optionally measure θL and θR at the joint too: hollow stubs, a magnet in each
pulley hub, a sensor on the outside of each yoke arm. That bypasses cable
stretch for position and, compared against the servo encoders, reports lost
motion for maintenance.

## Backlash

Both pitch and roll see the bevel mesh. Gravity on the hand keeps the pitch
mesh loaded on one flank most of the time, so it is felt only on torque
reversal. Bevel backlash is set by axial position, so shim the gears to
minimum lash. Steel module-1 bevels (20–30 teeth) are a few dollars each and
hold their lash better than printed ones; start printed to prove geometry.

## Gripper Bowden

The output bevel and hand shaft are hollow (≥ 8 mm bore) so the Bowden runs
through the roll axis and roll does not bend it. Pitch still has to be
crossed: the sheath leaves the tube centre, makes a service loop beside the
carrier close to the pitch axis, and enters the hollow output from the rear.
The alternative, routing along a yoke arm and into the side of the hand,
would twist the sheath by the full roll angle over a short length; avoid it.

## Mass and loads

Yoke, two pulleys with bevels, carrier, output, bearings: ≈ 140 g at the
wrist, versus one STS3215 plus brackets (≈ 90 g) in the SO-100 layout, but the
hand itself drops to the gripper mechanism alone (≈ 100 g) and the two servos
sit near the elbow. Net: less mass at a shorter lever arm.

## Build order

1. Test rig: two STS3215, printed bevels and pulleys, no springs. Check the
   kinematics, range budget and mesh behaviour.
2. Add the spring pairs and sensors at the servo end; verify τ_pitch, τ_roll
   against known weights on the hand.
3. Swap to steel bevels if printed lash is visible in roll.

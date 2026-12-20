# Shared lift and elbow capstans

**Prototype only. Hold fabrication and powered motion.** The two drives use
the same removable pinion, split drum concept, guides, two tension cells and screw
adjuster. Each drive has one uninterrupted 2 mm rope. The motor mounts,
bearing carriers and cut lengths differ. This replaces the direct lift and
four-rod elbow. The old linkage remains available for comparison studies.

## Rope path

Run from the fixed drum termination around its sector, along the first
external tangent, around the pinion, then back on the other tangent to the
adjustable sector and second termination. Keep both runs uncrossed. Set the
wrap stack at mid travel and check both directions before fitting a lock.
The cable grips the pinion by friction. No pinion clamp is modeled.

**Index before splicing.** The lift sectors have dedicated outlets at
+50.5° from +x toward +z at joint zero. They face up at 39.5° lift,
away from the pinion. The lift sector has about 35° of wrap left at
either limit before the fillet and screw travel. The Standard elbow
uses the loose part datum with outlets down. Aim for +96° from this
datum at joint zero. The nearest six-hole position is +90°. Check
both travel limits. The elbow then has only about 7.8° on the
short side before allowing for the outlet fillet and screw travel. Restrict
the adjuster range or revise the mounting index if the line runs onto the
fillet. This detail remains on hold. The neutral cut estimate includes
π + 2 asin((R − r)/L) radians around the large wheel, with coincident
outlets. Measure the final payout and tails before making either splice.

| Drive | Axes apart | Contact | Max fleet angle | Pinion edge reserve |
|---|---:|---:|---:|---:|
| Lift | 150 mm | 5.43 turns | 0.38° | 2.27 mm |
| Elbow | 530 mm | 5.48 turns | 0.21° | 2.04 mm |

With pitch radii R = 70 mm and r = 35 mm and spacing L, small-wheel
contact is five complete turns plus π − 2 asin((R − r)/L) radians.
On lift that extra arc is 153.0°. Adding two turns gives 7.43 turns and
uses another 5 mm of face. Both drives then run out of edge clearance.
Extra turns raise the available friction ratio exp(μθ). The local normal
load per unit length remains approximately T/r, about 20 N/mm at peak.
Actual contact stress depends on the braid and groove contact width.
Keep printed replicas for routing trials. Check creep and wear under
sustained preload before considering a load-bearing plastic pinion.

## Axle and core

Run `uv run main cad --no-build` to generate the sheets, BOM, assembly
scripts and `build/pinion.json`. Run `solidcraft-cli run build/pinion.json`
with SolidCraft installed to generate the standalone STEP and STL. Inspect
the exported groove, journal tolerances and bolt pattern before quoting.

- Machine two copies of one 6061 design. The Ø69.6 × 22 mm grooved face
  gives Ø70 cable pitch with a 2.5 mm right-hand lead, R1.1 groove and
  0.8 mm depth. Integral Ø40 × 7 mm bearing journals make it 36 mm overall.
  The Ø18 through bore and six clearance holes on Ø25 PCD let the pinion
  separate from the laser-cut motor adapter.
- Laser-cut the fixed and slotted 4 mm sectors and hub laminations.
  Printed cheeks guide the rope in lanes 13.6 mm apart on lift and 12 mm on elbow. Keep the metal
  under the loaded rope. Round and polish the outlet edges. Check the
  splice bury, pin bend radius and full sector payout on real braid.
- Lift uses the positive 80 mm lane with its [motor directly below the pivot](lift-study.md).
  The elbow motor stays on the lift axis in the opposite lane. Bracket
  each contact band with bearings. Check the fork core and outboard
  supports together for coaxiality, clearance, retention and load sharing.
  The flat turret uses stock brackets. Qualify laser-cut fits on coupons.
- Pre-stretch and tension unloaded with an independent tension gauge.
  At 400 N per strand the 54 mm lever sees about 519 N. The M4 × 0.7
  adjuster needs about 0.23 N·m before thrust friction at 25% efficiency.
  Peak strand force could put 926 N through an unlocked adjuster. Verify
  the N20 under load and lock mechanically before reversing. The cells
  and gearmotor are envelopes. Trunnions, spur coupling, lock, anchor
  fittings and retention details still need physical fit and load checks.

## Verification and limits

At 22 N·m motor torque the ideal difference is 629 N. Symmetric loading
gives 714 N tight and 86 N slack. Both axes see approximately 800 N pull.
Bare break load is assumed to be 3.5 kN. Splices, abrasion and cycling
reduce usable strength. At assumed μ = 0.10, ideal input grip is about
26.2 N·m. At μ = 0.05 both drives slip below peak. Test independently
with the finished surfaces, warm rope, contamination and reversals.
Track preload decay and compare both encoders under load and after release.

The two 1 kN cells measure termination tension. Friction along each sector
can mask free-span tension. Calibrate both directions against a known
joint moment before using the difference for control. Check the sum
unloaded for creep. Simulation reports ideal estimates and assumes rigid
transmission. It cannot validate force sensing, wind-up, slip or settling.

The generated BOM screens 6708 reactions with 1 kg payload and maximum
lift spring force. The worst estimated reaction is 1.24 kN at lift.
Confirm vendor ratings, axial loads, impact and fatigue life, bolt and
bracket strength and the actual distribution across redundant supports.
Sampled gaps omit tolerances, sag and flex. Verify both routes through
full travel including tensioner adjustment, bank motion and all fasteners.
The simulator retains the conservative −98° absolute forearm boundary;
[Split](split.md#fixed-gravity-springs) derives the same figure from its
spring cable.
All software stops need physical overtravel protection.

For lift angle L and elbow fold F the two motor output angles are 2L
and 2F − L. An elbow drum effort E adds −E/2 to lift. The
[split design](split.md#fixed-gravity-springs) adds passive assistance
at both axes. The [benchmark](../BENCHMARK.md) still compares the
lift-only designs. See [control](../src/robot/robots/damping.md) for the map.

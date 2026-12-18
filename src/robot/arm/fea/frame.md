# Shoulder and counterbalance cutouts

Run `mise run frame-fea` or select a sheet with
`mise run frame-fea -- --plate balance_web`. Other names are `balance_plate`,
`turret_side` and `shoulder_plate`. Use `--out` to change the output root
from `build/frame`. The command checks the shoulder cantilever reference
before solving the requested plates.

Each sheet gets a folder with a comparison in `study.md`, all solves and
candidate geometry in `study.json`, and the refined cases in `study.rrd`.
Open a recording with `uv run rerun build/frame/balance_web/study.rrd`.
Scrub the case timeline for displacement on the left and averaged stress
on the right. The caption gives scaling and the mass of the modeled solid.
The report uses order quantities and includes both legs and the base of the U.
Use the report to identify the current finalists. Trial DXFs include
rejected finalists and are **for review only**. They preserve the production
stock, original holes, bend lines and mounting lands. The production BOM
and cut files remain separate.

## First comparison (historical)

These results predate removal of the stop hardware. The deck and web
outlines, mounting holes and load cases have changed. Rerun the study
before using a trial profile on the current frame.

25 trial layouts, plus four existing profiles. Values are from the refined
mesh. Compliance is force dotted with displacement, including moments and
rotations. Ratios compare each load with the corresponding existing part.

| Blank | Lightest passing layout | Current g | Trial g | Extra cut mm | Worst compliance increase |
|---|---|---:|---:|---:|---:|
| Shoulder U | inner_100 | 341.4 | 336.2 | 143 | 12.5% |
| Lift journal carrier | No room for a circle | 39.6 | — | — | — |
| Balance deck | combined | 444.5 | 419.3 | 331 | 13.1% |
| Two balance webs | upper_mid | 579.2 | 529.7 | 22 | 11.7% independent, 13.9% joined |

**Keep the current cuts on hold.** The web connection dominates predicted
lateral movement. At low guide settings, the current return axle moves
8.81 mm sideways with independent plates or 2.28 mm assuming perfect
shear transfer. The selected web moves 9.84 or 2.55 mm under the same
assumptions. The largest predicted movement anywhere on a web is 9.49 mm
for the current plate and 10.59 mm for the trial. Movement this large
relative to 4 mm stock warrants an assembly model with contact and geometric
nonlinearity, plus a check of the actual guide and axle restraints.
A separate 4 mm mesh check changed compliance by less than 0.6% from
6 mm across both profiles and both support assumptions. Those numbers
are sensitivity estimates. They do not establish clearance.

The deck's maximum movement rises from 2.30 to 2.57 mm. Its worst P95
stress increase of 19.7% is close to the 20% screening limit. The
`conservative` deck saves 23.2 g with a 10.1% compliance increase. The
U saves very little for the added cutting and loss of stiffness.

## Supports and loads

* One 5052 leg of the U is fixed across its lower edge. Distribute peak
  motor torque tangentially on the eight housing holes. Add pan reaction
  as a couple across the leg centres and try a 50 N transverse force
  separately and in both directions with peak torque. The journal carrier
  has its three clamp bores fixed and the six output holes loaded. These
  isolated plates omit bend compliance, base twist and motor reinforcement.
* Use the two actual spring routes and guide limits. At each end of guide
  travel search a 17 × 17 lift and elbow grid for maximum combined pull
  within joint and crank limits. Also sample full lift with the elbow at
  either limit and both guides high. These cases sample possible loads.
  They do not search all independent guide settings or maximize every
  response. See [balance mechanics](../../../../hardware/balance.md).
* Resolve the rear line forces on the fixed return. Apply horizontal
  front sheave load at the two guide ties with a couple accounting for
  pulley reach, screw thrust and carriage weight. The web foot bores are
  clamped. In the independent model each web carries half the net forces
  and half the moments from unequal lane loads. Also remove lane moments
  at high settings to isolate eccentricity. The joined model puts the
  entire load on a single 8 mm extrusion. Both idealizations omit rail
  stiffness, discrete tie contact and slip. The return plot uses the
  fitted displacement at the return bore, perpendicular to the web.
* Clamp the deck at the six pan boss holes. Approximate web reactions in
  plane using a pinned toe and vertical roller at the heel. Apply to the
  two pairs of angle feet. Include spring eye pull, screw thrust, motor
  and guide weight. The deck model omits transfer of web twisting moments,
  reinforcement by the U, whole-arm gravity and acceleration. Deck and
  web deflections cannot simply be added.
* The deck and webs carry no physical joint stops. The study excludes stop loads and impacts.

## Optimizer and limits

The shoulder and deck search packs maximum inscribed circles into the
remaining sheet after protecting mounts, holes and edges. Minimum radius
is one thickness. Keep the catalog 5 mm edge rule on the U and a provisional
three thicknesses to each developed bend centre. Check bend feasibility
with the cutter. The other sheets allow at least 8 mm to holes and edges.
Vary the groups and radii, then use the deck response to size smaller
waist cuts alongside the aft group.

For each web, round all four triangular reliefs to 4 mm radius. Use
bisection to expand edges in parallel until reaching the ligament limit.
Try allocating available width from either end first. Screen fractions of
those expansions and refine the interval between passing and failing sizes.

Use the [fork study's solid solver](fork.md). The mesh limits are 9 and
5 mm, or 11 and 6 mm on the webs. Keep two finalists per sheet. Compare
every corresponding case on both meshes. Allow at most 15% more compliance,
20% more maximum vertex displacement and 20% more volume-weighted P95 von
Mises stress. Require at most 5% compliance change with mesh refinement on
the existing and trial parts. Also check the joined web ratios on the
refined mesh. Peak stress is reported separately because fixed edges and
bore tractions produce mesh-sensitive peaks. These relative criteria are
engineering screening choices, with no absolute strength or fatigue rating.

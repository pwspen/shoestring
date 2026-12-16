# Fork ear stiffness and cutout study

Run `mise run fea` headlessly, or `mise run fea -- --verify-only` for the
shoulder reference. Use `--trials 30 --out build/fea-30` to try a larger
search in a separate directory. The default study takes several minutes.

* `build/fea/fork.md` compares masses, total pair cut lengths, hardware,
  mesh sensitivity and case results. `fork.json` adds the actual wrenches,
  reactions, bore motions, trial centres and diameters, meshes and limits.
* `uv run rerun build/fea/fork.rrd` opens the refined cases. Scrub the case
  timeline through designs, ears, fixtures and loads at 50% share. Colours
  show displacement on the left and volume-averaged nodal stress on the right.
  Both meshes exaggerate displacement 20 times. Read unaveraged stress
  statistics from JSON.
* `trials/<design>/` contains separate **review only** DXFs for the refined
  candidates, including rejected ones. Use the current report to identify
  designs. Keep the clearance ear and tapped ear distinct. The study leaves
  the production sheets, BOM and CAD unchanged.

## Loads and supports

Use the profiles, arcs, holes, slots and density from the generated sheets.
The two plates have different M3 holes. Model the 688 seats at their finished
16 mm diameter for stress and mass. Use the original undersized seats and
tap drills for DXFs and cut length. All lengths in the solver are mm.
The local axes run along the forearm, up the sheet and out of each ear.

For each elbow angle, distribute torque T between phases by the minimum
squared rod forces satisfying torque equilibrium. With signed lever arms a
from the drive, phase force is T times a divided by the sum of the two
squared arms. Resolve along the rods, balance net force at the axle, and
apply the moments from the outboard rod-end ball planes about each ear's
midplane. The two ears share each phase 50/50, 70/30 or 30/70. Solve at
peak torque (22 N·m) at 16°, 96° and 176° and rated torque (7.5 N·m) at
96°. A separate 50 N transverse axle load tests weak-axis stiffness.
This is an assumed disturbance. The torque cases isolate transmission
loading. They exclude simultaneous payload, impact and acceleration loads.

Distribute each wrench over a cylindrical wall using the least-squares
rigid-motion basis. Its transpose recovers the prescribed net force and
moment. Use the same fit to recover bore centre translation and rotation.
Report in-plane centre offset, signed change in span, and the greater angle
between a displaced bore axis and the line joining the two displaced
centres. The bearing centres are assumed at plate mid-thickness.
JSON `unit_share` contains independent full-load ear solutions. The
`pairs` rows apply the actual shares and mirror the transverse axis.
Compliance is force dotted with displacement, including moments and
rotations, summed over the ears. It scales with the square of each share.

Clamp all four core bore walls, then repeat with the tab slot walls
also fixed. Both fixtures idealize the supports. Neither includes clearance,
contact, bolt pretension, fastener bending, shaft coupling or compliance of
the surrounding structure. Compare relative stiffness under these assumptions.
Neither fixture establishes allowable bearing misalignment or fatigue life.

## Checks and search

The [shoulder calculation](../../../../hardware/shoulder.md) uses a 50 N
end load and a 73.74 × 76 × 4.763 mm strip. With E = 70 GPa and Poisson
ratio 0.33, mean loaded-face deflection is 0.1275, 0.1286 and 0.1295 mm
at 9, 5 and 3 mm mesh limits. The beam estimate is 0.1395 mm. The wide
solid has lateral restraint at the clamp absent from the beam calculation.
Require agreement within 10% and less than 2% change on the final refinement.
Every solve checks free residual and balances support forces and moments.
A uniform tension test checks the stress field against a known solution.

Netgen meshes the OCC extrusion with straight-sided tetrahedra. NGSolve
uses quadratic displacement and isotropic linear elasticity. Report
displacement at vertices, and von Mises stress at four Gauss points per
element. Local stress at fixed corners can diverge with refinement. Use
the volume-weighted 95th percentile for comparison and inspect peak stress
separately. The percentile can miss local failure.

SciPy SLSQP packs one to three circular cuts from dispersed Sobol seeds,
preserving an 8 mm web to edges, both ears' holes, slots and other cuts.
Minimum diameter is 12 mm. Screen several sizes, then shrink near misses
using the observed penalty per removed area and solve again. Refine up
to three candidates from 7 to 4 mm maximum element size. This is a local
search. Candidate order may vary by numerical library and platform.

The following are screening choices, open to revision. Require at most
15% more compliance in every case and at most 20% growth in each envelope
of displacement, centre offset, skew and P95 stress versus uncut ¼″ stock
at the same resolution. Require both meshes to pass and at most 5% change
in compliance for the candidate and baseline. Rank survivors by mass.
There is no absolute stress or alignment acceptance criterion here.

## First comparison

Default 15-layout study, refined mesh. Each column gives the worst value
over the sampled loads, fixtures and splits. Maxima may occur in different
cases. The last column compares compliance within each individual case.

| Design | Pair g | Cut mm | Max mm | P95 MPa | Peak MPa | Skew mrad | Compliance ratio |
|---|---:|---:|---:|---:|---:|---:|---:|
| ¼″ current | 360.5 | 1283 | 0.0587 | 5.7 | 54.9 | 0.87 | 1.00 |
| ¼″ with one Ø24.10 mm cut per ear | 344.9 | 1435 | 0.0684 | 6.4 | 54.2 | 1.04 | 1.10 |
| 3/16″ uncut | 270.4 | 1283 | 0.1418 | 10.4 | 119.6 | 2.20 | 2.50 |
| ⅛″ uncut | 180.3 | 1283 | 0.4865 | 24.2 | 301.6 | 7.81 | 8.84 |

The lightest passing trial centres each cut at (−22.90, 33.57) mm from
the axle. The small saving comes with 152 mm more cut length and nearly
20% more worst-case skew. Keep the uncut fork for the first build until
the bearing and joint assumptions are checked. The generated
`tradeoff.plot.json` compares compliance and mass across the search.

For example, at peak mid-travel torque with an equal split, clamping the
tabs as well as the bolts reduces compliance from 8.90 to 8.66 N mm but
increases skew from 0.597 to 0.612 mrad. With 70% on the tapped ear,
skew reaches 0.873 mrad and centre offset reaches 0.00139 mm with the
tabs fixed. The load split matters more than the fixture in this case.
Going from 7 to 4 mm changes the uncut pair's compliance by at most 1.5%,
but peak stress by up to 18%. A separate 3 mm check on the Ø24.10 mm
trial changed compliance by at most 0.42% from 4 mm and gave 19.8%
more worst-case skew than the 3 mm baseline. This is close to the
screening limit.

At 3/16″ and ⅛″ the current 65 mm M3 screws protrude by 1.475 and
4.650 mm. The 5 mm bearing overhangs by 0.2375 and 1.825 mm. At ⅛″
even full engagement misses the 4.5 mm target. Keeping the outboard
rod planes requires 1.5875 or 3.175 mm of extra spacing per side.
Both thinner options require redesigned bearing retention, screw stacks
and checks of tab projection, M6 through-bolts and axle spacers.

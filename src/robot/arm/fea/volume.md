# Full-volume topology studies

Run `mise run optimize-part` for the rotating elbow. Use
`mise run optimize-part -- trio.rotor` to name its recipe explicitly.
The argument is a module under `robot.arm`. The task limits BLAS and
OpenMP threads for repeatable small sparse solves. Study files go under
`build/<module>`. The recipe chooses where the finished assembly goes.

## Adapting a part

Implement `recipe()` alongside the new part. It returns five values.

1. A `fea.volume.Study` with two Manifold solids in mm, a boundary function,
   elastic modulus in MPa, Poisson ratio and descending volume targets.
   The first solid contains the mandatory material. The second
   is the entire region the solver can use, with all access, assembly
   and moving clearances subtracted. Overlap it into the first solid for
   sound joins. By default the engine adds all mandatory material back.
   Supply a smaller `restore` solid to add only exact interfaces and
   require the field itself to cover the remaining mandatory regions.
   Use `reversals` to pair named loads for alternating stress checks.
2. A reference Manifold in the same coordinates for every comparison.
3. Two or more validation cell pitches in mm. Use different pitches from
   the design grid. Reduce pitch until the conclusion is stable.
4. A validator `validate(part, row, reference_row)` returning an empty string
   to accept or a reason to reject. Check the actual swept solids here.
   The engine minimizes finished volume among passing designs unless the
   study supplies a custom `score(row, reference_row)` to minimize.
5. An exporter `export(part, analysis)` to place the winning solid in the
   assembly and generate its fit pack.

The stationary support has its own `trio.fork` recipe. The rotor recipe
solves the fork first, then builds a clearance field from the selected
solid, neighboring hardware and strands. Use the same support for the
final independent pose checks and assembly export. Regenerate both
studies when changing interface dimensions or load assumptions.

For a linked example see the [shoulder study](../../../../hardware/trio.md#shoulder-volume-study).
An optional `seed` solid initializes editable densities at 0.8 inside and
0.15 outside. All remain editable. A `connect(cells, values, pitch)`
callback may adjust saved densities before reconstruction, for example
to retain paths to small isolated mounting pads. The finished solid needs
independent remeshing because these adjustments change the load paths.

## Boundary and results

Use the print layer normal as Z. The boundary function is evaluated on
every grid. Return a boolean fixture mask of shape (nodes, 3) or (nodes, 1)
and a dict of load names to nodal forces in N. Use `g.load()` then
`g.apply(f, points, forces, radius)`. Each point contributes its specified
vector, distributed across up to twelve nearby surface nodes. A single
vector broadcasts to every point. Use `g.patch` for fixtures. Check the
force resultants and couples after projection when refining the model.
The first word of each load name selects its optional objective weight.

For a symmetric structure set `mirror_z=True` and center the domain on
Z = 0. Opposite editable cells share a sensitivity update. One half of
the extracted solid is mirrored exactly before applying CAD constraints.
Keep both sides of the allowed mask symmetric. Handed features belong
in the protected geometry. An optional `blend(field, origin, step)`
can smooth transitions into a prescribed surface in mm before extraction.
The input is a local distance estimate with positive values inside.
Return the same grid shape, with zero at the desired boundary.

The solver uses fully integrated eight-node bricks and a 3D conical
density filter. A constrained optimality update minimizes a weighted
sum of fourth powers of compliance relative to the filled domain.
Penalization increases from one to three. Supply `sharpening` as a
sequence of positive projection slopes β. Each additional update applies
a normalized tanh projection centered at 0.5 to filtered density, solves
again, and propagates the projection derivative through the filter.
Bisection controls projected volume for the next β. Each lighter target
starts from the previous relaxed design so saturated branches can move.
Check `iterations.json` for retained fractions, worst relative work and
`gray` (share of editable cells between 0.1 and 0.9). A low gray fraction
indicates a crisp boundary. It cannot prove convergence or useful load
transfer through every branch.
`stage-*.npz` stores integer cell centers, pitch, density and editable
mask. With unchanged inputs, use `study.reconstruct(folder, index)` or
`study.compare(folder, reference, pitches, validate)` to repeat downstream
steps. Rerun the task when changing inputs.

### Minimum member size and reconstruction feedback

Set `member_radius` in mm with a sharpening schedule to enable feedback.
Reconstruct the projected design at six samples per brick edge. Round
the requested opening radius up to a whole number of subcell steps.
Opening uses face neighbors, so the nominal diameter is an axial filter
size, not a guaranteed minimum wall thickness in every direction.

Compare connected regions before and after opening with the prescribed
surfaces masked out. Keep the largest survivor of each region. Remove
smaller fragments created by a split if they have fewer than two
separate contacts with protected material. This catches a lost rib
even when its remnant is too large for ordinary small-fragment pruning.
It cannot detect every possible dead end or prove load transfer.

During sharpening, blend reconstructed occupancy into the stiffness
and print model with weight min(β/8, 1). Each editable brick averages
the smoothed and blended surface over its volume. Fixed cells remain
solid. The volume constraint still applies to the projected design.
The discrete opening has no smooth derivative, so approximate its
sensitivity by spreading energy gradients with the same Gaussian
kernel as the forward filter. This lets neighboring material participate
in the next update. Trace fields `built`, `feedback` and `severed` record
mean reconstructed editable occupancy, its weight in the solve and
the number of severed remnants removed at that iteration.

Cubic interpolation, 3D filtering, opening, closing and a smoothed
isosurface produce a solid. The exact CAD masks are reapplied afterward.
The assembled part can differ in volume from the design target.
`comparison.json` includes rejected candidates. `result.json` identifies
the selected record, with the reference at index zero. For each mesh,
work is force times displacement in N mm, deflection is the largest nodal
displacement in mm and stresses are element-center MPa. These are
comparative linear estimates. A voxel grid can bridge gaps and miss local
concentrations. Verify layer strength, creep and support removal physically.

## Printed material

With no `material`, use isotropic dense bricks. For a printed study supply
a `printing.Print` with XY line width, Z layer height, wall and skin
counts, infill fraction, density in g/cm³, Z and shear stiffness ratios,
and a gyroid stiffness exponent. During each design update, estimate
the perimeter and skin fraction from the exposed faces of the projected
density field. Hold this mixture fixed during that sensitivity step and
weight compliance benefit by estimated material cost. The targets still
refer to editable geometric fractions. Use the finished `grams` estimate
in the recipe score to compare across targets.

Finished parts use independent XY slices sampled at line width and spaced
at layer height. Distance to the nearest empty pixel determines walls
including hole perimeters. A vertical interval containing air at either
end or within the skin depth marks a solid skin. Combine these masks by
union, then average the remaining core fraction into each validation
brick. Treat core and shell as parallel stiffness contributions. The
gyroid scales stiffness by infill raised to the chosen exponent and mass
by infill itself. Z normal and transverse shear compliance are independent
of the XY stiffness. Test the assumed ratios on printed coupons.

`design_boundary` can add load cases only during optimization.
`design_void` excludes editable grid cells during density selection.
It never cuts the reconstructed part. Use `blend` for features needed
during density feedback. Set `refine_surface` for blended fields to
interpolate off-grid samples during surface extraction.
This prevents alternating crossing heights on flat faces.
After checking required material on the main
solid, `fit_interfaces(solid, row)` can fit exact interfaces to its
surface. Record the dimensions in the row and use them for remeshing,
load placement, access checks and export. Reject a blocked fit.

Use `design_material` to run density updates at a different fill from
the reference. A part-specific `fit_print` callback can select settings
on each reconstructed solid before validation. It supplies the profile,
mass, core fraction, trials and mesh results for that candidate.

Optional `trials` pairs of (walls, infill) re-evaluate every passing
geometry on the finest validation grid. The winner's samples appear in
the top-level trials and other samples in their candidate records.
Geometry ranking uses the specified baseline print settings.
Directional amplitudes are maxima of the absolute Z and resultant YZ/XZ
shear components of the half-difference stress tensor. These averages
cannot resolve stress in individual lines or predict fatigue life.

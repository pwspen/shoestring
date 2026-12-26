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

For a fork, preserve pinch faces, bearing or shaft seats, tube seating and
bolt lands. Exclude the rotating elbow sweep and wrench approaches. Apply
the equal and opposite axle reactions for both drive directions and tube
moments at the stationary fixture. Review the print orientation separately.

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
Penalization increases from one to three. Each target continues from
the last one. Check `iterations.json` for the actual retained fractions
and history. Fixed iteration counts do not prove convergence.
`stage-*.npz` stores integer cell centers, pitch, density and editable
mask. With unchanged inputs, use `study.reconstruct(folder, index)` or
`study.compare(folder, reference, pitches, validate)` to repeat downstream
steps. Rerun the task when changing inputs.

Cubic interpolation, 3D filtering, opening, closing and a smoothed
isosurface produce a solid. The exact CAD masks are reapplied afterward.
The assembled part can differ in volume from the design target.
`comparison.json` includes rejected candidates. `result.json` identifies
the selected record, with the reference at index zero. For each mesh,
work is force times displacement in N mm, deflection is the largest nodal
displacement in mm and stresses are element-center MPa. These are
comparative linear estimates. A voxel grid can bridge gaps and miss local
concentrations. Verify layer strength, creep and support removal physically.

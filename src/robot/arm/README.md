# arm

The next arm ([hardware/arm.md](../../../hardware/arm.md)) as a spec that
compiles to CAD, to a Newton model the simulator steps (`uv run main sim
--robot arm`, see [robots/arm.py](../robots/README.md)), and to the figures the
docs and tools quote.

```
arm.toml ─► spec.py ─► parts.py ─┬─► cad.py    SolidCraft script (uv run main cad)
 (design)  (schema)   (solids)   └─► model.py  Newton model, for robots/arm.py
```

- `arm.toml`: the design. Dimensions, materials, motors, each link's tube,
  brackets and parts, and the joint chain. The only hand-edited layer.
- `spec.py`: the TOML's schema as dataclasses and a loader that refuses
  unknown keys and wrong types.
- `parts.py`: each body as boxes, cylinders and tubes with densities and the
  hinges between them (`assembly`); mass, centre and inertia summed from the
  solids, and the gravity-balance torques. A joint's `drive` (the elbow's rod
  parallelogram) is real bodies and a loop-closing hinge when `closed`, else
  lumped onto the links.
- `cad.py`: the closed assembly as a SolidCraft command script: a component
  per body, materials, as-built revolute joints named like the spec's.
- `model.py`: the same assembly as a Newton model. `closed` keeps the rod
  drive as a real loop, which `--solver kamino` steps itself; the tree form is
  for Featherstone, with the parallelogram's reaction applied analytically by
  `robots/arm.py`, which also adds the motors, series springs and gravity
  balance on top of this model.

Rules:

- A number that describes the arm goes in `arm.toml`; code never hard-codes
  one. Mark estimates in a comment there.
- Geometry rules (how a bracket is built from the tube and bar sizes) live in
  `parts.py` only, so CAD and sim can never disagree on a mass.
- CAD output is regenerated, never edited: change the TOML and recompile.
- Only bodies and hinges here; what actuators and springs do to joints is
  plain Python in `robots/arm.py`, so experiments change a few lines.
- Imports nothing from the rest of the package.
- Tests under `tests/arm/`; the simulator's under `tests/robots/`.

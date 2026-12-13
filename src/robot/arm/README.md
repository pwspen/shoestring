# arm

The next arm ([hardware/arm.md](../../../hardware/arm.md)) as a spec that
compiles to CAD, to a simulator standing in for the hardware behind the control
loop (`uv run main sim`), and to the figures the docs and tools quote.

```
arm.toml ─► spec.py ─► parts.py ─┬─► cad.py    SolidCraft script (uv run main cad)
 (design)  (schema)   (solids)   ├─► model.py  Newton model
                                 └─► sim.py    SimBus, the fake bus with motors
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
- `model.py` / `sim.py`: the same assembly as a Newton model; `SimBus` adds
  the motors, series springs and gravity balance, and feeds a Newton viewer
  (rerun) when given one, see [rerun.md](rerun.md). `--solver kamino` steps the closed loop itself
  (CUDA-graph captured on a GPU); `featherstone` takes the tree and applies
  the parallelogram's reaction analytically.

Rules:

- A number that describes the arm goes in `arm.toml`; code never hard-codes
  one. Mark estimates in a comment there.
- Geometry rules (how a bracket is built from the tube and bar sizes) live in
  `parts.py` only, so CAD and sim can never disagree on a mass.
- CAD output is regenerated, never edited: change the TOML and recompile.
- Physics stays in Newton; what actuators do to joints is plain Python in
  `sim.py`, so experiments change a few lines.
- Imports `robot.control` only for the bus interface; never `robot.dashboard`.
- Tests under `tests/arm/`; keep them to a few seconds of simulated time.

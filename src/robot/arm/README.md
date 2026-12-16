# arm

The next arm ([hardware/arm.md](../../../hardware/arm.md)) as a spec that
compiles to CAD, to cut files and a bill of materials, to a Newton model the
simulator steps (`uv run main sim --robot arm`, see
[robots/arm.py](../robots/README.md)), and to the figures the docs and tools quote.

```
arm.toml ──► spec.py ──► hubs.py ──► parts.py ─┬─► cad.py    SolidCraft script, DXFs, bom.md
catalog.toml ► catalog.py ─┘  (sheet.py)       └─► model.py  Newton model, for robots/arm.py
                                                    (mesh.py)
```

- `arm.toml`: the design. Dimensions, materials, motors, each link's tube,
  hubs and parts, and the joint chain. The only hand-edited layer.
- `catalog.toml`: the bought parts (bearings, bolts, spacers, rod ends, sheet
  stock, motor bodies and mount patterns) with their stock sizes; `catalog.py`
  is its schema and picks stock lengths for a stack.
- `spec.py`: the TOML's schema as dataclasses and a loader that refuses
  unknown keys and wrong types.
- `sheet.py`: a flat part as an outline with rounded corners and holes; its
  area, its DXF, and its placement in a link's frame. `wrap` draws a plate's
  outline from its holes alone, at arm.toml's `edge` (see hardware/arm.md).
- `hubs.py`: the geometry rules. `Layout` works out every shared size once
  (pin stacks, the rod planes, where the shoulder motors sit); the builders
  turn a hub kind into sheets, hardware and BOM lines. See the
  [metal roll joint](../../../hardware/roll.md) for the fork and drive.
- `tripod.py` uses `claw.py` profiles for Newton and the [six-line CAD study](../../../hardware/bank.md#six-line-wrist-and-hand).
  Keep the two-finger manufacturing outputs and benchmark separate.
- `parts.py`: each body's solids (`solid.py`) and the hinges between them
  (`assembly`); mass, centre and inertia summed from the solids, the sheet
  parts used, the items to buy, and the gravity-balance torques.
- `cad.py`: the closed assembly as a SolidCraft command script (sheets as
  sketches extruded, printed bodies exported as STL), one DXF per sheet part,
  and the Markdown bill of materials.
- [Structural studies](fea/README.md) compare trial sheets independently of the manufacturing BOM.
- [bank/](bank/README.md) places the rear bank as a forearm fit reference in CAD and Newton.
- The [tendon sensor rig](../../../hardware/tendon.md) is standalone bench tooling.
  Keep its dimensions out of the simulated wrist and arm BOM.
- The [cutting jig](../../../hardware/cut-jig.md) is separate tooling. Keep it out
  of the moving bodies and generate its print mesh from the same CAD operations.
- `mesh.py`: each body's solids fused into one mesh per material, the sheets
  with their real outlines and holes; what the simulator draws.
- CAD and Newton share the [balance frame and travel stops](../../../hardware/balance.md).
  Keep the cushion response independent of Newton and the hard limits independent of the pads.
- [Elbow drive](../../../hardware/elbow.md) covers linkage, clearances and manufacturing limits.

Rules:

- A number that describes the arm goes in `arm.toml`, one that describes a
  part you can buy in `catalog.toml`; code never hard-codes one. Mark
  estimates in a comment there.
- Geometry rules (how a hub is built from the tube, sheet and bolt sizes) live
  in `hubs.py` only, so CAD, cut files and sim can never disagree on a mass.
- Outputs under `build/` are regenerated, never edited: change the TOML and
  recompile with `uv run main cad`.
- Keep mechanical geometry and force calculations independent of Newton.
  `robots/arm.py` applies the resulting joint torques.
- Imports nothing from the rest of the package.
- Tests under `tests/arm/`; the simulator's under `tests/robots/`.

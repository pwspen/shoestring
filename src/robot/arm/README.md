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
  loads [McMaster hook springs](mcmaster-extension.tsv) and picks stock lengths.
- `spec.py`: the TOML's schema as dataclasses and a loader that refuses
  unknown keys and wrong types.
- `sheet.py`: a flat part as an outline with rounded corners and holes; its
  area, its DXF, and its placement in a link's frame. `wrap` draws a plate's
  outline from its holes alone, at arm.toml's `edge` (see hardware/arm.md).
- `hubs.py`: the geometry rules. `Layout` works out every shared size once
  (capstan planes, bearing stacks and motor locations); the builders
  turn a hub kind into sheets, hardware and BOM lines. See the
  [metal roll joint](../../../hardware/roll.md) for the fork and drive.
- The [six-line tool interface](../../../hardware/tool.md) belongs to the wrist.
  Trio uses the [ribbed paddles](paddle/README.md). Keep the two-finger outputs and benchmark separate.
- `parts.py`: each body's solids (`solid.py`) and the hinges between them
  (`assembly`); mass, centre and inertia summed from the solids, the sheet
  parts used, the items to buy, and the gravity-balance torques.
- `cad.py`: the closed assembly as a SolidCraft command script (sheets as sketches
  extruded, printed bodies exported as STL), one DXF per sheet part, and the Markdown
  BOM. `build` runs the script with `solidcraft-cli` and checks body count and volume (`cad_tolerance`).
- [Structural studies](fea/README.md) compare trial sheets independently of the manufacturing BOM.
- [bank/](bank/README.md) shares the rolling forearm's actuator geometry and inertia.
- [split/](split/README.md) keeps the external-line prototype separate from Standard. Its [camera mounts](vision/README.md) follow the hand and rolling forearm.
- Keep [wrist tooling](wrist_rig/README.md), the [capstan bench](../../../hardware/capstan-bench.md), [motor bench](../../../hardware/bench.md), [pendulum](../../../hardware/pendulum.md), [tendon rig](../../../hardware/tendon.md) and [camera rail](../../../hardware/camera-rig.md)
  separate from the simulated arm and its BOM.
- The [cutting jig](../../../hardware/cut-jig.md) is separate tooling. Keep it out
  of the moving bodies and generate its print mesh from the same CAD operations.
- `mesh.py`: each body's solids fused into one mesh per material, the sheets
  with their real outlines and holes; what the simulator draws.
- [Trio](../../../hardware/trio.md) shares the installed core through `integrated.py`. Legacy variants retain the [balance frame](../../../hardware/balance.md).
  Keep virtual joint limits and cushions independent of the physical geometry.
- [Elbow drive](../../../hardware/elbow.md) covers shared capstans, clearances and manufacturing limits.

## Rules
- A number that describes the arm goes in `arm.toml`, one that describes a
  part in `catalog.toml` or the linked spring table. Never hard-code one. Mark
  estimates in a comment there.
- Build hubs in `hubs.py` and its cartridge builder `roll.py` so CAD, cut
  files and simulation share one geometry and mass model.
- Outputs under `build/` are regenerated, never edited: change the TOML and
  recompile with `uv run main cad`.
- Keep mechanical geometry and force calculations independent of Newton.
  `robots/arm.py` applies the resulting joint torques.
- Imports nothing from the rest of the package.
- Tests under `tests/arm/`; the simulator's under `tests/robots/`.

# play

The sim's playground, `uv run main sim --robot arm --play`: props to knock
about and games for the fingertip, see [play.md](play.md).

- `scene.py`: the bodies (floor, pedestal, table, block towers, a ball) and
  which robot parts collide with them.
- `games.py`: target scoring, independent of physics. Reach and motion
  use the [shared viewer overlays](../viewer.md#overlays).
- `twin.py`: the SO-101 drawn beside the robot from leader or robot angles.
- `playground.py`: what `SimBus` calls. It builds the scene into the model,
  scores every read and draws the frame.

Rules:

- Where the props go for a robot is its `Play` (`robots/robot.py`), set in
  that robot's module; the props' own sizes live here.
- Only robots that set a `Play` can play; `sim.py` and `main.py` only pass a
  `Playground` along.
- Drawn under `/model/play` (the twin under `/model/so101`) and logged as
  `play/…` scalars, so the 3D view and the Other tab pick them up without
  layout changes.
- Tests under `tests/play/`.

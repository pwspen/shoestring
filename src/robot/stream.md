# What a run streams to rerun

Newton's rerun viewer logs every part of the model as its own entity every
frame, and every scalar as its own entity. The browser's viewer pays per
entity per frame: the arm at 50 Hz was 4.2–4.7 MB/s, which it couldn't keep
up with, so it fell behind and redrew in jumps. `stream.py` takes over the
per-frame logging of the Newton viewer (`pack`, called by `open_viewer`):

- Each visible part's mesh is logged once, static, under its body:
  `/model/bodies/<body>/<part>`, placed by its fixed offset from the body. Parts
  on the world are under `/model/bodies/world`.
- A shape named `caption/<text>` adds a static label at its centre in the
  same body frame, for example the simulated arm’s payload mass.
- Each drawn frame logs one transform per body: 12 for the arm instead of 36
  parts.
- The scalars a frame logs go out as one entity per group, a series per name:
  `torque/<joint>` → `torque`, `rod/A-/force` → `rod` (series `A-/force`),
  `sim/step_ms` → `sim`.
- Each loop's rate, smoothed, in Hz under `rate`: `physics` (steps per
  second of wall clock, 500 while the 2 ms steps keep up), `control` (the
  sim's reads) and `draw` (frames drawn, logged by `pack`).
- Bodies and scalars are drawn at 50 Hz (`RATE`): every cycle of the sim's
  50 Hz loop, since a slightly early cycle still counts (`SLACK`). A faster
  loop's frames between are skipped whole. The control loop and the physics keep their own rates.
- Meshes, line names and the layout are sent again every 10 s
  (`STATIC_EVERY`), so a server that only keeps the last few seconds, or one
  that restarted, still has them.

Together with the readouts that was about 0.5 MB/s for the arm at 25 Hz,
measured with the same stream reader on the service, so about 1 MB/s at 50 Hz, and a page that opens downloads the
service's last 20 MB (`service.py`) instead of the whole run.

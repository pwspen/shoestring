# Dashboard

The service (`uv run main rerun`, see [viewer.md](../viewer.md)) serves the
dashboard on its port: http://127.0.0.1:9090/ by hand, or the address exo
publishes for the `rerun` service. It shows whichever run is going, `uv run
main` or `uv run main sim`; with none, it says so and picks the next one up.

The left side is rerun's web viewer of the service's stream, the
`@rerun-io/web-viewer` package at the SDK's version, which `web_viewer.py`
downloads once into `~/.cache/robot/` and checks against the npm registry's
checksum. Everything the run logs is an entity there to show, hide and
rearrange with rerun's own controls. When the service restarts, the page
reopens the stream by itself.

The right side holds the controls. `page.py` relays them to the run's API
(`dashboard.py`, `--port`, default 8000, localhost only), which it finds in
the run's `run.json`.

The service's rerun server keeps only the last 20 MB, under a minute, so a page
opens at the live run (see [stream.md](../stream.md)). To keep the history, pass `--log loads.csv`: every loop
cycle is written as one row (`t`, `hz`, then `<joint>.<key>` for position, leader
target, goal, limited, load, current, temperature, voltage, velocity, status). Slow
registers are blank until first read.

`dashboard.py` streams snapshots over Server-Sent Events at most 20 times a second;
`dashboard.js` builds the whole page, since the repo only holds Python/JS sources.
Standard library only, no JS build.

Under the title, **Start / Stop / Restart** control the loop process, with its
output shown when it stops or crashes, see [supervisor.md](../supervisor.md).

In every run, **Reach line**, **Tip trail** and **Fade time**
apply independently of the Settings form. Arm simulations also offer
**Leader arm**. See [Overlays](../viewer.md#overlays).

The **Settings** form changes the loop rate, load limit and grip
limit while teleop runs, see [settings.md](../control/settings.md).

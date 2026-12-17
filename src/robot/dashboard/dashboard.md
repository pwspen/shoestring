# Robot arm tools

The [rerun service](../viewer.md) hosts the site at the address exo publishes
or http://127.0.0.1:9090/ when started by hand with `mise run rerun`.
The homepage links to all three tools, even with no run connected.

- `/parts.html` compares mass and joint inertia. The [report](parts.html)
  also works offline.
- `/gravity` shows how joint angles affect motor torque with and without
  ideal balance springs. The [standalone command](../../../tools/README.md)
  uses the same model and page.
- `/dashboard` opens the live controls. Runs print this direct link.

## Live dashboard

The dashboard follows the current `uv run main` or `uv run main sim` session.
When idle, it picks up the next run automatically.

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

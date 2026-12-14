# dashboard

The dashboard page, served by the service: `page.py` serves it with rerun's web
viewer (`web_viewer.py` fetches that) and relays the controls to the run's API,
`dashboard.py` (snapshots over Server-Sent Events, settings and button
endpoints), which the supervisor serves. `dashboard.js` draws the page.

- May import from `control/`, never the other way round.
- The JS file is served straight from this folder and re-read on each request, so
  it has no build step.

Topics: [dashboard.md](dashboard.md); the 3D view is rerun's, see [../viewer.md](../viewer.md).

# dashboard

The robot site and dashboard API. Register each tool in `page.py`'s `TOOLS`
so its URL and homepage link stay together. The service hosts the site
and rerun's web viewer. It relays dashboard controls to the run's API,
which the supervisor serves.

- May import from `control/` and `depth/`, never the other way round.
- The JS file is served straight from this folder and re-read on each request, so
  it has no build step.

Topics: [dashboard.md](dashboard.md); the 3D view is rerun's, see [../viewer.md](../viewer.md).

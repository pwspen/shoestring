# dashboard

The web page at http://127.0.0.1:8000/: `dashboard.py` is the HTTP server (snapshots
over Server-Sent Events, settings and button endpoints) and `dashboard.js` draws the
page, with the rerun web viewer embedded when its URL is known.

- May import from `control/`, never the other way round.
- The JS file is served straight from this folder and re-read on each request, so
  it has no build step.

Topics: [dashboard.md](dashboard.md); the 3D view is rerun's, see [../viewer.md](../viewer.md).

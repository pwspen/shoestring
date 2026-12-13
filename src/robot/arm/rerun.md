# Viewing the sim in rerun

`SimBus` logs the bodies, each joint's torque, the series-spring deflections and
the rod force to a Newton `ViewerRerun` every control frame. Where that stream
goes is decided in `main.py`, in this order:

1. `uv run main sim --rerun ADDRESS` streams to a running rerun server.
2. Else `$RERUN_ADDRESS`, the same thing from the environment.
3. Else `$GRPC_PORT`, which exo sets for its tasks, means the project's own
   rerun service on this machine: `rerun+http://127.0.0.1:$GRPC_PORT/proxy`.
4. Else rerun's native viewer is spawned as a window, which needs a display.

`--no-rerun` turns the stream off; `--rrd FILE` also records it to a file.

## The rerun service

`exo.json` declares a `rerun` service, the `rerun` task in `mise.toml`: rerun's
own server with its web viewer on `$HOST:$PORT` and its gRPC endpoint on
`$GRPC_PORT`. exo runs it on Home as a long-lived unit on fixed ports and
publishes both on the tailnet, so the view works from any device and survives
sim restarts. It uses no GPU; the sim is what costs, so the sim stays a command
you start and stop, never a service.

The web viewer page doesn't know where its data is: open it as

```
http://HOST:PORT/?url=rerun+http://HOST:GRPC_PORT/proxy
```

with the host and both ports as exo publishes them. A chat's `preview` task
runs the same server on the chat's own ports; the preview tool reports them.

Rules:

- The sim connects, never serves. One rerun endpoint per machine, declared once
  in `exo.json`, is the thing everything streams to.
- Keep the viewer out of the physics: `sim.py` logs to whatever viewer it is
  handed, `main.py` chooses the viewer. A later training command reuses the
  address resolution and throttles its logging; it never gets its own server.

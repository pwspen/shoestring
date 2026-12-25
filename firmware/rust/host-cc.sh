#!/bin/sh
set -eu

if command -v cc >/dev/null; then exec cc "$@"; fi
# Use bundled startup objects on glibc hosts so machines without libc
# development packages work too.
case "$(rustc --print host-tuple)" in
    *-linux-gnu) set -- -target native-linux-gnu.2.17 "$@" ;;
esac
exec uv tool run --from ziglang==0.15.2 python-zig cc "$@"

#!/bin/sh
set -eu
if [ "$#" -gt 0 ]; then cd "$1"; fi
if ! command -v cc >/dev/null; then
    host=$(rustc --print host-tuple | tr '[:lower:]-' '[:upper:]_')
    export "CARGO_TARGET_${host}_LINKER=$PWD/host-cc.sh"
fi
target=thumbv7em-none-eabihf
if ! rustup target list --installed | grep -qx "$target"; then
    rustup target add "$target"
fi
if ! rustup component list --installed | grep -q '^llvm-tools'; then
    rustup component add llvm-tools-preview
fi
out=${CARGO_TARGET_DIR:-target}
cargo build --locked --release --target "$target" --target-dir "$out" --features board --bin bench

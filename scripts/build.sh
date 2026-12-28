#!/usr/bin/env bash
# Builds the control engine (C++) and the runtime (Rust) into build/.
set -euo pipefail
cd "$(dirname "$0")/.."
cmake -S . -B build -DRB_TESTS="${RB_TESTS:-ON}" > /dev/null
cmake --build build --parallel
CARGO_TARGET_DIR=build/runtime-rust cargo build --release --locked --manifest-path runtime-rust/Cargo.toml

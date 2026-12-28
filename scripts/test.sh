#!/usr/bin/env bash
# Everything that CI checks. Build first: scripts/build.sh
set -euo pipefail
cd "$(dirname "$0")/.."
export CARGO_TARGET_DIR="$PWD/build/runtime-rust"
cargo fmt --check --manifest-path runtime-rust/Cargo.toml
cargo clippy --release --all-targets --locked --manifest-path runtime-rust/Cargo.toml -- -D warnings
cargo test --release --locked --manifest-path runtime-rust/Cargo.toml
ctest --test-dir build --output-on-failure
ruff check .
python3 models/make_biped.py && git diff --exit-code -- models/biped.xml control-cpp/include/rb/biped_model.hpp
python3 -m pytest -q

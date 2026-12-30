#!/usr/bin/env bash
# Would low gains all the time replace the diagnosis on the biped? About half an hour on two cores.
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p runs/soft
build/runtime-rust/release/resilientbot bench biped --split test --seed 2700000 --trials 40 --jobs "$(nproc)" \
  --controllers guarded,soft,fault_aware --out runs/soft/biped.json
python3 -m resilientbot.analysis soft

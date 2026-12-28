#!/usr/bin/env bash
# From which start states does the pendulum stay up?
set -euo pipefail
cd "$(dirname "$0")/.."
for scenario in nominal weak_motor angle_bias; do
  for controller in baseline fault_aware; do
    build/runtime-rust/release/resilientbot sweep stability --scenario "$scenario" --controller "$controller" \
      --grid "1:-0.7:0.7:${STEPS:-15},3:-3:3:${STEPS:-15}" --out "runs/stability/$scenario-$controller.json"
  done
done

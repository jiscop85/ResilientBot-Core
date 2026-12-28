#!/usr/bin/env bash
# The complete evaluation: development trials, training of the learned detector, held-out trials, report and figures.
# About an hour and a half on two cores. TRIALS and JOBS can be set from outside.
set -euo pipefail
cd "$(dirname "$0")/.."
RB=build/runtime-rust/release/resilientbot
JOBS="${JOBS:-$(nproc)}"
# Trials of an older run must not mix with the new ones, and nothing is deleted here.
if [ -e runs/dev ] || [ -e runs/test ]; then
  echo "runs/ holds an older evaluation, move it away first" >&2
  exit 1
fi
mkdir -p runs
for model in joint cartpole biped; do
  "$RB" bench "$model" --split dev --trials "${DEV_TRIALS:-20}" --jobs "$JOBS" --traces runs/dev --out "runs/dev-$model.json"
done
python3 -m resilientbot.analysis train
for model in joint cartpole biped; do
  "$RB" bench "$model" --split test --trials "${TRIALS:-40}" --jobs "$JOBS" --traces runs/test --out "runs/test-$model.json"
done
scripts/stability.sh
python3 -m resilientbot.analysis report

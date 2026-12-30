#!/usr/bin/env bash
# Late and lost messages: what do measurement times contribute, and what the reaction? About ten minutes on two cores.
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p runs/timing
for x in joint:message_delay joint:message_loss cartpole:message_delay cartpole:message_loss cartpole:delay_and_push biped:message_delay biped:message_loss; do
  build/runtime-rust/release/resilientbot bench "${x%:*}" --scenario "${x#*:}" --split test --seed 1800000 --trials 40 --jobs "$(nproc)" \
    --controllers guarded,timed,untimed,fault_aware --out "runs/timing/${x/:/-}.json"
done
python3 -m resilientbot.analysis timing

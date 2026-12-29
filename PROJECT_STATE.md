# Project state

Version 0.1.0, 2026-12-29.

## Done

- Runtime (Rust), control engine (C++) and simulation (Python, MuJoCo) as three processes, protocol version 1.
- Joint, inverted pendulum, standing biped; 13 kinds of faults; recovery state machine and controlled stop.
- Held-out evaluation, 40 pairs for each of 57 scenarios: [results/REPORT.md](results/REPORT.md). The code of runtime, control engine and simulation was fixed in commit `7e21d4e` before it ran.
- Figures, film, documents, tests, CI.

## Rules for the next version

- The seeds from 900000 on have been seen. A changed method is tuned on development seeds and tested on a new range (`first_seed` in `runtime-rust/src/bench.rs`).
- Report what gets worse, too.

## Next, by expected value

1. A stronger baseline: voting between twin sensors and a disturbance observer without diagnosis.
2. Biped: foot forces from a quadratic program with the limits inside, then one step after a strong push.
3. Slowly growing faults.
4. Observation delay above 13 ms and loss above 77 % on the biped: gains that depend on the measured age of the state.
5. Replay of logs from a real joint.

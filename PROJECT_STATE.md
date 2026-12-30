# Project state

Version 0.1.0, 2026-12-29.

## Done

- Runtime (Rust), control engine (C++) and simulation (Python, MuJoCo) as three processes, protocol version 1.
- Joint, inverted pendulum, standing biped; 13 kinds of faults; recovery state machine and controlled stop.
- Held-out evaluation of three controllers, 40 trials for each of 57 scenarios: [results/REPORT.md](results/REPORT.md). Conventional and fault-aware were fixed in commit `7e21d4e`, guarded in `05b75ff`, each before its run.
- Late and lost messages taken apart on new seeds, 2026-12-31: [results/TIMING.md](results/TIMING.md).
- Low gains all the time as a baseline for the biped, 2026-12-31: [results/SOFT.md](results/SOFT.md).
- Figures, film, documents, tests, CI.

## Rules for the next version

- The seeds from 900000 on, from 1800000 on for late and lost messages, and from 2700000 on for the biped, have been seen. A changed method is tuned on development seeds and tested on a new range (`first_seed` in `runtime-rust/src/bench.rs`).
- Report what gets worse, too.

## Next, by expected value

1. A disturbance observer for the guarded baseline, to see what is left for diagnosis then.
2. Biped: foot forces from a quadratic program with the limits inside, then one step after a strong push.
3. Slowly growing faults.
4. Biped with late messages: measurement times seem to cost trials once the gains are low (37 against 32 of 40, not significant), and the first loss came at 11.4 ms instead of 13.6 ms. Find out why, then gains that depend on the measured age of the state.
5. Replay of logs from a real joint.

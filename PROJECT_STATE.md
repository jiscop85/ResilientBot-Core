# Project state

Paused by the owner on 2026-12-29 at 01:40 (Tehran). The code is complete and tested; the held-out evaluation, the README and the release are not finished. This work lives on the branch `wip`; `main` holds the code as it was fixed before the held-out evaluation (`7e21d4e`).

## Done and verified

- Runtime (Rust), control engine (C++) and simulation (Python, MuJoCo) work together as three processes; protocol version 1.
- Three robots: joint, inverted pendulum, standing biped. 13 kinds of faults, recovery state machine, controlled stop.
- Tests, last complete run before the evaluation: 18 Rust, 10 C++, 21 Python (18 simulation and system, 3 learning), clippy and Ruff clean.
- Success criteria (`benchmarks/criteria.json`) committed before the held-out run and unchanged.
- Development trials: 20 pairs for each scenario and robot. Learned detectors trained (`results/detector-*.json`).
- Documents: `ARCHITECTURE.md`, `protocol/PROTOCOL.md`, `docs/THEORY.md`, `docs/FAULT_MODELS.md`, notices, citation, contributing.

## Held-out results so far (40 pairs per scenario, recovered trials, conventional / fault-aware)

Raw reports: `results/raw/*.json.gz`.

| Joint | | Pendulum | |
| --- | --- | --- | --- |
| nominal | 40 / 40 | nominal | 40 / 40 |
| encoder_bias | 14 / 40 | angle_bias | 28 / 40 |
| encoder_noise | 40 / 40 | angle_noise | 40 / 40 |
| encoder_dropout | 40 / 40 | angle_dropout | 40 / 40 |
| encoder_freeze | 0 / 40 | angle_freeze | 0 / 40 |
| message_delay | 35 / 40 | gyro_bias | 0 / 40 |
| message_loss | 40 / 40 | position_bias | 11 / 40 |
| weak_motor | 40 / 40 | message_delay | 40 / 40 |
| friction | 40 / 40 | message_loss | 40 / 40 |
| torque_limit | 35 / 35 | weak_motor | 32 / 40 |
| external_torque | 40 / 40 | friction | 38 / 40 |
| payload | 40 / 40 | force_limit | 35 / 35 |
| blow | 40 / 40 | external_force | 40 / 40 |
| bias_and_weak_motor | 4 / 40 | payload | 40 / 40 |
| temporary_bias | 40 / 40 | push | 34 / 34 |
| motor_nearly_dead | 0 / 3 | bias_and_weak_motor | 16 / 38 |
| noise_and_payload | 40 / 40 | temporary_bias | 40 / 40 |
| freeze_and_friction | 0 / 40 | motor_nearly_dead | 0 / 2 |
| | | delay_and_push | 36 / 40 |
| | | freeze_and_friction | 0 / 40 |

The biped run was stopped after about 300 of 1520 trials. It writes its report only at the end, so nothing of it was kept and nobody has looked at a result. It has to run again from the start; the same seeds give the same trials.

## Rules for whoever continues

- **Do not change `control-cpp/`, `runtime-rust/`, `robots.py`, `scenarios/` or the criteria before the biped run is finished.** Otherwise all held-out results have to be made again, on new seeds, because these seeds have been seen.
- Improvements of the method after that need a new version, tuned on development seeds and tested on a fresh seed range.
- Report also what does not get better: noise and dropout of the pendulum's angle sensor (slightly larger error), torque and force limits, simple pushes.

## Next steps, in this order

1. Finish the evaluation (about 25 minutes for the biped):

       scripts/build.sh
       build/runtime-rust/release/resilientbot bench biped --split test --trials 40 --jobs 2 --traces runs/test --out runs/test-biped.json
       scripts/stability.sh
       python3 -m resilientbot.analysis report

   This needs `runs/` with the traces of all three robots. If the folder is gone, run `scripts/benchmark.sh`, about 1 h 15 min on two free cores.
2. Read `results/REPORT.md` critically: every scenario where the fault-aware system is not better, precision and recall of the four detectors, calibration of the diagnosis.
3. Figures: look at `media/*.png`. Film: `MUJOCO_GL=egl python3 scripts/film.py --stills`, then without `--stills`. Still to change in `scripts/film.py`: last scene with seed 1010 (seed 1002 shows no difference), closer cameras for joint and pendulum, own scale for each plot (tilt of the biped about 0.2 rad, pole about 0.3 rad), "normal, compensating" as state while a fault is still there. In `models/make_biped.py`: a visible neck without mass, because the head floats; check afterwards that a trial still gives identical numbers. The film shows chosen development trials: say so next to it.
4. Write `README.md` (goal, problem, contribution without claims of novelty, film, architecture, install, quick start, results, limits, hardware outlook, references, who did what) and `docs/INTERVIEW.md`, plus `docs/METHOD.md` (experiments, statistics, sim-to-real limits).
5. `scripts/test.sh` and the CI workflow have not run yet. Test from a clean clone, then merge `wip` into `main` and watch CI.
6. Release `v0.1.0`, repository topics (the owner may have to set them), profile page.

## Known weak points

- A pendulum with a nearly dead motor falls nearly always; 2 or 3 "recoveries" there are the easy end of the range.
- Payloads and weak motors look alike at slow motion; the diagnosis then says "uncertain", by design.
- The biped foot forces are clipped, not optimised, so hard pushes are lost by both controllers. Stepping is not implemented, walking neither.
- `sensor` is sometimes named when the biped is pushed hard (development trials).
- Offsets that grow slowly are not detected.

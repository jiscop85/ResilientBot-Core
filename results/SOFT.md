# Would low gains all the time be enough?

Written by `scripts/soft.sh`.

The question, the controllers and the comparisons were fixed beforehand in `benchmarks/README.md`. Seeds from 2700000 on, 40 trials for each line and controller. Simulation only.

Recovered trials:

| Robot | Scenario | guarded | soft | fault-aware |
| --- | --- | --- | --- | --- |
| Standing biped | nominal | 40 | 40 | 40 |
| Standing biped | push | 28 | 27 | 28 |
| Standing biped | encoder_bias | 40 | 40 | 40 |
| Standing biped | encoder_noise | 31 | 38 | 40 |
| Standing biped | encoder_freeze_and_push | 27 | 30 | 29 |
| Standing biped | tilt_bias | 6 | 6 | 40 |
| Standing biped | message_delay | 13 | 38 | 33 |
| Standing biped | message_loss | 14 | 29 | 25 |
| Standing biped | weak_motor | 40 | 40 | 40 |
| Standing biped | weak_motor_and_push | 26 | 25 | 29 |
| Standing biped | torque_limit | 40 | 40 | 40 |
| Standing biped | friction | 40 | 40 | 40 |
| Standing biped | payload | 40 | 40 | 40 |
| Standing biped | lasting_force | 22 | 18 | 22 |
| Standing biped | bias_and_weak_motor | 40 | 40 | 40 |
| Standing biped | motor_dead | 25 | 23 | 35 |
| Standing biped | hard_push | 0 | 0 | 0 |
| Standing biped | noise_and_push | 30 | 34 | 34 |
| Standing biped | tilt_bias_and_payload | 0 | 0 | 40 |

## What low gains bring and cost

`soft` against `guarded`. RMSE ratio below 1: smaller error, only pairs in which neither fell.

| Robot | Scenario | p (Holm) | RMSE ratio | Pairs without a fall |
| --- | --- | --- | --- | --- |
| Standing biped | nominal | 1.000 | 1.00 (1.00–1.00) | 40 |
| Standing biped | push | 1.000 | 1.14 (1.04–1.28) | 26 |
| Standing biped | encoder_bias | 1.000 | 0.99 (0.99–0.99) | 40 |
| Standing biped | encoder_noise | 0.516 | 0.99 (0.99–1.00) | 33 |
| Standing biped | encoder_freeze_and_push | 1.000 | 1.13 (0.95–1.25) | 28 |
| Standing biped | tilt_bias | 1.000 | 1.01 (1.00–1.01) | 24 |
| Standing biped | message_delay | < 0.001 | 0.99 (0.99–1.00) | 13 |
| Standing biped | message_loss | 0.002 | 0.99 (0.95–1.00) | 14 |
| Standing biped | weak_motor | 1.000 | 0.99 (0.99–1.01) | 40 |
| Standing biped | weak_motor_and_push | 1.000 | 1.10 (1.01–1.34) | 24 |
| Standing biped | torque_limit | 1.000 | 0.99 (0.99–0.99) | 40 |
| Standing biped | friction | 1.000 | 0.99 (0.99–0.99) | 40 |
| Standing biped | payload | 1.000 | 1.02 (1.01–1.02) | 40 |
| Standing biped | lasting_force | 1.000 | 1.29 (1.22–1.33) | 18 |
| Standing biped | bias_and_weak_motor | 1.000 | 1.00 (0.99–1.00) | 40 |
| Standing biped | motor_dead | 1.000 | 1.00 (0.99–1.20) | 23 |
| Standing biped | hard_push | 1.000 | – | 0 |
| Standing biped | noise_and_push | 1.000 | 1.06 (0.97–1.30) | 30 |
| Standing biped | tilt_bias_and_payload | 1.000 | 1.01 (1.01–1.02) | 18 |

## What is left for the diagnosis

`fault_aware` against `soft`. RMSE ratio below 1: smaller error, only pairs in which neither fell.

| Robot | Scenario | p (Holm) | RMSE ratio | Pairs without a fall |
| --- | --- | --- | --- | --- |
| Standing biped | nominal | 1.000 | 1.00 (1.00–1.00) | 40 |
| Standing biped | push | 1.000 | 0.92 (0.82–0.99) | 26 |
| Standing biped | encoder_bias | 1.000 | 1.01 (1.01–1.01) | 40 |
| Standing biped | encoder_noise | 1.000 | 1.01 (1.00–1.01) | 39 |
| Standing biped | encoder_freeze_and_push | 1.000 | 0.92 (0.82–1.02) | 30 |
| Standing biped | tilt_bias | < 0.001 | 0.03 (0.02–0.04) | 24 |
| Standing biped | message_delay | 1.000 | 1.01 (1.01–1.01) | 33 |
| Standing biped | message_loss | 1.000 | 1.04 (1.02–1.11) | 26 |
| Standing biped | weak_motor | 1.000 | 1.01 (1.00–1.01) | 40 |
| Standing biped | weak_motor_and_push | 1.000 | 0.92 (0.75–1.10) | 25 |
| Standing biped | torque_limit | 1.000 | 1.01 (1.01–1.01) | 40 |
| Standing biped | friction | 1.000 | 1.01 (1.01–1.01) | 40 |
| Standing biped | payload | 1.000 | 0.98 (0.98–0.99) | 40 |
| Standing biped | lasting_force | 1.000 | 0.82 (0.77–0.88) | 18 |
| Standing biped | bias_and_weak_motor | 1.000 | 1.01 (1.00–1.01) | 40 |
| Standing biped | motor_dead | 0.017 | 1.02 (1.01–1.86) | 23 |
| Standing biped | hard_push | 1.000 | – | 0 |
| Standing biped | noise_and_push | 1.000 | 0.91 (0.84–1.11) | 34 |
| Standing biped | tilt_bias_and_payload | < 0.001 | 0.20 (0.16–0.23) | 18 |

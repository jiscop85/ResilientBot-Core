# Late and lost messages: which part helps?

Written by `scripts/timing.sh`.

The question, the controllers and the comparisons were fixed beforehand in `benchmarks/README.md`. Seeds from 1800000 on, 40 trials for each line and controller. Simulation only.

Recovered trials:

| Robot | Scenario | guarded | timed | untimed | fault-aware |
| --- | --- | --- | --- | --- | --- |
| Smart joint | message_delay | 34 | 40 | 34 | 40 |
| Smart joint | message_loss | 40 | 40 | 40 | 40 |
| Inverted pendulum | delay_and_push | 32 | 36 | 32 | 36 |
| Inverted pendulum | message_delay | 40 | 40 | 40 | 40 |
| Inverted pendulum | message_loss | 40 | 40 | 40 | 40 |
| Standing biped | message_delay | 5 | 5 | 37 | 32 |
| Standing biped | message_loss | 13 | 9 | 28 | 27 |

## Measurement times without a reaction

`timed` against `guarded`. RMSE ratio below 1: smaller error, only pairs in which neither fell.

| Robot | Scenario | p (Holm) | RMSE ratio | Pairs without a fall |
| --- | --- | --- | --- | --- |
| Smart joint | message_delay | 0.594 | 0.04 (0.03–0.05) | 40 |
| Smart joint | message_loss | 1.000 | 1.00 (1.00–1.00) | 40 |
| Inverted pendulum | delay_and_push | 1.000 | 1.04 (1.03–1.06) | 32 |
| Inverted pendulum | message_delay | 1.000 | 0.76 (0.74–0.80) | 40 |
| Inverted pendulum | message_loss | 1.000 | 1.00 (1.00–1.00) | 40 |
| Standing biped | message_delay | 1.000 | 1.00 (1.00–1.00) | 5 |
| Standing biped | message_loss | 1.000 | 1.06 (0.97–1.09) | 8 |

## Measurement times with a reaction

`fault_aware` against `untimed`. RMSE ratio below 1: smaller error, only pairs in which neither fell.

| Robot | Scenario | p (Holm) | RMSE ratio | Pairs without a fall |
| --- | --- | --- | --- | --- |
| Smart joint | message_delay | 0.594 | 0.04 (0.03–0.05) | 40 |
| Smart joint | message_loss | 1.000 | 1.00 (1.00–1.00) | 40 |
| Inverted pendulum | delay_and_push | 1.000 | 1.03 (1.01–1.04) | 32 |
| Inverted pendulum | message_delay | 1.000 | 0.76 (0.74–0.80) | 40 |
| Inverted pendulum | message_loss | 1.000 | 1.00 (1.00–1.00) | 40 |
| Standing biped | message_delay | 1.000 | 1.00 (1.00–1.00) | 32 |
| Standing biped | message_loss | 1.000 | 1.05 (1.02–1.10) | 28 |

## Reaction without measurement times

`untimed` against `guarded`. RMSE ratio below 1: smaller error, only pairs in which neither fell.

| Robot | Scenario | p (Holm) | RMSE ratio | Pairs without a fall |
| --- | --- | --- | --- | --- |
| Smart joint | message_delay | 1.000 | 1.00 (1.00–1.00) | 40 |
| Smart joint | message_loss | 1.000 | 1.00 (1.00–1.00) | 40 |
| Inverted pendulum | delay_and_push | 1.000 | 0.98 (0.97–0.98) | 32 |
| Inverted pendulum | message_delay | 1.000 | 1.00 (1.00–1.00) | 40 |
| Inverted pendulum | message_loss | 1.000 | 1.00 (1.00–1.00) | 40 |
| Standing biped | message_delay | < 0.001 | 1.00 (1.00–1.01) | 5 |
| Standing biped | message_loss | 0.001 | 0.98 (0.90–1.00) | 14 |

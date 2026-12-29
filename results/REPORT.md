# Results of the held-out evaluation

Written by `python -m resilientbot.analysis report`. Success criteria: `benchmarks/criteria.json`, fixed before this run. Every line compares three controllers on the same robots, missions, faults and random numbers: conventional, guarded (conventional with the usual sensor checks, added later, see `benchmarks/README.md`) and fault-aware. p: exact McNemar test, fault-aware against the other one, Holm-corrected within each robot. RMSE ratio: fault-aware / other controller, median over pairs in which neither fell, with a bootstrap interval; below 1 is better. A recovery time of 0 means that the error never left the allowed band. Falls: the pole or robot fell, or the joint or cart left its range.

## Overview

- 57 scenarios. Success differs significantly in 15: the fault-aware system is better in 15 and worse in 0.
- Significantly better: smart joint encoder_bias (14 → 40 of 40); smart joint encoder_freeze (0 → 40 of 40); smart joint bias_and_weak_motor (4 → 40 of 40); smart joint freeze_and_friction (0 → 40 of 40); inverted pendulum angle_bias (28 → 40 of 40); inverted pendulum angle_freeze (0 → 40 of 40); inverted pendulum gyro_bias (0 → 40 of 40); inverted pendulum position_bias (11 → 40 of 40); inverted pendulum bias_and_weak_motor (16 → 38 of 40); inverted pendulum freeze_and_friction (0 → 40 of 40); standing biped encoder_noise (30 → 40 of 40); standing biped tilt_bias (6 → 40 of 40); standing biped message_delay (7 → 32 of 40); standing biped message_loss (17 → 28 of 40); standing biped tilt_bias_and_payload (2 → 40 of 40).
- Fewer successes than the conventional controller, significant or not: standing biped lasting_force (34 → 33 of 40).
- Larger tracking error (interval of the RMSE ratio above 1): smart joint encoder_dropout (1.03); smart joint motor_nearly_dead (1.14); inverted pendulum angle_noise (1.12); inverted pendulum angle_dropout (1.17); standing biped push (1.03); standing biped encoder_freeze_and_push (1.05).
- Fewer than 90 % successes with fault handling: smart joint torque_limit (35 of 40); smart joint motor_nearly_dead (3 of 40); inverted pendulum force_limit (35 of 40); inverted pendulum push (34 of 40); inverted pendulum motor_nearly_dead (2 of 40); standing biped push (27 of 40); standing biped encoder_freeze_and_push (32 of 40); standing biped message_delay (32 of 40); standing biped message_loss (28 of 40); standing biped weak_motor_and_push (24 of 40); standing biped lasting_force (33 of 40); standing biped hard_push (0 of 40); standing biped noise_and_push (32 of 40).

Against the conventional controller with sensor checks (guarded):

- Significantly better in 8: inverted pendulum angle_bias (28 → 40 of 40); inverted pendulum gyro_bias (0 → 40 of 40); inverted pendulum position_bias (11 → 40 of 40); inverted pendulum bias_and_weak_motor (16 → 38 of 40); standing biped tilt_bias (6 → 40 of 40); standing biped message_delay (6 → 32 of 40); standing biped message_loss (17 → 28 of 40); standing biped tilt_bias_and_payload (2 → 40 of 40).
- Significantly worse in 0: none.
- Fewer successes, significant or not: standing biped lasting_force (34 → 33 of 40).

## Smart joint

| Scenario | Conventional | Guarded | Fault-aware | p, conventional | p, guarded | RMSE ratio, conventional | RMSE ratio, guarded | Largest error, rad | Recovery time, s | Falls |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| nominal | 40/40 | 40/40 | 40/40 | 1.000 | 1.000 | 1.00 (1.00–1.00) | 1.00 (1.00–1.00) | 0.001 / 0.001 / 0.001 | – / – / – | 0 / 0 / 0 |
| encoder_bias | 14/40 | 40/40 | 40/40 | < 0.001 | 1.000 | 0.01 (0.01–0.01) | 1.00 (1.00–1.00) | 0.092 / 0.002 / 0.002 | 0.00 / 0.00 / 0.00 | 0 / 0 / 0 |
| encoder_noise | 40/40 | 40/40 | 40/40 | 1.000 | 1.000 | 0.05 (0.04–0.07) | 0.97 (0.97–0.99) | 0.038 / 0.002 / 0.002 | 0.00 / 0.00 / 0.00 | 0 / 0 / 0 |
| encoder_dropout | 40/40 | 40/40 | 40/40 | 1.000 | 1.000 | 1.03 (1.01–1.07) | 1.03 (1.01–1.07) | 0.001 / 0.001 / 0.002 | 0.00 / 0.00 / 0.00 | 0 / 0 / 0 |
| encoder_freeze | 0/40 | 40/40 | 40/40 | < 0.001 | 1.000 | 0.00 (0.00–0.00) | 1.00 (1.00–1.00) | 1.179 / 0.002 / 0.002 | – / 0.00 / 0.00 | 7 / 0 / 0 |
| message_delay | 35/40 | 35/40 | 40/40 | 0.875 | 1.000 | 0.04 (0.03–0.05) | 0.04 (0.03–0.05) | 0.035 / 0.035 / 0.002 | 0.00 / 0.00 / 0.00 | 0 / 0 / 0 |
| message_loss | 40/40 | 40/40 | 40/40 | 1.000 | 1.000 | 1.00 (1.00–1.00) | 1.00 (1.00–1.00) | 0.002 / 0.002 / 0.002 | 0.00 / 0.00 / 0.00 | 0 / 0 / 0 |
| weak_motor | 40/40 | 40/40 | 40/40 | 1.000 | 1.000 | 0.40 (0.31–0.57) | 0.40 (0.31–0.57) | 0.017 / 0.017 / 0.013 | 0.00 / 0.00 / 0.00 | 0 / 0 / 0 |
| friction | 40/40 | 40/40 | 40/40 | 1.000 | 1.000 | 0.27 (0.26–0.28) | 0.27 (0.26–0.28) | 0.057 / 0.057 / 0.025 | 1.88 / 1.88 / 0.00 | 0 / 0 / 0 |
| torque_limit | 35/40 | 35/40 | 35/40 | 1.000 | 1.000 | 1.00 (1.00–1.00) | 1.00 (1.00–1.00) | 0.001 / 0.001 / 0.001 | 0.00 / 0.00 / 0.00 | 0 / 0 / 0 |
| external_torque | 40/40 | 40/40 | 40/40 | 1.000 | 1.000 | 0.46 (0.45–0.46) | 0.46 (0.45–0.46) | 0.030 / 0.030 / 0.026 | 0.00 / 0.00 / 0.00 | 0 / 0 / 0 |
| payload | 40/40 | 40/40 | 40/40 | 1.000 | 1.000 | 0.32 (0.30–0.34) | 0.32 (0.30–0.34) | 0.027 / 0.027 / 0.020 | 0.00 / 0.00 / 0.00 | 0 / 0 / 0 |
| blow | 40/40 | 40/40 | 40/40 | 1.000 | 1.000 | 0.86 (0.82–0.88) | 0.63 (0.60–0.69) | 0.192 / 0.266 / 0.174 | 0.22 / 0.25 / 0.20 | 0 / 0 / 0 |
| bias_and_weak_motor | 4/40 | 40/40 | 40/40 | < 0.001 | 1.000 | 0.04 (0.03–0.05) | 0.40 (0.33–0.57) | 0.121 / 0.019 / 0.014 | 0.00 / 0.00 / 0.00 | 0 / 0 / 0 |
| temporary_bias | 40/40 | 40/40 | 40/40 | 1.000 | 1.000 | 0.01 (0.01–0.01) | 1.01 (0.99–1.03) | 0.087 / 0.001 / 0.001 | 1.87 / 0.00 / 0.00 | 0 / 0 / 0 |
| motor_nearly_dead | 0/40 | 0/40 | 3/40 | 1.000 | 1.000 | 1.14 (1.05–1.30) | 1.14 (1.05–1.30) | 0.511 / 0.511 / 0.586 | – / – / 2.65 | 0 / 0 / 0 |
| noise_and_payload | 40/40 | 40/40 | 40/40 | 1.000 | 1.000 | 0.25 (0.23–0.27) | 0.31 (0.27–0.35) | 0.035 / 0.025 / 0.016 | 0.00 / 0.00 / 0.00 | 0 / 0 / 0 |
| freeze_and_friction | 0/40 | 40/40 | 40/40 | < 0.001 | 1.000 | 0.01 (0.01–0.01) | 0.27 (0.26–0.29) | 1.372 / 0.050 / 0.022 | – / 0.00 / 0.00 | 7 / 0 / 0 |

| Detector | Recall | Precision | Trials with a false alarm | Median delay, ms | 90 % within, ms |
| --- | --- | --- | --- | --- | --- |
| threshold | 52.6 % | 100.0 % | 0 of 720 | 41 | 466 |
| residual | 94.6 % | 100.0 % | 0 of 720 | 30 | 92 |
| statistical | 75.9 % | 100.0 % | 0 of 720 | 36 | 156 |
| learned | 95.1 % | 100.0 % | 0 of 720 | 24 | 79 |

A false alarm is one before the fault or in a trial without a fault: 39 minutes of robot time in total.

Faults that are often missed (alarms / trials):

| Scenario | threshold | residual | statistical | learned |
| --- | --- | --- | --- | --- |
| torque_limit | 5/40 | 7/40 | 0/40 | 7/40 |

| Diagnosis of single faults | Trials with an alarm | Names a cause (≥ 0.7) | Right when it does |
| --- | --- | --- | --- |
| physics | 523 | 74 % | 94 % |
| learned | 527 | 71 % | 89 % |

## Inverted pendulum

| Scenario | Conventional | Guarded | Fault-aware | p, conventional | p, guarded | RMSE ratio, conventional | RMSE ratio, guarded | Largest error, m | Recovery time, s | Falls |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| nominal | 40/40 | 40/40 | 40/40 | 1.000 | 1.000 | 1.00 (1.00–1.00) | 1.00 (1.00–1.00) | 0.080 / 0.080 / 0.080 | – / – / – | 0 / 0 / 0 |
| angle_bias | 28/40 | 28/40 | 40/40 | 0.007 | 0.008 | 0.14 (0.12–0.24) | 0.14 (0.12–0.24) | 0.200 / 0.200 / 0.030 | 2.12 / 2.13 / 0.00 | 0 / 0 / 0 |
| angle_noise | 40/40 | 40/40 | 40/40 | 1.000 | 1.000 | 1.12 (1.03–1.25) | 0.97 (0.84–1.08) | 0.035 / 0.038 / 0.034 | 0.00 / 0.00 / 0.00 | 0 / 0 / 0 |
| angle_dropout | 40/40 | 40/40 | 40/40 | 1.000 | 1.000 | 1.17 (1.07–1.39) | 1.17 (1.07–1.39) | 0.027 / 0.027 / 0.033 | 0.00 / 0.00 / 0.00 | 0 / 0 / 0 |
| angle_freeze | 0/40 | 40/40 | 40/40 | < 0.001 | 1.000 | – | 0.97 (0.96–0.99) | 18.459 / 0.036 / 0.035 | – / 0.00 / 0.00 | 40 / 0 / 0 |
| gyro_bias | 0/40 | 0/40 | 40/40 | < 0.001 | < 0.001 | 0.05 (0.03–0.08) | 0.05 (0.03–0.08) | 1.397 / 1.390 / 0.031 | – / – / 0.00 | 22 / 22 / 0 |
| position_bias | 11/40 | 11/40 | 40/40 | < 0.001 | < 0.001 | 0.08 (0.07–0.10) | 0.08 (0.07–0.10) | 0.224 / 0.225 / 0.028 | 0.78 / 0.85 / 0.00 | 0 / 0 / 0 |
| message_delay | 40/40 | 40/40 | 40/40 | 1.000 | 1.000 | 0.80 (0.75–0.82) | 0.80 (0.75–0.82) | 0.031 / 0.031 / 0.028 | 0.00 / 0.00 / 0.00 | 0 / 0 / 0 |
| message_loss | 40/40 | 40/40 | 40/40 | 1.000 | 1.000 | 1.00 (1.00–1.01) | 1.00 (1.00–1.01) | 0.026 / 0.026 / 0.026 | 0.00 / 0.00 / 0.00 | 0 / 0 / 0 |
| weak_motor | 32/40 | 32/40 | 40/40 | 0.109 | 0.125 | 1.00 (0.69–1.00) | 1.00 (0.69–1.00) | 0.059 / 0.059 / 0.039 | 0.00 / 0.00 / 0.00 | 7 / 7 / 0 |
| friction | 38/40 | 38/40 | 40/40 | 1.000 | 1.000 | 0.32 (0.27–0.38) | 0.32 (0.27–0.38) | 0.096 / 0.096 / 0.040 | 0.00 / 0.00 / 0.00 | 0 / 0 / 0 |
| force_limit | 35/40 | 35/40 | 35/40 | 1.000 | 1.000 | 1.00 (1.00–1.01) | 1.00 (1.00–1.01) | 0.028 / 0.028 / 0.028 | 0.00 / 0.00 / 0.00 | 5 / 5 / 5 |
| external_force | 40/40 | 40/40 | 40/40 | 1.000 | 1.000 | 0.43 (0.33–0.52) | 0.43 (0.33–0.52) | 0.078 / 0.078 / 0.035 | 0.00 / 0.00 / 0.00 | 0 / 0 / 0 |
| payload | 40/40 | 40/40 | 40/40 | 1.000 | 1.000 | 1.00 (1.00–1.00) | 1.00 (1.00–1.00) | 0.026 / 0.026 / 0.026 | 0.00 / 0.00 / 0.00 | 0 / 0 / 0 |
| push | 34/40 | 34/40 | 34/40 | 1.000 | 1.000 | 0.97 (0.96–0.98) | 0.97 (0.96–0.98) | 0.390 / 0.390 / 0.381 | 1.95 / 1.95 / 1.94 | 6 / 6 / 6 |
| bias_and_weak_motor | 16/40 | 16/40 | 38/40 | < 0.001 | < 0.001 | 0.19 (0.13–0.28) | 0.19 (0.13–0.28) | 0.294 / 0.294 / 0.041 | 1.98 / 2.00 / 0.00 | 10 / 10 / 2 |
| temporary_bias | 40/40 | 40/40 | 40/40 | 1.000 | 1.000 | 0.12 (0.10–0.19) | 0.12 (0.10–0.19) | 0.212 / 0.211 / 0.028 | 4.02 / 4.04 / 0.00 | 0 / 0 / 0 |
| motor_nearly_dead | 0/40 | 0/40 | 2/40 | 1.000 | 1.000 | – | – | 8.692 / 8.692 / 0.658 | – / – / 0.00 | 40 / 40 / 38 |
| delay_and_push | 36/40 | 36/40 | 40/40 | 1.000 | 1.000 | 1.00 (0.99–1.02) | 1.00 (0.99–1.02) | 0.393 / 0.393 / 0.380 | 2.96 / 2.96 / 3.38 | 4 / 4 / 0 |
| freeze_and_friction | 0/40 | 37/40 | 40/40 | < 0.001 | 1.000 | – | 0.49 (0.46–0.61) | 34.209 / 0.092 / 0.047 | – / 0.00 / 0.00 | 40 / 0 / 0 |

| Detector | Recall | Precision | Trials with a false alarm | Median delay, ms | 90 % within, ms |
| --- | --- | --- | --- | --- | --- |
| threshold | 22.6 % | 100.0 % | 0 of 800 | 1120 | 2599 |
| residual | 87.8 % | 100.0 % | 0 of 800 | 14 | 208 |
| statistical | 69.1 % | 100.0 % | 0 of 800 | 56 | 1006 |
| learned | 71.3 % | 100.0 % | 0 of 800 | 162 | 788 |

A false alarm is one before the fault or in a trial without a fault: 45 minutes of robot time in total.

Faults that are often missed (alarms / trials):

| Scenario | threshold | residual | statistical | learned |
| --- | --- | --- | --- | --- |
| weak_motor | 0/40 | 22/40 | 22/40 | 27/40 |
| friction | 0/40 | 29/40 | 29/40 | 40/40 |
| force_limit | 5/40 | 18/40 | 0/40 | 17/40 |
| payload | 0/40 | 0/40 | 0/40 | 0/40 |

| Diagnosis of single faults | Trials with an alarm | Names a cause (≥ 0.7) | Right when it does |
| --- | --- | --- | --- |
| physics | 547 | 91 % | 94 % |
| learned | 431 | 72 % | 98 % |

## Standing biped

| Scenario | Conventional | Guarded | Fault-aware | p, conventional | p, guarded | RMSE ratio, conventional | RMSE ratio, guarded | Largest error, m | Recovery time, s | Falls |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| nominal | 40/40 | 40/40 | 40/40 | 1.000 | 1.000 | 1.00 (1.00–1.00) | 1.00 (1.00–1.00) | 0.002 / 0.002 / 0.002 | – / – / – | 0 / 0 / 0 |
| push | 27/40 | 27/40 | 27/40 | 1.000 | 1.000 | 1.03 (1.01–1.05) | 1.03 (1.01–1.05) | 0.032 / 0.032 / 0.032 | 0.00 / 0.00 / 0.00 | 13 / 13 / 13 |
| encoder_bias | 33/40 | 40/40 | 40/40 | 0.188 | 1.000 | 0.12 (0.08–0.24) | 1.00 (1.00–1.00) | 0.015 / 0.002 / 0.002 | 0.00 / 0.00 / 0.00 | 0 / 0 / 0 |
| encoder_noise | 30/40 | 33/40 | 40/40 | 0.029 | 0.234 | 0.44 (0.15–0.83) | 1.00 (1.00–1.00) | 0.021 / 0.002 / 0.002 | 0.00 / 0.00 / 0.00 | 8 / 7 / 0 |
| encoder_freeze_and_push | 23/40 | 31/40 | 32/40 | 0.055 | 1.000 | 1.05 (1.02–1.10) | 1.02 (1.00–1.04) | 0.047 / 0.030 / 0.030 | 0.00 / 0.00 / 0.00 | 17 / 8 / 8 |
| tilt_bias | 6/40 | 6/40 | 40/40 | < 0.001 | < 0.001 | 0.03 (0.02–0.04) | 0.03 (0.02–0.04) | 0.085 / 0.085 / 0.002 | 0.00 / 0.00 / 0.00 | 15 / 14 / 0 |
| message_delay | 7/40 | 6/40 | 32/40 | < 0.001 | < 0.001 | 0.10 (0.06–0.13) | 1.00 (0.99–1.01) | 0.057 / 0.612 / 0.002 | 0.00 / 0.00 / 0.00 | 17 / 34 / 8 |
| message_loss | 17/40 | 17/40 | 28/40 | 0.016 | 0.016 | 1.02 (0.96–1.04) | 1.02 (0.98–1.04) | 0.616 / 0.569 / 0.004 | 0.00 / 0.00 / 0.00 | 22 / 23 / 12 |
| weak_motor | 40/40 | 40/40 | 40/40 | 1.000 | 1.000 | 1.00 (1.00–1.00) | 1.00 (1.00–1.00) | 0.002 / 0.002 / 0.002 | 0.00 / 0.00 / 0.00 | 0 / 0 / 0 |
| weak_motor_and_push | 23/40 | 23/40 | 24/40 | 1.000 | 1.000 | 1.04 (1.00–1.13) | 1.05 (1.00–1.13) | 0.050 / 0.050 / 0.042 | 0.00 / 0.00 / 0.00 | 16 / 17 / 15 |
| torque_limit | 40/40 | 40/40 | 40/40 | 1.000 | 1.000 | 1.00 (1.00–1.00) | 1.00 (1.00–1.00) | 0.002 / 0.002 / 0.002 | 0.00 / 0.00 / 0.00 | 0 / 0 / 0 |
| friction | 40/40 | 40/40 | 40/40 | 1.000 | 1.000 | 1.00 (1.00–1.00) | 1.00 (1.00–1.00) | 0.002 / 0.002 / 0.002 | 0.00 / 0.00 / 0.00 | 0 / 0 / 0 |
| payload | 40/40 | 40/40 | 40/40 | 1.000 | 1.000 | 1.00 (1.00–1.00) | 1.00 (1.00–1.00) | 0.013 / 0.013 / 0.013 | 0.00 / 0.00 / 0.00 | 0 / 0 / 0 |
| lasting_force | 34/40 | 34/40 | 33/40 | 1.000 | 1.000 | 1.00 (1.00–1.00) | 1.00 (1.00–1.00) | 0.009 / 0.009 / 0.009 | 0.00 / 0.00 / 0.00 | 6 / 6 / 7 |
| bias_and_weak_motor | 32/40 | 40/40 | 40/40 | 0.102 | 1.000 | 0.13 (0.06–0.23) | 1.00 (1.00–1.00) | 0.021 / 0.002 / 0.002 | 0.00 / 0.00 / 0.00 | 1 / 0 / 0 |
| motor_dead | 30/40 | 30/40 | 36/40 | 0.344 | 0.438 | 1.94 (1.00–4.11) | 1.94 (1.00–4.11) | 0.003 / 0.003 / 0.011 | 0.00 / 0.00 / 0.00 | 10 / 10 / 4 |
| hard_push | 0/40 | 0/40 | 0/40 | 1.000 | 1.000 | – | – | 0.632 / 0.626 / 0.549 | – / – / – | 40 / 40 / 40 |
| noise_and_push | 26/40 | 27/40 | 32/40 | 0.344 | 1.000 | 0.81 (0.49–0.90) | 1.02 (0.99–1.07) | 0.051 / 0.036 / 0.033 | 0.00 / 0.00 / 0.00 | 10 / 13 / 8 |
| tilt_bias_and_payload | 2/40 | 2/40 | 40/40 | < 0.001 | < 0.001 | 0.21 (0.17–0.25) | 0.21 (0.17–0.25) | 0.065 / 0.064 / 0.012 | 1.28 / 1.32 / 0.00 | 7 / 6 / 0 |

| Detector | Recall | Precision | Trials with a false alarm | Median delay, ms | 90 % within, ms |
| --- | --- | --- | --- | --- | --- |
| threshold | 43.1 % | 100.0 % | 0 of 760 | 47 | 1801 |
| residual | 74.3 % | 100.0 % | 0 of 760 | 10 | 192 |
| statistical | 65.1 % | 100.0 % | 0 of 760 | 34 | 1725 |
| learned | 77.4 % | 99.8 % | 1 of 760 | 56 | 1490 |

A false alarm is one before the fault or in a trial without a fault: 29 minutes of robot time in total.

Faults that are often missed (alarms / trials):

| Scenario | threshold | residual | statistical | learned |
| --- | --- | --- | --- | --- |
| weak_motor | 0/40 | 7/40 | 0/40 | 17/40 |
| torque_limit | 0/40 | 4/40 | 1/40 | 8/40 |
| friction | 0/40 | 0/40 | 0/40 | 0/40 |
| payload | 0/40 | 0/40 | 0/40 | 40/40 |
| lasting_force | 7/40 | 16/40 | 16/40 | 40/40 |
| motor_dead | 6/40 | 28/40 | 28/40 | 29/40 |

| Diagnosis of single faults | Trials with an alarm | Names a cause (≥ 0.7) | Right when it does |
| --- | --- | --- | --- |
| physics | 335 | 61 % | 99 % |
| learned | 357 | 100 % | 99 % |

## Where the limits are

Severities of the held-out trials that each controller mastered and lost, for scenarios with one fault and at least one loss. Units: `docs/FAULT_MODELS.md`. Overlapping ranges mean that something else also decides, for example direction or moment. This table describes the trials afterwards, it was not part of the plan.

| Robot | Scenario | Conventional: mastered | lost | Guarded: mastered | lost | Fault-aware: mastered | lost |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Smart joint | encoder_bias | 0.0546 to 0.097 | 0.115 to 0.34 | 0.0546 to 0.34 | – | 0.0546 to 0.34 | – |
| Smart joint | message_delay | 0.00852 to 0.035 | 0.0364 to 0.0399 | 0.00852 to 0.035 | 0.0364 to 0.0399 | 0.00852 to 0.0399 | – |
| Smart joint | torque_limit | 0.221 to 0.494 | 0.22 to 0.239 | 0.221 to 0.494 | 0.22 to 0.239 | 0.221 to 0.494 | 0.22 to 0.239 |
| Smart joint | motor_nearly_dead | – | 0.0545 to 0.186 | – | 0.0545 to 0.186 | 0.156 to 0.186 | 0.0545 to 0.183 |
| Inverted pendulum | angle_bias | 0.023 to 0.0937 | 0.1 to 0.138 | 0.023 to 0.0937 | 0.1 to 0.138 | 0.023 to 0.138 | – |
| Inverted pendulum | gyro_bias | – | 0.228 to 1.38 | – | 0.228 to 1.38 | 0.228 to 1.38 | – |
| Inverted pendulum | position_bias | 0.0405 to 0.104 | 0.106 to 0.3 | 0.0405 to 0.104 | 0.106 to 0.3 | 0.0405 to 0.3 | – |
| Inverted pendulum | weak_motor | 0.26 to 0.666 | 0.164 to 0.252 | 0.26 to 0.666 | 0.164 to 0.252 | 0.164 to 0.666 | – |
| Inverted pendulum | friction | 0.831 to 3.87 | 3.61 to 3.99 | 0.831 to 3.87 | 3.61 to 3.99 | 0.831 to 3.99 | – |
| Inverted pendulum | force_limit | 0.0532 to 0.147 | 0.0472 to 0.0581 | 0.0532 to 0.147 | 0.0472 to 0.0581 | 0.0532 to 0.147 | 0.0472 to 0.0581 |
| Inverted pendulum | push | 0.879 to 3.98 | 2.95 to 4 | 0.879 to 3.98 | 2.95 to 4 | 0.879 to 3.98 | 2.95 to 4 |
| Inverted pendulum | motor_nearly_dead | – | 0.0442 to 0.167 | – | 0.0442 to 0.167 | 0.162 to 0.167 | 0.0442 to 0.165 |
| Standing biped | push | 32 to 107 | 75.4 to 110 | 32 to 107 | 75.4 to 110 | 32 to 107 | 75.4 to 110 |
| Standing biped | encoder_bias | 0.0951 to 0.389 | 0.333 to 0.363 | 0.0951 to 0.389 | – | 0.0951 to 0.389 | – |
| Standing biped | encoder_noise | 0.0223 to 0.0976 | 0.0566 to 0.0993 | 0.0223 to 0.0993 | 0.0251 to 0.0915 | 0.0223 to 0.0993 | – |
| Standing biped | tilt_bias | 0.0437 to 0.0572 | 0.0636 to 0.199 | 0.0437 to 0.0572 | 0.0636 to 0.199 | 0.0437 to 0.199 | – |
| Standing biped | message_delay | 0.00518 to 0.00758 | 0.00793 to 0.016 | 0.00518 to 0.00689 | 0.00758 to 0.016 | 0.00518 to 0.0148 | 0.013 to 0.016 |
| Standing biped | message_loss | 0.434 to 0.717 | 0.638 to 0.941 | 0.434 to 0.671 | 0.638 to 0.941 | 0.434 to 0.769 | 0.804 to 0.941 |
| Standing biped | lasting_force | 8.18 to 22 | 22.3 to 29.8 | 8.18 to 22 | 22.3 to 29.8 | 8.18 to 22 | 18.1 to 29.8 |
| Standing biped | motor_dead | 0.000554 to 0.119 | 0.00851 to 0.0996 | 0.000554 to 0.119 | 0.00851 to 0.0996 | 0.000554 to 0.119 | 0.00851 to 0.0399 |
| Standing biped | hard_push | – | 132 to 240 | – | 132 to 240 | – | 132 to 240 |

## Cost on the host

x86_64, Linux, Python 3.13.18. Wall-clock times, no real-time guarantee.

| Robot | Control, median / 99 %, µs | Whole tick, median / 99 %, µs | Peak memory: runtime, simulation, control, MB |
| --- | --- | --- | --- |
| Smart joint | 40 / 95 | 133 / 295 | 10, 67, 4 |
| Inverted pendulum | 44 / 106 | 145 / 328 | 11, 67, 4 |
| Standing biped | 86 / 145 | 583 / 745 | 11, 70, 4 |

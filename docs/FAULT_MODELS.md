# Fault models

A scenario file lists faults. The seed of a trial draws every open choice: severity, sign, place, start and duration. The same seed gives both controllers the same choices.

| `kind` | Effect | Severity | Where it acts |
| --- | --- | --- | --- |
| `sensor_bias` | constant offset on one sensor | rad, rad/s or m | runtime |
| `sensor_noise` | additional Gaussian noise | standard deviation | runtime |
| `sensor_dropout` | value missing | probability per sample | runtime |
| `sensor_freeze` | sensor repeats its last value | unused | runtime |
| `comm_delay` | every observation arrives late, with its time of measurement | s | runtime |
| `comm_loss` | whole observation lost | probability per message | runtime |
| `effectiveness` | motor gives a constant share of its torque; the measured current looks normal | share left, 0 to 1 | simulation |
| `saturation` | torque limit reduced; visible in the current | share left, 0 to 1 | simulation |
| `friction` | more Coulomb friction in a joint | N m or N | simulation |
| `external_torque` | constant torque or force on a joint from outside | N m or N | simulation |
| `payload` | additional mass: at the tip of the link, at the tip of the pole, or 12 cm in front of the trunk | kg | simulation |
| `push` | force on the pole or the chest; `index` 0 forwards, 1 sideways | N | simulation |
| `controller_crash` | the control process is killed | unused | runtime |

Several faults in one scenario act at the same time.

**Start and end.** `start` is `{"at": 2.5}`, a range `{"at": [2.5, 3.5]}`, or a condition on a true signal: `{"above": {"index": 0, "level": 0.5}}`, `{"below": …}`. A fault ends after `duration` or when the condition in `stop` holds. Each fault happens once.

**Development and test.** `severity` applies to development trials, `severity_test` to held-out trials. The held-out ranges reach further on both sides, so that the test also contains weaker faults, which are harder to see, and stronger ones, which are harder to survive.

**What healthy means.** Also without a fault, no robot equals its data sheet. Every trial draws masses within ±5 %, friction and damping within ±25 %, and small offsets for the sensors. The controllers only know the nominal values. Otherwise every residual would be zero by construction, and detection would look easier than it is.

## Simplifications

- Faults start suddenly. Slowly growing ones are not tested, and an offset that grows slower than the filter follows would not be found by the present method.
- A weak motor loses the same share at every speed. Heat is not modelled.
- The motor side encoder sits on the joint, without gear elasticity or backlash.
- A biased tilt sensor keeps its offset; vibration is not modelled.

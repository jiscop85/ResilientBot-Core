# Protocol, version 1

The runtime (Rust) starts two workers and talks to each over its standard input and output: the simulation (`python -m resilientbot.server`) and the control engine (`build/control-cpp/rb_control`, C++). One message is one JSON object on one line. Every request gets exactly one answer, so a missing answer is always noticed. Workers write diagnostics to standard error only.

Every message has `v` (protocol version, 1) and `type`. A worker answers a message it cannot use with `{"v":1,"type":"error","message":"…"}` and stays alive.

**Units:** s, m, rad, kg, N, N m. **Times** are simulation time; host time appears only in the latency figures of a report.

## Runtime and simulation

| Message | Fields |
| --- | --- |
| `configure` | `model`, `seed`, `control_dt`, `initial` (start values of positions, then speeds; may be empty) |
| → `ready` | `actuators`, `limits` |
| `step` | `seq` (0, 1, 2, …), `u` (one command per actuator), `plant` (physical faults, below) |
| → `observation` | `seq`, `t`, `channels`, `truth` |
| `shutdown` | no answer, the process ends |

Step 0 returns the start state without moving. `plant` holds, per actuator, `effectiveness` (share of the torque that arrives), `limit` (share of the nominal limit), `friction` and `external` (N m or N), and `payload` (kg) and `push` (N, world axes).

## Runtime and control engine

| Message | Fields |
| --- | --- |
| `configure` | `model`, `controller` (`baseline`, `guarded`, `soft` (biped only), `timed`, `untimed` or `fault_aware`), `control_dt` |
| → `ready` | `info`: gains and poles |
| `observation` | `seq`, `t`, `t_measured` (null when nothing arrived), `channels`, `reference` (position, speed, acceleration), `mode` |
| → `command` | `seq`, `u`, `health` |
| `shutdown` | no answer, the process ends |

`channels` maps a sensor group to a list; a value is `null` when it is missing. `mode` is the decision of the supervisor: `state`, `accommodate` (findings to compensate), `scale` (0 to 1, on the demanded motion) and `stop`.

`health` carries `findings` (for example `sensor:q_link:0`, `dynamics`, `saturation`, `comm`), `alarms` of the three online detectors, `causes` (probabilities that add up to one), `capable`, `on_target`, `fall_predicted`, `at_rest`, `estimate` and `features`.

| Robot | Channels |
| --- | --- |
| `joint` | `q_link`, `q_motor` (rad), `torque` (N m, from the motor current) |
| `cartpole` | `x` (m), `theta` (rad), `gyro` (rad/s), `torque` (N, from the motor current) |
| `biped` | `q_link`, `q_motor` (10 × rad), `torque` (10 × N m, behind the gears), `tilt` (roll and pitch, rad), `gyro` (3 × rad/s) |

## What cannot leak

`truth` and `plant` exist only between runtime and simulation. The type `ToControl` in `runtime-rust/src/protocol.rs` has no field for them, and a test checks the text of the message. A detector can therefore not see which fault was injected.

## When something breaks

| Event | Reaction of the runtime |
| --- | --- |
| Value not finite or beyond 10⁴ | becomes `null`, counted in the report |
| Command with a wrong `seq`, length or number | the last good command is held, event `bad_command` |
| Command beyond the limits | clipped |
| Control engine ends, is silent past its deadline, or sends no valid message | restarted and configured anew; 0.05 s of simulation pass with the last command; at most three times |
| Simulation fails in any of these ways | the trial ends with an error, no result is written |

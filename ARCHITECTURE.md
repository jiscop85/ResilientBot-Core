# Architecture

```mermaid
flowchart LR
  subgraph R[Runtime, Rust]
    S[Scenario and seed] --> F[Fault injection]
    F --> V[Supervisor and watchdog]
    V --> M[Metrics and events]
  end
  P[Simulation, Python and MuJoCo] -- observation and truth --> F
  F -- damaged observation, mode --> C[Control engine, C++]
  C -- command, health --> V
  V -- command, plant faults --> P
  M --> A[Analysis and learned detector, Python]
```

| Part | Language | Why this language | Does |
| --- | --- | --- | --- |
| `runtime-rust/` | Rust | owns processes and state that must not be corrupted; typed messages, exhaustive state machine | clock, faults, watchdog, recovery decisions, paired trials |
| `control-cpp/` | C++20, Eigen | small matrices at 500 Hz, as on a robot controller | filters, controllers, diagnosis |
| `simulation-python/` | Python | MuJoCo, SciPy and Matplotlib | robots, learned detector, statistics, figures |

## One tick

1. The runtime sends the last command and the physical faults to the simulation.
2. The simulation advances 2 ms and returns sensor values and the true state.
3. The runtime damages the sensor values and the connection. The true state stays here, for conditions and metrics.
4. The control engine gets the damaged values and the mode of the supervisor, and returns a command and its view of the robot's health.
5. The runtime checks and clips the command. The supervisor updates its state.

The three processes run in lockstep. A slow computer makes a trial longer but never changes its result, so the same seed always gives the same trial on the same machine and versions.

## Decisions

- **Lines of JSON over pipes, not sockets or shared memory.** A whole tick takes a fraction of a millisecond for the joint, most of it physics. In return every message can be read, stored and tested. For a robot this would be the first thing to replace.
- **No Tokio.** Lockstep has one question open at a time. One reader thread per worker and a receive with a deadline are enough; an async runtime would add a dependency without a use for it.
- **Diagnosis in C++, decisions in Rust.** Diagnosis needs the filters at full rate. The decision what to do about it is a small state machine that is tested without any robot.
- **The baseline is the same code with fault handling switched off.** Both controllers share gains, filters and limits, so a difference cannot come from tuning one of them better.
- **The learned detector is not in the loop.** It is evaluated on the same trials. As long as it has not been shown to be better, nothing depends on it.

## Where to change what

| To add | Edit |
| --- | --- |
| a scenario | `scenarios/*.json` |
| a kind of fault | `runtime-rust/src/scenario.rs`, `faults.rs`; for physics also `robots.py` |
| a robot | `models/`, `robots.py`, a controller in `control-cpp/src/`, a scenario file and a criterion |
| a recovery rule | `runtime-rust/src/supervisor.rs` |

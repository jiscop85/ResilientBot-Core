# ResilientBot-Core

[![CI](https://github.com/jiscop85/ResilientBot-Core/actions/workflows/ci.yml/badge.svg)](https://github.com/jiscop85/ResilientBot-Core/actions/workflows/ci.yml)

**Robots that notice a fault, find its cause, and keep working if they can.** A joint, an inverted pendulum and a standing biped are given broken sensors, weak motors, late messages and pushes. The same controller runs without protection, with the usual sensor checks, and with diagnosis and recovery. Rust supervises, C++ controls, Python simulates in MuJoCo.

![Three robots with a fault, left the conventional controller, right with diagnosis and recovery](media/demo.webp)

<sub>[Film as MP4](media/demo.mp4). These development trials were picked because each shows one effect clearly, including one that both controllers lose. How often each happens is measured below. In the two scenes with a frozen encoder, simple sensor checks would have been enough. Everything is simulation.</sub>

## Results

Three versions of the same controller, with the same gains and filters:

- **conventional** trusts every sensor,
- **guarded** also ignores values that stand still or are far off, as most engineers would add it,
- **fault-aware** diagnoses, compensates and recovers.

Each scenario has 40 trials, on seeds, severities and fault combinations that were not used for development. All three face the same robot, mission, noise and fault. Success criteria were [fixed beforehand](benchmarks/README.md); the guarded version was added after the other two had been evaluated.

![Share of recovered trials for all 57 scenarios](media/success.png)

**Diagnosis pays off where a simple check cannot know better.** It completes significantly more missions than the conventional controller in 15 of 57 scenarios and more than the guarded one in 8. It is significantly worse in none. Examples, out of 40:

| Robot | Fault | Conventional | Guarded | Fault-aware |
| --- | --- | --- | --- | --- |
| Joint | one of two encoders freezes | 0 | 40 | 40 |
| Pendulum | gyro gets an offset | 0 | 0 | **40** |
| Pendulum | position sensor gets an offset | 11 | 11 | **40** |
| Biped | tilt sensor gets an offset | 6 | 6 | **40** |
| Biped | messages arrive 5 to 16 ms late | 7 | 6 | **32** |
| Biped | 40 to 95 % of the messages are lost | 17 | 17 | **28** |
| Biped | short push, no fault | 27 | 27 | 27 |
| Biped | push that lasts | 34 | 34 | 33 |
| Pendulum | motor keeps only 4 to 17 % of its force | 0 | 0 | 2 |

What this means:

- **With two encoders, simple checks are enough.** The guarded joint completes nearly as many missions as the fault-aware one (670 and 678 of 720). Diagnosis then only makes it more precise: with a weak motor, friction or a payload the error falls to 27 to 40 %.
- **An offset on a sensor without a twin needs diagnosis.** A check can only ignore the sensor or believe it. Measuring the offset and subtracting it keeps the sensor.
- **Late and lost messages: the biped is saved by lower gains, not by better timing.** A [separate experiment](results/TIMING.md) on new seeds took the two remedies apart. Using each message for the moment of its measurement left the biped at 5 of 40 trials with late messages. Lowering the gains once the fault is noticed raised that to 37, and both together gave 32. For the joint it is the other way round: measurement times cut the error to 4 %. An earlier version of this page credited the biped's gain to the timing, which was wrong.
- **For late messages no diagnosis is needed.** A guarded biped with low gains all the time did as well there as the fault-aware one ([38 and 33 of 40](results/SOFT.md), new seeds). It pays with 14 to 29 % more error after pushes. Diagnosis remains significantly better for an offset of the tilt sensor (40 against 6), the same with a payload (40 against 0), and a dead motor (35 against 23).
- **It does not help** against plain pushes, torque limits and nearly dead motors.
- **It costs a little** in some cases. Compared with the guarded version, the error is 17 % larger when values of the pendulum's angle sensor go missing, 14 % larger with a nearly dead joint motor, and 3 % larger in two other scenarios. With a dead motor in the biped more robots stay up (36 instead of 30), but their error is about twice as large (interval 1.0 to 4.1).

| Detector | Faults found (joint / pendulum / biped) | False alarms in 2280 trials | Median delay, ms |
| --- | --- | --- | --- |
| fixed thresholds | 53 / 23 / 43 % | 0 | 41 / 1120 / 47 |
| model residuals, used by the controller | 95 / 88 / 74 % | 0 | 30 / 14 / 10 |
| cumulative sums | 76 / 69 / 65 % | 0 | 36 / 56 / 34 |
| learned (softmax regression) | 95 / 71 / 77 % | 1 | 24 / 162 / 56 |

The learned detector is not better overall, so it stays outside the control loop. When the system names a cause, the group is right in 94 % (joint), 94 % (pendulum) and 99 % (biped) of the trials. In 26, 9 and 39 % it says "uncertain" instead. The residuals never noticed a payload on the pendulum or the biped, or friction in the biped. Every one of those trials still succeeded, with and without fault handling.

All tables, limits by severity and cost: [results/REPORT.md](results/REPORT.md). One line per trial: [results/trials.csv](results/trials.csv).

## The question

A controller trusts its sensors and its model. One frozen encoder can make a healthy robot fall. Two things make the remedy hard:

1. **A fault looks like something else.** A push, a payload and a weak motor can cause the same deviation, and a broken sensor misleads the estimate that should expose it.
2. **A wrong reaction can be worse than none.** Switching off a good sensor or reducing the motion without need costs performance.

So the system does not only detect. It states how sure it is, says "uncertain" when explanations cannot be told apart, and then uses a compensation that is right for each of them.

**What this project contributes** is no new theory. The parts are known ([references](docs/THEORY.md#references)). It is a complete, repeatable experiment around them: three robots and 13 kinds of faults under one protocol, paired trials against the same controller without protection and with simple checks, criteria fixed in advance, four detectors on the same data, and losses reported next to gains.

## How it works

```mermaid
flowchart TB
  P["Simulation<br/>Python, MuJoCo"] -- sensors --> F["Fault injection<br/>Rust"]
  F -- damaged sensors --> E["Filter and diagnosis<br/>C++"]
  E --> K["Controller<br/>C++"]
  E -- finding, cause, certainty --> V["Supervisor<br/>Rust"]
  V -- mode --> K
  K -- command --> W["Check and watchdog<br/>Rust"] --> P
```

| | Responsible for |
| --- | --- |
| **Rust** `runtime-rust/` | processes, clock, fault injection, watchdog and restart, recovery state machine, paired trials |
| **C++** `control-cpp/` | Kalman filters, LQR and balance control, sensor checks, cause of a fault, compensation, at 500 Hz |
| **Python** `simulation-python/` | robots in MuJoCo, learned detector, statistics, figures, film |

The three are separate processes with a [versioned protocol](protocol/PROTOCOL.md). The controller never sees the true state or the injected fault. If the control process crashes, the runtime starts it again and the robot continues.

`NORMAL → DEGRADED → RECOVERY → NORMAL`, or a controlled stop when the mission can no longer be done. "Normal" can mean that a lasting fault is being compensated.

## Install

Tested on Ubuntu 24.04, x86_64, CPU only. On Windows, WSL 2 with Ubuntu 24.04 should work the same way but was not tested.

Needed: Python 3.11 or newer, a C++20 compiler, CMake 3.22 or newer, and a recent stable [Rust](https://rustup.rs) (developed with 1.97, 1.82 is the declared minimum but was not tested).

```bash
sudo apt-get install -y build-essential cmake libeigen3-dev nlohmann-json3-dev libgtest-dev
git clone https://github.com/jiscop85/ResilientBot-Core.git && cd ResilientBot-Core
python3 -m venv .venv && source .venv/bin/activate
pip install -e ".[dev]"
scripts/build.sh
```

## Try it

```bash
RB=build/runtime-rust/release/resilientbot
$RB run biped --scenario tilt_bias --seed 1004                          # one trial, prints what happened
$RB run biped --scenario tilt_bias --seed 1004 --controller baseline    # the same trial without protection; or: guarded
python examples/compare.py cartpole gyro_bias                           # all controllers in one figure
python examples/compare.py examples/two_faults.json gyro_then_motor     # a scenario file of your own
```

## Reproduce

```bash
scripts/test.sh             # all tests, about a minute
scripts/benchmark.sh        # everything from development trials to figures, about 2 hours on two cores
scripts/timing.sh           # late and lost messages, about 10 minutes
scripts/soft.sh             # low gains all the time, about half an hour
MUJOCO_GL=egl python scripts/film.py       # the film, needs FFmpeg and cairocffi
```

The tests cover the state machine, all kinds of faults, filters and control laws, all three processes together, crashes and bad messages, repeatability, and a sample of the published trials, which must come out the same again.

## Limits

- **Simulation only.** No hardware, no safety certification, no hard real time. The delays are simulated time, the latencies come from a desktop Linux.
- **The guarded baseline came later.** It was tuned on development seeds and committed before its held-out run, but the results of the other two were already known. It has no disturbance observer, which could narrow the gap further. With low gains all the time it closes the gap for late and lost messages, two of the eight scenarios.
- **The biped stands.** It neither steps nor walks. Its foot forces are clipped, not optimised.
- **Faults start suddenly.** Offsets that grow slowly are not tested and would probably not be found.
- **Weak motor and payload** often cannot be told apart. The system then says so.
- **False alarms** were counted over 113 minutes of robot time. That says little about a whole day.
- The map of start states below is a sampled region, not a proof of stability.

![From which start states the pendulum stays up](media/stability.png)

**Towards hardware:** first a single joint on a test bench, with recorded logs replayed through the control engine, then sensor faults injected in software. Details in [docs/METHOD.md](docs/METHOD.md#from-simulation-to-a-robot).

## Read more

| | |
| --- | --- |
| [ARCHITECTURE.md](ARCHITECTURE.md) | processes, one tick, decisions and their price |
| [docs/THEORY.md](docs/THEORY.md) | equations, filters, detection, recovery, references |
| [docs/FAULT_MODELS.md](docs/FAULT_MODELS.md) | the 13 kinds of faults |
| [docs/METHOD.md](docs/METHOD.md) | design of the evaluation, statistics, what simulation leaves out |
| [docs/INTERVIEW.md](docs/INTERVIEW.md) | questions this project has to answer |
| [PROJECT_STATE.md](PROJECT_STATE.md) | what is done, what comes next |

## Who made this

A project by [Arash Javadifar](https://github.com/jiscop85), built together with Claude (Anthropic). Arash: idea, goals and priorities, decisions, owner and maintainer. Claude: design of the method, code, tests, experiments and text. Every commit names both.

[MIT licence](LICENSE). Third-party packages: [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md). To cite: [CITATION.cff](CITATION.cff).

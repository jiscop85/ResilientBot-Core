# Interview guide

For presenting and defending this project. The short answers are a start; the linked files are the evidence.

## In one minute

"A robot that trusts a broken sensor can fall although its motors are fine. This project measures how much a robot gains when it diagnoses such faults and works around them. Rust runs the experiment and decides, C++ controls and diagnoses at 500 Hz, Python simulates in MuJoCo. I compare it with the same controller without diagnosis on 2280 held-out pairs of trials. It is significantly better in 15 of 57 scenarios, mostly sensor faults, and in none significantly worse. It hardly helps against pushes and torque limits, and it is simulation only."

If asked about your part, say it as it is: goals, priorities, decisions and ownership are yours; method, code, experiments and text were developed together with Claude, an AI model. Everything on this page should be something you can explain without help. The exercises at the end are for that.

## Questions that will come

**Why three languages?** Each process has another job. Rust owns processes, faults and state changes. C++ does small matrices at a fixed rate. Python has MuJoCo and the statistics. The price is a protocol. A control answer, including reading and writing its messages, takes 40 to 90 µs. One language would be simpler for a pure simulation study. → [ARCHITECTURE.md](../ARCHITECTURE.md)

**Why JSON over pipes?** Everything can be read and tested, and lockstep makes trials repeatable. It is not what a robot would use.

**How do you know that a sensor is broken and the robot was not just hit?** A blow moves all sensors in agreement with each other, a broken sensor contradicts the others. If several deviate together, the state gets more uncertain and no sensor is accused. → [THEORY.md, section 3](THEORY.md)

**Two encoders disagree. Which one is wrong?** The model prediction is the third vote. That works as long as the prediction is still good. A frozen encoder can mislead it first, so a sensor is reinstated when the other one is certainly dead.

**Can you tell a weak motor from a heavier load?** Often not. At slow motion both give the same residual. The system then says "uncertain" and compensates the unexplained torque, which is right in both cases.

**Are the probabilities calibrated?** Only roughly checked: when it names a cause with at least 0.7, the group is right in 94 % (joint, pendulum) and 99 % (biped) of the trials. The numbers compare fixed candidates and are no true posterior.

**Is a learned detector better?** For the joint equal, for the pendulum worse than residuals (71 against 88 %), for the biped slightly more recall (77 against 74 %) but slower. It is a small softmax regression on development data. A larger model was not tried.

**Is the baseline fair?** Same gains, filters and limits. But it has no sensor voting. An engineer would add that first, so part of the gain over this baseline is cheap to get. That is the first criticism to expect, and it is right.

**What is guaranteed?** Nothing in the strict sense. The LQR is stable for the linearised healthy model. The start-state map is a sampled region, no proof. Switching between modes has no stability proof.

**Why does the biped still fall?** A push of 0.1 to 0.15 s can move the capture point out of the feet; the first losses are at 75 N, the hardest push survived was 107 N. Beyond the feet only a step helps, and this robot cannot step. Foot forces are clipped and not optimised, which loses some margin before that.

**What would you do next?** A baseline with voting, foot forces from a quadratic program, a step after strong pushes, slowly growing faults, then logs from a real joint. → [METHOD.md](METHOD.md)

**What went wrong on the way?** A frozen encoder first made the healthy one look faulty. The rule against the torque limit first did worse than no rule. The fall prediction first gave up on trials that could be saved. All three were found in development trials with paired seeds.

## Numbers worth knowing

| | |
| --- | --- |
| Control rate | 500 Hz in simulated time |
| Control answer, median | 43 / 46 / 86 µs (joint / pendulum / biped) |
| Held-out trials | 4560, that is 40 pairs in 57 scenarios |
| Observation loss the biped survives | up to 77 % in all trials, from 80 % on in none |
| Observation delay the biped survives | up to 13 ms, conventional up to 7.6 ms |

## Exercises

1. Run `python examples/compare.py cartpole gyro_bias --seed 1000` and explain every line of the output.
2. Set `kGate` in `control-cpp/include/rb/diagnosis.hpp` from 5 to 3 and look at the false alarms in `bench joint --scenario nominal`.
3. Derive why θ_ref = ẍ_ref / g for the pendulum.
4. Write a scenario with a fault that the system does not find, and explain why.
5. Take one lost trial from `results/trials.csv`, repeat it with `run --split test --seed N`, and find the moment in which it was lost.

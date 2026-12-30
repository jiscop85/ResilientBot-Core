# How the evaluation was done

## Question

Does a controller that diagnoses faults and compensates them complete more missions than the same controller without that ability? How much of the gain would simple sensor checks give already? And what does it cost when nothing is wrong?

## Design

- **Pairs.** One seed defines a robot (true masses, friction, sensor offsets), a mission, all sensor noise and all fault properties. All controllers face the same seed. A test checks that sensors, mission and faults are identical until the fault starts.
- **Conventional controller.** The same C++ program with fault handling switched off: same gains, filters and limits. It fuses all sensors, including both encoders of the joint, but never rejects or corrects one.
- **Guarded controller.** The conventional one that ignores values more than 5 σ off and values that stand still. If no twin sensor supports the prediction, an ignored sensor is believed again after 24 ms. It was added after the evaluation of the other two, because the conventional controller alone made the gain look larger than an engineer would find it. It was tuned on development seeds only and committed before its held-out run ([benchmarks/README.md](../benchmarks/README.md)). It has no delay compensation and no disturbance observer. What delay compensation alone adds was measured later, on new seeds: [TIMING.md](../results/TIMING.md).
- **No change afterwards.** Adding the guarded controller did not change the other two: 342 repetitions of held-out trials gave identical numbers.
- **Two separate seed ranges.** Everything was tuned on seeds from 1000 on. The held-out trials use seeds from 900000 on, 40 trials for each of 57 scenarios and three controllers, 6840 in total.
- **Harder test.** Most held-out severities reach beyond the development ranges. Six scenarios with two faults at once were not run during development.
- **Criteria first.** `benchmarks/criteria.json` was committed before the first held-out trial and has not changed. The same holds for the runtime, the control engine and the simulation. After the evaluation only a visible neck without mass was added to the biped, plus `--help` and support for own scenario files in the command line. A trial before and after gave identical numbers.

## What counts

A trial succeeds when the robot never fell, did not end in a controlled stop, and follows the full mission again over the last 2 s ([limits](../benchmarks/criteria.json)). A controlled stop is a safe end but not a success. This is strict for the fault-aware system, because the others cannot stop.

Also reported: RMSE and largest error, final error, time until the error is back in the allowed band, falls, impact speed, control effort, share of time at the limit, detection delay, latency and memory. `results/trials.csv` has one line per trial.

## Statistics

- Share of successes: Wilson interval, 95 %.
- Difference between controllers: exact McNemar test on the pairs, fault-aware against each of the other two, Holm correction over all scenarios of one robot. The two comparisons are not corrected for each other.
- Error: median of the paired ratios with a bootstrap interval, only over pairs in which neither controller fell. Pairs with a fall would compare a tracking error with a crash. This leaves out the cases in which the weaker controllers do worst.
- With 40 pairs, a difference of less than about six discordant trials cannot become significant, and after correction it takes more. "Not significant" does not mean "equal".

## Detection

- Recall: faulty trials with an alarm after the fault started. Precision: true alarms among all trials with any alarm. False alarms can only occur before the fault or in trials without one, 113 minutes of robot time in total. No false alarm in 113 minutes is compatible with up to about 1.6 per hour (rule of three), so it does not show that a robot would run for a day without one.
- An alarm late in a trial also counts as found. The delay is therefore reported next to the recall.
- Some faults change nothing that can be measured in that moment. A weaker torque limit that is never reached is one of them. They count as missed.
- The learned detector was trained on development trials and judged the recorded held-out signals of the fault-aware system. It did not control anything.

## From simulation to a robot

What the simulation contains: spread of masses and friction, sensor noise and offsets, delays, torque limits, contact, floor friction.

What it does not contain, and what would probably change the numbers: gear elasticity and backlash, motor heat and voltage limits, vibration and structural modes, soft or uneven ground, slowly growing faults, clock drift between computers, calibration errors that change over time. The thresholds in `control-cpp/src/` depend on noise levels and would have to be identified again on the real sensors.

A sensible path to hardware:

1. Record logs of a healthy joint on a test bench and replay them through the control engine. Count false alarms over hours, not minutes.
2. Inject sensor faults in software on the bench, with the motor current limited and the link hanging down.
3. Replace pipes and JSON by the bus of the robot, and measure worst-case latency under a real-time kernel.
4. Only then add actuator faults, and an independent emergency stop that does not depend on this software.

Nothing here has been run on hardware, certified, or tested for hard real time.

## Run it again

`scripts/benchmark.sh` repeats everything and takes about two hours on two cores. The compressed raw reports of the published run are in `results/raw/`. Results are identical only with the same versions and processor type, because floating-point libraries differ.

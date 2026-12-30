# Success criteria

`criteria.json` was committed before the held-out evaluation ran and has not been changed since. A trial counts as a success when, over the last `window` seconds,

- the RMS error against the full mission is at most `final_rms` (rad for the joint, m for the others), also when the supervisor asked for less motion,
- the tilt of the pole or the trunk stays below `final_tilt` (rad),
- the robot has not fallen or left its range at any time, and it did not end in a controlled stop.

Development used the seeds from 1000 on, the held-out trials those from 900000 on. Held-out severities reach beyond the development ranges, and scenarios marked `held_out` were never run during development.

## The third controller

`guarded` was added on 2026-12-29, after the evaluation of the other two, because a baseline without any sensor check is too weak. It is the conventional controller plus the checks that engineers usually add: values more than 5 σ off and values that stand still are ignored; without an agreeing twin, an ignored sensor is believed again after 24 ms. That time was chosen on development seeds among 10, 24, 50 and 100 ms, which made little difference. It was committed before its held-out run, on the same trials and with the same criteria. The other two controllers did not change; repeated trials gave identical numbers.

## Which part helps with late and lost messages?

Planned on 2026-12-31, before the run. The fault-aware controller does two things about late or lost messages: it uses each message for the moment of its measurement, and it reacts to the finding, on the biped with softer gains. Two more controllers separate them: `timed` is the guarded one with measurement times, `untimed` is the fault-aware one without them.

- **Trials:** the seven scenarios with late or lost messages, 40 trials each, on seeds from 1800000 on, which nothing has used before. The held-out severities and the success criteria stay as they are.
- **Comparisons:** `timed` against `guarded`, and `fault_aware` against `untimed`: the effect of measurement times without and with a reaction. `untimed` against `guarded`: the effect of the reaction. Exact McNemar tests, Holm correction over all 21, and the median ratio of the errors.
- **Known before:** 20 development trials for each scenario suggested that the reaction decides on the biped and that measurement times alone do not help there. That contradicts what the README said until now.

Run it with `scripts/timing.sh`.

## Would low gains all the time be enough?

Planned on 2026-12-31, before the run. The experiment above showed that lower gains save the biped from late and lost messages. Then a controller could simply use them always and needs no diagnosis for it. `soft` is the guarded controller with these gains, 60 % of the usual ones, from the first moment on.

- **Trials:** all 19 scenarios of the biped, 40 trials each, on seeds from 2700000 on, which nothing has used before. Held-out severities and success criteria stay as they are.
- **Comparisons:** `soft` against `guarded`: what low gains bring and cost. `fault_aware` against `soft`: what is left for diagnosis. Exact McNemar tests, Holm correction over all 38, and the median ratio of the errors.
- **Known before:** 16 development trials in each of eight scenarios. Low gains solved late messages and looked slightly worse against pushes.

Run it with `scripts/soft.sh`.

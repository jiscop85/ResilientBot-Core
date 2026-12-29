# Success criteria

`criteria.json` was committed before the held-out evaluation ran and has not been changed since. A trial counts as a success when, over the last `window` seconds,

- the RMS error against the full mission is at most `final_rms` (rad for the joint, m for the others), also when the supervisor asked for less motion,
- the tilt of the pole or the trunk stays below `final_tilt` (rad),
- the robot has not fallen or left its range at any time, and it did not end in a controlled stop.

Development used the seeds from 1000 on, the held-out trials those from 900000 on. Held-out severities reach beyond the development ranges, and scenarios marked `held_out` were never run during development.

## The third controller

`guarded` was added on 2026-12-29, after the evaluation of the other two, because a baseline without any sensor check is too weak. It is the conventional controller plus the checks that engineers usually add: values more than 5 σ off and values that stand still are ignored; without an agreeing twin, an ignored sensor is believed again after 24 ms. That time was chosen on development seeds among 10, 24, 50 and 100 ms, which made little difference. It was committed before its held-out run, on the same trials and with the same criteria. The other two controllers did not change; repeated trials gave identical numbers.

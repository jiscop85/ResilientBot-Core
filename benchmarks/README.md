# Success criteria

`criteria.json` was committed before the held-out evaluation ran and has not been changed since. A trial counts as a success when, over the last `window` seconds,

- the RMS error against the full mission is at most `final_rms` (rad for the joint, m for the others), also when the supervisor asked for less motion,
- the tilt of the pole or the trunk stays below `final_tilt` (rad),
- the robot has not fallen or left its range at any time, and it did not end in a controlled stop.

Development used the seeds from 1000 on, the held-out trials those from 900000 on. Held-out severities reach beyond the development ranges, and scenarios marked `held_out` were never run during development.

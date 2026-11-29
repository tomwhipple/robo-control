# Playback

*Re-send a recorded session's commands to a robot's simulated twin, and compare what the twin did with
what was recorded. Recording is [recording.md](recording.md); the control rules are
[interfaces.md](interfaces.md) §2 and the runner's rules [autonomy.md](autonomy.md).*

## Running it

Start a simulated rover (`make console ROBOT=rover`, or any stack with the twin), then:

    make playback SESSION=~/robo-sessions/20261129-085504Z-rover      # ARGS="--report-dir out"

`python -m robo.playback --help` lists the options. The session is a directory under `--dir` of the
logger (or its `bus.mcap`).

## What is replayed

The session's `Intent` messages for one robot, from one controller: the one that moved the robot most, or
`--controller ID`. The other controllers' Intents are counted in the summary, not replayed; `Stop`,
`Home` and control requests in the recording are not replayed either (the replay makes its own take,
HOME and RELEASE). The recording's time base is each Intent's receipt time on the logger host
(`Record.log_time`); the replay's is the moment it holds control. At every 20 Hz tick the Intent in force
(the last one at or before that offset; more than 0.5 s after it, motion is zero, as the firmware would have
stopped, so a gap in the recording is not replayed as motion) is the setpoint; the Controller
then sends it. Channel values go through the robot description's clamps.

## Safety rules

Playback is a behaviour (`robo/playback/replay.py`) under `robo/autonomy/runner.py`, so it follows the
runner's rules without a copy of them:

- **Simulator only.** It attaches to the one running simulator of the robot in the registry, or to
  `--endpoint`/`--namespace`, and refuses (exit 2) a robot whose `Info.simulated` is false. There is no
  `--real` option.
- **Control** is taken once, only when free (exit 5 if held or refused). A human taking control, a lost
  lease, or anyone's STOP ends the playback for good (exit 3): motion zero, RELEASE, no second take.
- **Caps.** Linear and angular are clamped to `--speed` (default and limit 0.6), the pan to the
  description's range within ±70°.
- **Unfit robot** (no State for 0.5 s, `NO_LINK`, `LOW_PACK`, unknown mode): motion zero; a replay
  with a gap in it is not a replay, so it ends (exit 6) when the robot is fit again, or exit 4 after
  `--wait-limit` s.
- **End.** After the last Intent plus 1 s: motion zero, HOME, RELEASE, exit 0.

Exit codes: 0 played to the end and the comparison is complete; 2 no simulator, or a robot that is not
simulated; 3 pre-empted or STOP; 4 robot unfit for more than `--wait-limit`; 5 control held or refused;
6 robot unfit part-way; 7 the session cannot be read, has no Intent for the robot (or several robots and no
`--robot`), or `--recorded-path`/`--pose-file` is not a usable file (all checked before the robot is
driven); 8 the replay was cut short (SIGINT/SIGTERM) or the comparison is incomplete (below).

## The comparison

Times in the report are seconds from the first replayed Intent, on both sides.

- **State**: for every actuator (`<name>.applied`, and `.measured` where the robot reports it) and the
  `range` sensor, the replay linearly interpolated at each recorded State's time: `max_abs`, `rms`, `mean`,
  `final` error. **Time alignment**: the shift of the replay, within ±1 s, that minimises the summed squared
  wheel error (`best_lag_s`, positive: the replay is late).
- **Path**, when `--pose-file` (the twin's `--dump-pose-file`, sampled each tick) and `--recorded-path`
  (JSON `[[t, x, y, yaw_deg], ...]`) are given: `max`/`rms`/`final` position error, final and maximum
  heading error, and both path lengths. A State carries no position, so a recording has a path only if
  something sampled the twin's pose beside it, as the acceptance test does. The twin must start at the
  recording's start pose.

**Coverage.** The report states how much of the recording it covers: seconds replayed against the session's
span, and for each channel (and the path) the fraction of recorded samples that found a replayed one. Under 95 %
of the span or 90 % of any channel's samples the report says INCOMPLETE, `coverage.complete` is false and
the exit code is 8: a replay cut short must not look like a match.

`--report-dir DIR` writes `report.json`, `report.txt` and (with `--pose-file`) `replayed_path.json`; the text is also printed.

## Acceptance test

`make playback-test` (`tests/test_playback_sim.py`, part of `make prepush`): a scripted agent drives the
rover's simulated stack with the logger recording (about 0.8 m of path: forward, a turn on the spot, forward with
the head turned), then a fresh stack starts from the same pose and the CLI replays the session into it.
The paths agree within 8 cm at every sample, 6 cm and 6° at the end, and the path lengths within 10 %.
`PLAYBACK_REPORTS=dir` keeps the report. `tests/test_playback.py` checks the safety rules on the wire.

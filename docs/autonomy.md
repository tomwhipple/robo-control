# Autonomy: the wander behaviour

*How the rover drives itself. The control rules it obeys are [interfaces.md](interfaces.md) §2; the
requirements behind them are [requirements.md](../requirements.md), Safety and authority.*

The wander drives the rover around a room without hitting things, closed-loop on the one range
sensor on its pan head. It is an ordinary controller with the agent role: it takes control the way a
console does, a human pre-empts it, and STOP from anyone ends it.

## Running it

Start a simulated rover with a console, then the wander beside it:

    make console ROBOT=rover          # the twin, roverd and a console window
    make wander                       # in another terminal; ARGS="--for 60 --speed 0.3"

The console shows the agent (`wander`) as the control holder and its narration in the Events tab.
TAKE CONTROL in the console pre-empts it and STOP stops it; either ends the wander for good. Without
`--for` it runs for 120 s, then stops, sends HOME and releases control.

`python -m robo.autonomy.wander --help` lists every option, including each threshold below.

## What it attaches to

- By default, only a **simulator** listed in the registry (`sims/` in the settings directory,
  [interfaces.md](interfaces.md) §1): exactly one for the robot id, or the one named by `--sim-pid`.
  With none or several it lists what is there and exits (code 2).
- `--endpoint tcp/host:port --namespace NS`: that bus, with multicast scouting off.
- Either way, a robot whose `Info.simulated` is false is refused (code 2).
- `--real` allows a real robot, found through the usual bus environment (`ROBO_*`), and prints a
  warning banner first.

## The runner's rules

`robo/autonomy/runner.py` runs any behaviour under the same rules. The control rules themselves (the
Intent stream as heartbeat, the re-arm rule, HOME) are `robo/controller.py`'s.

| Rule | How |
|---|---|
| Takes control once, only when free | Waits for `Info`, `ControlState` and `State`; refuses (code 5) if anyone holds control; one `ACTION_TAKE`, refused (code 5) if not granted within 3 s. A latched stop is cleared by that take, as by any. |
| Pre-emption and STOP end it for good | Each tick: a latched stop, or a holder other than itself, ends the run: motion zero, `RELEASE` if it still holds, exit code 3. It never sends another take. |
| Robot unfit to drive | No `State` for 0.5 s, `NO_LINK`, `LOW_PACK`, the pack voltage below the description's `power.min_v`, or a mode other than IDLE and MOVING: motion zero and the behaviour paused (a WAIT note). A `SLOWED` flag is not unfit: the firmware is capping forward speed by range, and when to stop is the behaviour's own rule. When it recovers the behaviour starts over with a scan. After `--wait-limit` s (default 5) unfit, the run ends (code 4). |
| Caps | Linear clamped to `--speed` (default 0.35), angular to `--turn-max` (default 0.55), neither ever above 0.6. The pan is clamped to its range (below). |
| End | After `--for` s, or on SIGINT/SIGTERM: motion zero, HOME (waits for the adapter's HOMED or HOME_TIMEOUT, up to its HOME timeout plus 1 s: Info.limits `home_timeout_ms`, else 3 s), RELEASE, exit 0. |
| Crash | An unhandled exception: Stop, then RELEASE (the controller rule), and a crash record (`robo/crash.py`). |
| Narration | Every change of the behaviour's status is a `session/note` (author `wander`) and a line on stdout; a state's status does not change while it lasts, so there is no 20 Hz chatter. `--summary` writes the counts as JSON, `--trace` every tick as JSON lines. |

Exit codes: 0 done, 1 crash, 2 no target or a target it must not drive, 3 interrupted (pre-empted,
lease lost, STOP), 4 robot unfit for too long, 5 control held or refused, 6 the behaviour gave up (no
way to make progress).

## The head's range comes from the description

Where the head may point is the `pan` intent channel's `min`..`max` in the robot's `robot.json`,
within ±70°, narrowed further by `--pan-min`/`--pan-max`. It need not be symmetric: the rover's head
is stopped near −15° by a cable for now, so `--pan-min -15` makes the wander scan −15…+70 there.
A side the head reaches less than 45° is a *blind side*, and two rules follow from it:

- A heading is eligible only if its blind flank (40° beyond it on that side) was scanned, and is clear
  of returns within 50 cm of its centre line. Once the rover drives off nothing looks there, and no
  drive is dead straight. With the head at −15…+70° that means it never drives straight off from a
  scan: it turns left at least 25° first.
- When nothing is open where the head can look, the body turns toward the side the head *sees*:
  that brings the blind side into view, and every heading it stops at has had its blind flank looked
  at on the way. (Turning toward the blind side would drive into what nothing has seen.)

## The beam

The range sensor is not a ray. The head sweep at a calibration board (rover-bot
`docs/2026-12-04-slam-measurements.md`) held a 30 cm board 0.87 m off in the reading across 82° of
pan: the beam reaches about 30° each side of its axis, and the axis points 8° left of the pan's. The
wander is told that (`--beam-half-deg`, `--beam-axis-deg`; else the robot description's `geometry`
`range_beam_half_deg` and `range_beam_axis_deg`; else those measured values) and reads a sweep with it
(`Wander.cleared`):

- A reading r at pan p says nothing is nearer than r *anywhere within the cone*, not that something
  is r away at p. Where several cones cover a bearing the farthest reading counts (a near thing one
  beam saw is in the rest of its cone, not in the part another beam covered at a longer range), so a
  short reading does not condemn the heading at the centre of its cone when only the cone's far edge
  holds a wall. The worst case for each bearing, something at exactly that range along it, goes
  through the one rule below. A bearing no reading covers says nothing, as before.
- In CRUISE the readings a bearing gets are of different ages, up to 2.5 s, and the rover drives on
  meanwhile. Taken as they came, the farthest would be the oldest, and head-on at a wall the stop came 10 to
  13 cm late, inside the firmware's slow zone. So each counts for less by the closing speed times its age.
  The rover has no odometry, so the closing speed is measured: for each 5° bin, its reading on one pass of
  the head against its previous pass in the same sweep direction; then the median across bins, once three
  have one. A wall along the path does not close, so it is not discounted. Passes the other way, the scan's
  readings and one or two bins alone are not trusted: the servo's lag depends on how it moves, and on a
  slanted wall a few degrees are tens of cm (the twin, at 8.5 cm/s, read up to 120 cm/s that way).
  The measured speed is capped at `closing_max_cm_s` (30), and a discounted reading never counts for less than
  `discount_floor_cm` (1): one discounted to 0 or below would drop its bearing from `cleared()` as unseen,
  where it should stop the rover.
- Beside a wall the cone's edge meets the wall: a wall 45 cm off the centre line reads at most
  45 / sin 30° = 90 cm however long the lane. `stop_cm`, `backstop_cm`, `clear_cm` and the hysteresis are
  cut to what the narrowest lane the rover drives along (`lane_cm`, 45 from the centre line) can show,
  and the corridor narrowed to leave `lane_slack_cm` (15), to that wall. A beam narrower than that (15°,
  or a ray) changes nothing.
- The corner start leaves the rover about 40 cm off a wall (`narrow_lane_cm`, 41: the body's radius and the 30 cm
  margin), where the cone reads at most 82 cm and the sweep's end beams show it 15° to 20° off the
  heading. A stop at 90 cm there would hold the rover in place for good, but the stop cannot be cut to
  80 cm: the firmware's slow zone starts there, and straight ahead the rover stops outside it. So a return
  counts farther by the difference (`blocking()`), from nothing at 5° off the heading to all of it at 15°.
- A TURN with such a beam watches straight ahead, where the cone covers the whole arc CRUISE sweeps,
  stops for a reading over the backstop, and checks with five readings (the trailing side, between,
  straight ahead, between, the leading side) so that the bearings are narrowed; if the check fails it
  pivots on (at least `recheck_s`) and checks again, rather than watching a side.
- The stuck check counts only returns that are in the corridor wherever in the beam they are.

The tests in `tests/test_wander.py` feed hand-made readings and take a beam of no width; the cone is in
`tests/test_wander_beam.py`.

## The wander

`robo/autonomy/wander.py`. It has no odometry and assumes none: it never turns "90°" or drives
"1 m". Every transition is decided on range readings; the only timed moves are a short reverse, the least
pivot after pushing on something unseen, and the limits that end a state that is getting nowhere.

**One rule for "can drive this way"** (`Wander.blocking`), used by SCAN, TURN and CRUISE alike. A
return at angle θ from a heading, at range r, is *in the way* when it lies within `corridor_cm` (30)
of the centre line the body sweeps driving straight on (r·|sin θ| < 30 cm); what counts then is its
distance along the heading, r·cos θ. Any return nearer than `backstop_cm` (95) where CRUISE will
sweep the head counts too: nothing that near within the sweep is driven at. These margins are the
wander's own. The firmware never refuses forward motion for range; it only caps forward speed, from
80 cm down to a creep inside 10 cm, and raises `SLOWED`, which the wander does not act on: what keeps
the rover off things is this rule, not the firmware. SCAN and
TURN apply the rule with `hysteresis_cm` (15) more room than CRUISE needs to keep going, so they never
choose a heading CRUISE would stop on at once; and SCAN always takes a reading straight ahead, so the
heading it judges is the one CRUISE drives.

| State | Does | Leaves |
|---|---|---|
| SCAN | Stopped. Steps the head across its range (24° apart; 7 positions for ±70°); at each, waits for the reported pan to arrive plus `settle_s` (0.2 s: the report is open-loop and the servo lags it), then takes the median of the readings over `sample_s` (0.2 s). Positions always include straight ahead. Scores each scanned heading by how far it could drive along it (the rule above, with the hysteresis; 0 when its blind flank was not seen), halved when its scanned neighbours are not open too, so a wide opening beats a single long ray. | Best heading straight ahead → CRUISE; to a side → TURN toward it; nothing open → ESCAPE, or after an ESCAPE (or, with a blind side, toward the side the head sees) a TURN that pivots until clear. Near-ties go to the side the last turn went, so it does not dither. |
| TURN | Pivots toward the chosen side (`--turn`, 0.45) with the head watching one direction, until the reading there is good enough for `confirm_s` (0.2 s); then, stopped, measures the trailing side, straight ahead and the leading side of the arc CRUISE sweeps. First watch: the trailing side, which is the last part of the arc an opening fills. The check applies the rule above with the hysteresis. A failed check watches what failed: straight ahead, until it is as open as the chosen opening less 10 % or 50 cm, whichever is more (a narrow margin overshoots the opening and swings the body far past it), or the leading side, until it is clear of the backstop. When only the leading side failed, the pivot has just reached something and the headings it passed were clear: pivoting on would sweep the heading across it, so it turns back instead, once per TURN, for no longer than the pivot that got there (headings the head watched go by) and never toward a blind side, then checks again; if that fails it goes on the way it set out. If a watched reading does not change for 2 s, the motors may be below breakaway: the effort rises by 0.05 up to `--turn-max`. | The check passes → CRUISE. After 4 s any clear heading will do; after 8 s → SCAN. |
| CRUISE | Straight ahead at `--speed`, slowing toward 85 % of it as the nearest in-the-way return goes from 180 to 110 cm. The head sweeps ±20° (within its range), dwelling `settle_s` at each end so the lagging servo reaches the ends; each 5° bin keeps the median of its last 3 readings, forgotten after 2.5 s, each reading counting for less by the closing speed times its age (below). It does not drive until the head is inside the sweep. | Something in the way nearer than `stop_cm` (110), or a backstop return → ESCAPE (a back-off). After `cruise_max_s` (10 s) of driving → ESCAPE, and the scan after it does not choose straight ahead: the twin's rover yaws about 1.5°/s with no turn command, enough to bring an obstacle that was beside the path, where the head does not look, into it; and the time limit is all that ends a push on something below the beam when nothing near is ahead, so it backs off over the floor it just drove before looking elsewhere. Stuck → ESCAPE. |
| ESCAPE | Reverses at `--speed`. When a CRUISE ends (stop, time limit) it backs off over the floor it just drove, for 1.5 s and no longer than it drove: whatever below the beam it ran onto is left behind before the scan and the pivot, which would otherwise rub on it for as long as they take. Otherwise reversing is blind (no rear sensor): 1.5 s, at most once in 15 s; a second such ESCAPE within that goes straight to the scan. | → SCAN. |

**Stuck.** While cruising, returns in the way nearer than 2 m are compared bin by bin (and by sweep
direction, since the servo's lag depends on it) between the first and last 2 s of a 5 s window.
Driving forward brings them nearer; pushing against something the sensor cannot see, or slewing on
it, does not (the median change stays under 8 cm). Far returns are no evidence: the rover yaws as it
drives, and on a wall 3 m off 10° of yaw moves the beam half a metre sideways. With nothing near in
the way, the CRUISE time limit bounds a push on something unseen. A `--speed` below what moves the
rover on its floor looks like stuck too. After a stuck or time-limit ESCAPE the next scan does not choose straight
ahead; after a stuck one, the TURN pivots at least `unseen_pivot_s` (1 s) before it checks, because no
reading shows where the thing it pushed on ends (and straight past it looks open).

**No progress.** A CRUISE that drove less than 3 s (or ended stuck) made no progress. Three in a row,
or 45 s without a CRUISE that did: the rover turns the body toward the side the head sees (or the
way it last turned) until the watched reading has passed something near and then found an opening,
at most 8 s. After three such turns without a CRUISE that drove, it gives up: the note says "STUCK:
no way out found: …", and the run ends with HOME, RELEASE and exit code 6, never a silent success.
The summary (`--summary`) counts the CRUISEs that drove and the no-progress turns.

**Readings.** 999 (no echo) or an invalid reading counts as nothing within reach (400 cm) only once it
has lasted 0.15 s; a lone dropout is ignored. Every bin value is a median, because at range the real
sensor jitters by tens of centimetres between samples at one angle.

## Evidence in simulation

`make wander-test` (and so `make prepush`) runs the wander for 120 s in the real simulated stack
(the MuJoCo twin with the firmware core, and roverd) from three start poses at once: the centre, facing
a wall 1 m away, and nose into a corner. The twin's head is symmetric (the description's ±90°, so the
wander scans ±70°): the real rover's cable stop is temporary, and the blind-side rules are checked on
hand-made readings in `tests/test_wander.py`. The wander finds the simulator through the registry, as `make wander` does. From the twin's pose file and
the bus each run must: keep at least 5 cm between the body and every wall, crate and box the sensor
can see; not stay in contact with an obstacle below the beam for more than 12 s (the CRUISE time limit and its back-off); drive more than
2.5 m and reach at least two cells of a 3 × 3 grid over the room; scan and turn at least once; never
drive into the firmware's slow zone (a valid range below `Info.limits` `slow_cm` with the wheels net-forward:
the wander's own stop rule, not the firmware's cap, keeps it out); not give up; and end at HOME with control
released. `WANDER_PLOTS=<dir>`
keeps a picture of each path. `python -m robo.testing.wander_sim --start X Y YAW --for S --png P` runs
one by hand.

`tests/test_wander.py` checks the runner's rules on the wire against the fake adapter, and the
behaviour's decisions on hand-made readings.

## What the simulation cannot tell

- **The cone.** The twin's range is the cone measured on the real sensor (rover-bot#53; before it, one
  ideal ray), nearest hit wins and every surface returns at every angle in it. The one head sweep
  that measured it was a diffuse board at 0.87 m; how the width changes with range and with the
  surface is not measured (rover-bot#39), and a real surface met at a shallow angle, a thin one or a
  soft one is missed. A missed surface is caught only by the stuck check, after contact.
- **Below the beam.** The beam is 28 cm above the floor. The twin's crate2 (20 cm tall) is invisible
  to it; so is anything low in a real room. The rover will touch such things; the stuck check gets it
  off them when something near is ahead, the CRUISE time limit (a back-off and a turn) otherwise.
- **Speed and turn rate.** In the twin 0.35 drives at about 8.5 cm/s and a pivot at 0.45 turns about
  45°/s, with a dead band below about 0.25 (friction). On carpet the dead band is likely wider (the
  turn effort ramps up when no rotation shows); on a hard floor the real rover may be much faster. The
  CRUISE stop allows for that: its readings count for less by the closing speed it measures (checked at
  15 cm/s in `tests/test_wander_beam.py`). What it does not allow for is how far the rover coasts after the stop.
- **The head.** The reported pan is open-loop; the twin's servo lags the report by about 0.2 s, the
  real one by an unmeasured amount (`settle_s`). A head that does not reach where it is told (the
  −16° cable stop) reads somewhere else, silently: the description's range must say where it can go.
- **The rover does not drive straight.** In the twin it yaws about 1.5°/s with zero angular command;
  a real rover with mismatched motors may curve more. The CRUISE time limit and the blind-flank rule
  are what keep that from bringing unseen obstacles into the path; a faster rover covers more ground
  in the same 10 s, so the limit may need to come down.

## On the robot, later

The decision layer should run on the robot ([requirements.md](../requirements.md), Robot design).
What would move into the rover's Pi-side code (or firmware) first: the range filter, the CRUISE
sweep and its stop rule (a reflex that should not depend on the bus), and the stuck check. SCAN
choice, TURN and the runner's rules can stay as an agent on the bus.

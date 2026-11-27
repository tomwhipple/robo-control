# Console

One native window per robot (`python -m robo.console --robot <id> --description <robot.json>`; normally
started by `make run-console`). The controller rules it follows are in [interfaces.md](interfaces.md) §2
and live in `robo/controller.py`, which the agent interface uses too.

## Safety bar

Always visible above the tabs:

| Item | Shows |
|---|---|
| Robot | name, id and kind; **SIM** when `Info.simulated` |
| State | `State.mode` (green moving, grey idle, amber blocked, red low pack / no link); **NO DATA** after 1 s without a State |
| Control | who holds control (**You**, another console or an agent, or Free), role and since when; TAKE CONTROL / RELEASE |
| Link | time since the last State: green < 250 ms, amber < 1 s, red beyond |
| Pack | pack voltage and a bar from the description's `min_v` to `max_v`; red below `min_v` |
| Flags | active `State.flags` |
| Game controller | the pad bound to this window and whether its dead-man is held; **UNPLUGGED** if it went away |
| Recording | **REC**, *idle — not recording*, or **NO LOGGER** after 3 s without a `SessionState` (nothing is blocked) |
| STOP | sends `Stop` (three times, 50 ms apart) whether or not this window holds control |

Strips below the bar: **STOPPED — take control to resume** while a stop is latched; a warning when another
controller took control from this window; a warning when the bound pad is unplugged; a notice when the
console recorded an internal error (it stopped and released first).

## Tabs

- **Current state.** A schematic drawn from the description's `geometry` (for `diff_drive`: chassis,
  wheels with commanded (dashed outline) and applied (filled) bars, pan direction as a cone with the
  commanded direction dashed, the range beam with the stand-off arc, red when blocked); a table of every
  actuator (commanded / applied / measured) and sensor, loop time and deadline misses. Right: the robot's
  cameras from `Info.cameras` (MJPEG), one large and one inset, stacked or single, with frame age and the
  range overlaid. Other kinds register their own schematic (`robo/console/schematic`); an unknown kind gets
  one bar per actuator.
- **History.** Recorded sessions and the Rerun viewer (`robo/console/tabs/history.py`).
- **Events.** Robot Events, control changes, Stops and session Notes in source-time order, filterable by
  severity and text; a line to add a Note to the session.
- **Setup.** Bind a game controller, see its sticks and buttons live, change its mapping, deadzone and the
  max-speed scale; the keyboard map; bus details.

## Driving

Only the window holding control sends `Intent`s, at 20 Hz from the GUI thread, so a frozen window sends
nothing and the firmware's timeout stops the robot. Motion is zero unless a dead-man is held: a motion key
(only while the window is active and not while typing in a text field), or the pad's dead-man button.
After taking control or a stop, motion stays zero until the dead-man has been let go once. Pan is a
setpoint and keeps its value between presses. Closing the window, or an internal error, sends Stop and
then releases control.

### Keyboard

| Key | Action |
|---|---|
| W / ↑, S / ↓ | forward, back (while held) |
| A / ←, D / → | turn left, right (while held) |
| Shift (held) | full speed instead of the max-speed scale |
| Q / E | pan left / right, 5° a press |
| Space | STOP (not while typing in a text field) |
| Esc | STOP, always |
| T / R | take / release control |

### Game controller (default mapping)

A pad is bound to one window explicitly in Setup, and the choice is saved per robot in
`~/.config/robo-control/<robot_id>.json`; a pad bound to another console cannot be bound. Buttons are
named by position (SDL GameController layout), so the same mapping works on Xbox, PlayStation and
Nintendo pads; the pad keeps working when the window is not focused.

| Control | Action |
|---|---|
| right bumper (RB / R), held | dead-man: motion only while held |
| left stick Y (up) | forward |
| right stick X (left) | turn left |
| d-pad left / right | pan left / right |
| east face button (B Xbox, A Nintendo, ○ PlayStation) | STOP |
| start / menu / + | take control |

Single-stick driving puts forward and turn on the left stick and pan on the right stick X. Stick values
pass a deadzone (default 0.12) and are scaled by max speed (default 60 %).

## Without a robot

`make console-fake [DEMO=1]` opens the console against a fake rover (`robo/testing/fake_adapter.py`)
with generated camera streams; `DEMO=1` adds an agent that drives until you take control.
`make console-shots` writes screenshots of the tabs to `build/console-shots/`.

Crash records go to `crashes/` in the checkout; once the repo has a GitHub remote, a new fingerprint is
filed as an issue with `gh` (`robo/crash.py`).

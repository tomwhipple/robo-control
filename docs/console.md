# Console

One native window per robot (`python -m robo.console --robot <id> --description <robot.json>`; normally
started by `make run-console`). The controller rules it follows are in [interfaces.md](interfaces.md) §2
and live in `robo/controller.py`, which the agent interface uses too.

Every console window (and the external-cameras window) carries the robot-head icon
(`robo/console/assets/icon.svg`). On macOS they also run as the application **Robo Control** in the menu
bar, Cmd-Tab, the Dock and Activity Monitor. macOS names a process after the app bundle its executable lies
in, so the window process re-executes itself (same pid, arguments and environment) through
`build/Robo Control.app` of its own checkout, whose executable is a symlink to the venv's Python
(`robo/console/app_bundle.py`; built or refreshed on demand, `python -m robo.console.app_bundle` rebuilds
it). `ROBO_NO_BUNDLE_RENAME=1` turns this off and the application is named Python again.

![The console icon at 256, 128, 64, 32 and 16 px](img/app-icon.png)

## Safety bar

Always visible above the tabs:

| Item | Shows |
|---|---|
| Robot | name, id and kind; **SIM** when `Info.simulated` |
| State | `State.mode` (green moving, grey idle, amber blocked, red low pack / no link); **NO DATA** after 1 s without a State; **AT HOME** below it while `State.at_home` |
| Control | who holds control (**You**, another console or an agent, or Free), role and since when; TAKE CONTROL / RELEASE |
| Link | time since the last State: green < 250 ms, amber < 1 s, red beyond |
| Pack | pack voltage and a bar from the description's `min_v` to `max_v`; red below `min_v` |
| Flags | active `State.flags` |
| Game controller | the pad bound to this window and *driving* while a stick is out of its deadzone, else *idle*; **UNPLUGGED** if it went away |
| Recording | **REC**, *idle — not recording*, or **NO LOGGER** after 3 s without a `SessionState` (nothing is blocked) |
| HOME | sends `Home` ([interfaces.md](interfaces.md) §2): motion stops and every position channel returns to its home value (the rover: wheels stopped, pan at 0, straight ahead). Teal, smaller than STOP and to its left. Enabled only while this window holds control and no stop is latched; its tooltip says why when it is not |
| STOP | sends `Stop` (three times, 50 ms apart) whether or not this window holds control; the largest control, right-most |

Strips below the bar: **STOPPED — take control to resume** while a stop is latched; a warning when another
controller took control from this window; a warning when the bound pad is unplugged; a notice when the
console recorded an internal error (it stopped and released first).

## Tabs

- **Current state.** A schematic drawn from the description's `geometry` (for `diff_drive`: chassis,
  wheels with commanded (dashed outline) and applied (filled) bars, pan direction as a cone with the
  commanded direction dashed, the range beam with the dashed stand-off arc (explained by a legend entry, "forward stops inside N cm", beside "applied" and "commanded"), red when blocked; where the range sensor rides on the mast
  (`"range_on": "pan"`), the beam turns with the pan and the last return seen at each pan angle is drawn
  where it is in the robot's frame, fading over a minute and cleared when a wheel turns); a table of every
  actuator (commanded / applied / measured) and sensor, loop time and deadline misses. Right: the robot's
  cameras from `Info.cameras` (MJPEG), one large and one inset, stacked or single, with frame age and the
  range overlaid. Other kinds register their own schematic (`robo/console/schematic`); an unknown kind gets
  one bar per actuator.
- **History.** Recorded sessions and the Rerun viewer (`robo/console/tabs/history.py`).
- **Events.** Robot Events, control changes, Stops and session Notes in source-time order, filterable by
  severity and text; a line to add a Note to the session.
- **Setup.** Bind a game controller, see its sticks and buttons live, change its mapping, deadzone and the
  max-speed scale; the keyboard map; the robot connection (below). A banner states that input is not sent to the robot
  while this tab is showing (see Driving). The game-controller box says *No game controller detected.* when
  nothing is attached, and shows an amber notice when a controller is attached that the console cannot
  read (see Game controller).

## Robot connection

The Setup tab's **Robot connection** box shows where the console's bus leads and lets the operator point
it at another host.

- **Attached to**: the robot's own `Info.hostname` and `Info.endpoints` (where its adapter listens), and
  how this console reached it: *direct: tcp/<host>:<port>* or *found on the local network (multicast)*.
  With no `Info` or `State` from the robot for 3 s it reads *not attached — no data from <robot id>*
  (amber), and with a direct endpoint *no robot answered at <endpoint>*.
- **Robot host**: a hostname (`rover.local`), an IPv4 address or a bracketed IPv6 address, each
  optionally with `:port` (default 7447, the adapter's port), or a full endpoint `tcp/host:port`. Empty
  means *find it on the local network*. Anything else (spaces, an unbracketed IPv6 address, a bad port)
  is refused with a message under the field and nothing changes. **Connect** (or Return) applies it;
  **Use local network** clears it. The value is saved per robot (`robot_host`) when applied.
- Applying: a console that holds control first sends Stop, then RELEASE (control is never carried
  across); the bus session is closed and a new one opened to the endpoint, with every subscription
  restored, off the GUI thread; the window drops the old robot's state at once (the state badge reads
  NO DATA, cameras close) and takes the new robot's when it answers. Messages from the old session are
  discarded even if already queued. A host that does not resolve or does not answer does not block the
  window: Zenoh keeps retrying in the background and the box says *no robot answered*.
- At startup the field shows, in order of precedence: the launcher's `ROBO_ZENOH_CONNECT` for a
  simulated run, marked *(set by the launcher for this run)*; the saved host; or nothing (multicast).
  Changing it during a simulated run reconnects for this run and saves the value.
- **Connect simulator** attaches the console to the robot's simulated twin with one click. It starts the
  stack `python -m robo.launch --sim` starts (the twin and adapter the description lists under
  `launch.sim`), in this console's own bus namespace, on a free loopback port and with a scratch
  directory of its own, unless one is already running: a console the launcher started with `--sim`
  uses that one (named in `ROBO_SIM_ENDPOINT`), and a simulator this console started earlier is reused,
  never started twice (the launcher's is trusted only while something still listens there; otherwise the
  console starts its own). The click acts at once: a console that holds or wants control sends Stop, then
  RELEASE, to the robot it is on, and until the switch is over **TAKE CONTROL** and **HOME** (button, key
  and pad) do nothing, and a strip on every tab reads *Switching to the simulator…*. Starting takes
  seconds and runs off the GUI thread; the button reads *Starting simulator…* (all connect buttons off).
  Once the simulator is up, attaching is a robot host change as above: a new bus session to the
  simulator's endpoint; control is never carried across and is taken again by the operator. The saved
  `robot_host` is not
  touched (the simulator's port is per run), so **Connect** with the saved host, or **Use local
  network**, goes back to the real robot. While a robot reporting `Info.simulated` is attached,
  **Attached to** reads *SIMULATOR · <host>* and the button reads *Simulator connected* and is off. If the stack fails
  to start, or the attach fails, the box says why and a strip says the console is still on the robot it
  was on, released (TAKE CONTROL works again). The simulator stops when the
  console closes, first thing after Stop and RELEASE; on Linux its processes also die with the console if
  it is killed (macOS has no equivalent, so a killed console can leave its simulator running there). The logger is not moved (it keeps
  recording what it reached at launch), so a simulator the console started is not recorded.
- Namespace, robot id, controller id and label are listed below it.

Typing in the field never drives the robot (the Setup tab sends no input, and a text field takes the
keys); Esc still stops. On a real run the launcher gives the logger the saved host at launch; a host
changed later in the window does not move the logger.

## Driving

Only the window holding control sends `Intent`s, at 20 Hz from the GUI thread, so a frozen window sends
nothing and the firmware's timeout stops the robot. Motion is zero unless the operator is driving: a motion
key is held (only while the window is active and not while typing in a text field) or a pad stick is out of
its deadzone. The sticks drive directly; letting them go (inside the deadzone) zeroes motion on the next
tick. After taking control, after a stop, after HOME and after leaving Setup, motion stays zero until the
motion keys have been released and the sticks are back inside the deadzone once, so a stick still
deflected at that moment cannot make the robot lurch. Pan is a
setpoint and keeps its value between presses. It moves only while this console holds control, so taking
control never sends a pan angle built up beforehand. HOME (button, `H`, or the pad's Home button) sets
every position setpoint to its home value, so the Intents after it carry the home pan, and disarms motion
as a take or a stop does. HOME needs no other button held. The
Events tab shows the adapter's `HOME` and `HOMED` (or `HOME_DENIED`, `HOME_TIMEOUT`). Closing the window,
or an internal error, sends Stop and then releases control.

**While the Setup tab is showing, keyboard and pad input never reaches the robot.** The window sets an
input inhibit on its `Controller` (`set_input_inhibited`, from the tab-changed signal): the Intent stream
continues at 20 Hz if this window holds control, but every motion channel is zero and the pan setpoint
does not change, so entering Setup zeroes motion on the next tick. Pad buttons mapped to STOP, TAKE
CONTROL and Home, and the keys T / R / H, do nothing (the pad view still lights them). The STOP button,
Space and Esc, and the safety bar's TAKE CONTROL / RELEASE and HOME still work. Nothing re-arms while inhibited, so on leaving Setup
motion stays zero until the sticks are neutral and the motion keys released once. The
safety bar's game-controller cell reads *testing — not driving*.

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
| H | HOME (while holding control; not while typing in a text field) |

### Game controller (default mapping)

A pad is bound to one window explicitly in Setup, and the choice is saved per robot in
`~/.config/robo-control/<robot_id>.json`; a pad bound to another console cannot be bound. Buttons are
named by position (SDL GameController layout), so the same mapping works on Xbox, PlayStation and
Nintendo pads; the pad keeps working when the window is not focused.

| Control | Action |
|---|---|
| left stick Y (up) | forward |
| right stick X (left) | turn left |
| d-pad left / right | pan left / right |
| east face button (B Xbox, A Nintendo, ○ PlayStation) | STOP |
| start / menu / + | take control |
| north face button (Y Xbox, X Nintendo, △ PlayStation) | HOME |

The Setup tab draws the pad in one of two layouts (Xbox-style, the default, or PlayStation / Switch Pro
style) with face-button letters from one of three label sets (Xbox, Nintendo, PlayStation); both are saved
per robot (`pad_layout`, `pad_labels`) and the mapping dropdowns use the chosen label set. They change only
the drawing and the text: the mapping stays positional, so the east button is STOP whatever its cap says,
and a pad that enumerates as a Nintendo pad but is printed with Xbox letters works unchanged.

If no pad is readable but a USB game controller is attached, Setup shows a notice instead of an empty
list. On macOS the USB registry (`ioreg`, run off the GUI thread every few seconds while Setup is showing)
is searched for Xbox 360 (XInput) identities (vendor 0x045e, products 0x028e, 0x0719, 0x0291) and for
vendor-specific devices named controller / gamepad / Xbox; macOS has no driver for that protocol, so the
pad must be switched to a mode it can read. Other platforms, or a failing `ioreg`, show no notice. The pad
list is re-enumerated every 2 s as well as on hot-plug events, so a pad appears after a mode switch or
replug without restarting the console.

Single-stick driving puts forward and turn on the left stick. Pan is on the two pan buttons in either
layout, never on a stick. Stick values
pass a deadzone (default 0.12) and are scaled by max speed (default 60 %).

## Without a robot

`make console-fake [DEMO=1]` opens the console against a fake rover (`robo/testing/fake_adapter.py`)
with generated camera streams; `DEMO=1` adds an agent that drives until you take control.
`make console-shots` writes screenshots of the tabs to `build/console-shots/`.

Crash records go to `crashes/` in the checkout; once the repo has a GitHub remote, a new fingerprint is
filed as an issue with `gh` (`robo/crash.py`).

## External cameras

`make run-cameras` opens a second window showing cameras that belong to the lab, not to one robot: one
tile per camera, with its name and the age of its newest frame. A camera is an MJPEG-over-HTTP stream.
The list is `cameras.json` in the settings directory:

```json
{"cameras": {"bench": "http://HOST:PORT/NAME"}}
```

`make run-cameras ARGS="--camera bench=http://HOST:PORT/NAME --save"` adds one and saves it. The window
only views; it does not record and sends nothing to a robot.

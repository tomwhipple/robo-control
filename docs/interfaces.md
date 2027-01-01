# Interfaces

The contracts between the console, the bus, a robot's adapter and its firmware. Messages are in
[`schemas/robo_v1.proto`](../schemas/robo_v1.proto).

## 1. Bus

Zenoh 1.x, messages are serialized Protobuf (`robo.v1.*`), one message per sample.

Key expressions, all under a namespace `<ns>` (default `robo`; environment `ROBO_NS`):

| Key | Message | Publisher | Rate / delivery |
|---|---|---|---|
| `<ns>/robot/<id>/info` | `Info` | adapter | every 2 s |
| `<ns>/robot/<id>/state` | `State` | adapter | 20 Hz, best effort, drop |
| `<ns>/robot/<id>/event` | `Event` | adapter | on occurrence, reliable |
| `<ns>/robot/<id>/control/state` | `ControlState` | adapter | on change and every 500 ms, reliable |
| `<ns>/robot/<id>/control/request` | `ControlRequest` | controllers | on demand, reliable |
| `<ns>/robot/<id>/cmd/intent` | `Intent` | the controller holding control | 20 Hz, best effort, drop |
| `<ns>/robot/<id>/cmd/stop` | `Stop` | anyone | on demand, reliable; sent 3 times 50 ms apart |
| `<ns>/robot/<id>/cmd/home` | `Home` | the controller holding control | on demand, reliable |
| `<ns>/robot/<id>/camera/<name>/video` | `VideoRecording` | whatever records that camera | on start, every 2 s while recording, on close; reliable |
| `<ns>/robot/<id>/pose` | `PoseEstimate` | the robot's own localisation (the rover's `roverd`/`roverslam`) | 15 Hz, best effort, drop (§9) |
| `<ns>/robot/<id>/map/tiles` | `MapTiles` | the same | changed tiles at most once a second, a full map every 60 s; reliable, dropped on congestion (§9) |
| `<ns>/robot/<id>/map/tiles` | `MapRequest` → `MapTiles` (one or more) | anyone (a Zenoh query) | on demand: the whole map (§9) |
| `<ns>/robot/<id>/map/stations` | `MapStations` | the same | on change and every 30 s; reliable, dropped on congestion (§9) |
| `<ns>/robot/<id>/map/trail` | `MapTrail` | the same | when the path driven changed, at most every 10 s; reliable, dropped on congestion (§9) |
| `<ns>/robot/<id>/map/trail` | `MapRequest` → `MapTrail` | anyone (a Zenoh query) | on demand: the whole trail (§9) |
| `<ns>/robot/<id>/map/keyframe` | `Keyframe` | the same | one per keyframe, a few a minute; reliable, dropped on congestion; a query answers with every keyframe of the map (§9) |
| `<ns>/robot/<id>/map/objects` | `MapObjects` | the labeller (lab server) | on change and every 30 s; reliable, dropped on congestion (§9) |
| `<ns>/robot/<id>/map/object_edit` | `ObjectEdit` | a console (an operator) | on demand, reliable, never dropped; the labeller acts on each (sender, edit_id) once (robo-control#99) |
| `<ns>/robot/<id>/map/object_edit_ack` | `ObjectEditAck` | the labeller | one per `ObjectEdit`, also for a repeat; reliable, never dropped |
| `<ns>/robot/<id>/map/object_edits` | `ObjectEditLog` | the labeller | the map's edits in order and the labeller's own splits (`splits`), undone ones marked; on change and every 30 s; reliable, dropped on congestion |
| `<ns>/robot/<id>/map/command` | `MapCommand` | the console (or any controller of the map) | on demand, reliable, never dropped (§10) |
| `<ns>/robot/<id>/map/status` | `MapStatus` | the robot's mapper | on change, 1 Hz while exploring, every 2 s otherwise; reliable, dropped on congestion (§10) |
| `<ns>/robot/<id>/map/candidates` | `ExploreCandidates` | the robot's mapper, in a run whose director is external (and, `for_information`, in an on-board run of a mapper that offers them) | before each choice of the run; reliable, dropped on congestion (§11) |
| `<ns>/robot/<id>/map/choice` | `ExploreChoice` | the explore director (lab server) | one per `ExploreCandidates`, in time; reliable, never dropped (§11) |
| `<ns>/robot/<id>/map/instruction` | `DirectorInstruction` | a console or `maprun` | on demand, reliable, never dropped; for the explore director, not the robot (§11) |
| `<ns>/robot/<id>/map/director` | `DirectorState` | the explore director (lab server) | on change and every 5 s, for each robot whose mapper it has heard; reliable, dropped on congestion (§11) |
| `<ns>/robot/<id>/map/camera_view` | `CameraView` | the robot's mapper | about 4 Hz while the camera runs and at every stop decision; reliable, dropped on congestion (§14) |
| `<ns>/robot/<id>/cli/in` | `CliLine` | the human holding control | on demand, reliable, never dropped (§12) |
| `<ns>/robot/<id>/cli/out` | `CliOutput` | adapter | every line of the robot's command line and each line relayed to it; reliable, dropped on congestion (§12) |
| `<ns>/robot/<id>/flight` | `FlightRecord` | adapter (the biped's `bipedd`) | each flight-recorder datagram the robot sends, as it arrives (the biped: 50 Hz armed); reliable, dropped on congestion (§13) |
| `<ns>/robot/<id>/rec/events` | `RecordEvents` | the robot's recorder (the rover's `roverslam`) | designed (§15): 10 a second, always; reliable, dropped on congestion, kept in the robot's ring |
| `<ns>/robot/<id>/rec/frames` | `FrameIndex` | the same | designed (§15): 1 a second; as `rec/events` |
| `<ns>/robot/<id>/rec/table/<name>` | `RecordRows` | the same | designed (§15): 1 a second while the table grows; as `rec/events` |
| `<ns>/robot/<id>/rec/run` | `RunRecord` | the same | designed (§15): at a run's start and end; as `rec/events` |
| `<ns>/robot/<id>/rec/status` | `RecordStatus` | the same | designed (§15): 1 Hz; as `rec/events` |
| `<ns>/robot/<id>/rec/replay` | `RecordRequest` → `RecordReply` | a logger (a Zenoh query) | designed (§15): on demand, for messages it missed |
| `<ns>/session/hole` | `RecordHole` | logger | designed (§15): one per hole it could not fill; reliable |
| `<ns>/session/state` | `SessionState` | logger | 1 Hz |
| `<ns>/session/note` | `Note` | anyone | on demand, reliable |
| `<ns>/lab/simulators` | `LabSimulators` | the lab simulator service | every 1 s and on each change; reliable (§7) |
| `<ns>/lab/simulators/request` | `LabSimRequest` → `LabSimReply` | anyone (a Zenoh query) | on demand (§7) |
| `<ns>/lab/sessions/request` | `LabSessionsRequest` → `LabSessionsReply` | anyone (a Zenoh query) | on demand (§8) |
| `<ns>/lab/pose/<robot>` | `LabPose` | the tag service (lab server) | per processed bench-camera frame that shows the robot's tags, reliable ([lab-tags.md](lab-tags.md)) |
| `<ns>/lab/camera/<camera>/tags` | `LabTags` | the tag service | per processed frame of that lab camera, reliable |
| `<ns>/host/<host>/clock` | `HostClock` | every process that publishes, for its host | with its first message, when `synced` changes, and at most every 10 s with its traffic; reliable |

Robots are discovered by subscribing to `<ns>/robot/*/info`.

Session configuration comes from the environment, the same in every language:

| Variable | Meaning | Default |
|---|---|---|
| `ROBO_NS` | key namespace | `robo` |
| `ROBO_ZENOH_MODE` | `peer` or `client` | `peer` |
| `ROBO_ZENOH_LISTEN` | comma-separated endpoints to listen on | adapter: `tcp/[::]:7447`; others: Zenoh's default |
| `ROBO_ZENOH_CONNECT` | comma-separated endpoints to connect to | unset |
| `ROBO_ZENOH_SCOUTING` | `1` multicast scouting on, `0` off | `1` |
| `ROBO_DISCOVERY` | `0` turns off the console's discovery session (below) | `1` |
| `ROBO_DISCOVERY_SCOUTING` | `0` turns off the multicast scouting of the console's listen-free sessions (the discovery session, the History tab's lab session), leaving their lab server endpoints | `1` |
| `ROBO_LAB_SERVER` | comma-separated `tcp/host:port` endpoints the discovery session and the History tab's lab session also connect to, to reach the lab simulator service (§7, port 7449) and the session service (§8, port 7450); set, even empty, it wins over the console's saved *Lab server* | unset: the saved value, else none |
| `ROBO_CLOCK_LIMIT_MS` | a clock is synchronised only if its offset from its source is known to be within this | `10` |
| `ROBO_CLOCK_INTERVAL_S` | how often a process re-checks its host's clock | `60` |

Zenoh peers exchange data only over direct links; one peer does not relay for two others. On the lab
network multicast scouting links every peer to every other. A simulated run sets
`ROBO_ZENOH_SCOUTING=0` so it never appears on the lab network: the adapter listens on a known
loopback TCP endpoint, every other process connects to it and listens on a loopback port of its own,
and Zenoh's gossip (always on) tells them about each other so they link up directly.

**The adapter's port.** `ROBO_DEFAULT_PORT = 7447` (`robo/endpoints.py`, `core/include/robo/bus_env.hpp`).
An adapter without `ROBO_ZENOH_LISTEN` listens on every interface on that port (`tcp/[::]:7447`), so a
console can reach a robot by address where multicast does not get through. If the port is taken (a
second adapter on the same machine), the adapter warns and listens on a free port instead; scouting
still finds it. An explicit `ROBO_ZENOH_LISTEN` always wins (a simulated run sets one). Other processes
keep Zenoh's default (a free port on every interface). The C++ helper is `open_adapter_session()`.

**Where the robot is.** `Info.hostname` is the machine the adapter runs on, `Info.endpoints` the
endpoints it listens on with concrete addresses: an any-address listen endpoint is reported once per
non-loopback IPv4 address of the machine (`tcp/192.168.2.31:7447`), or as loopback when the machine has
none; a concrete endpoint is reported as it is.

**How a console window reaches its robot.** A console window is one connection for its whole life, and its
bus session is the environment it was started with: `ROBO_NS`, and either multicast scouting or
`ROBO_ZENOH_CONNECT` (scouting off) for a direct endpoint. Whoever starts the window sets it: the launcher
(a simulated run: the adapter's loopback endpoint), or the New Connection dialog of another window
([console.md](console.md)), which starts each window as a new process:

| Entry | Process | Bus environment |
|---|---|---|
| a robot on the network | `python -m robo.console --robot <id> --description <robot.json>` | `ROBO_NS` = the robot's namespace, `ROBO_ZENOH_SCOUTING=1` |
| a running simulator | the same | `ROBO_NS` = the simulator's, `ROBO_ZENOH_SCOUTING=0`, `ROBO_ZENOH_CONNECT` = its endpoint, `ROBO_ZENOH_LISTEN=tcp/127.0.0.1:0` |
| a simulator on the lab server (§7) | the same | its `Simulator.bus_env()`: `ROBO_NS` = its namespace, `ROBO_ZENOH_SCOUTING=0`, `ROBO_ZENOH_CONNECT` = its endpoints |
| a host typed by hand | the same | `ROBO_NS` = the console's, `ROBO_ZENOH_SCOUTING=0`, `ROBO_ZENOH_CONNECT` = the endpoint |
| a new simulator | `python -m robo.launch --robot <id> --sim` | `ROBO_NS` = the console's |

Every other `ROBO_ZENOH_*` of the window it was opened from is dropped; the rest of the environment passes
through. A robot description is `robots.json`'s repo for the robot id (`ROBO_ROBOT_PATH_<ID>` overrides).
Only entries in the opening console's own namespace can be opened, so a console from a development
checkout cannot open what the main checkout drives. A lab simulator's namespace is its own by design; the
dialog lists the lab server's simulators only from the service in the console's own namespace.

**Discovery.** The dialog finds robots with a Zenoh session of its own, separate from the one the window
drives with (which may have scouting off): peer mode, multicast scouting on, no listen endpoint, subscribed
to `*/robot/*/info` (every namespace), alive only while the dialog is open. It never declares a publisher.
A robot is listed until 6 s after its last `Info`. The same session is the dialog's `labsim.Client` (§7): it
subscribes to `<ns>/lab/simulators` of the console's namespace and sends the service its `START` and `STOP`
queries, with `requester` `<user>@<host> console`. With a lab server endpoint (`ROBO_LAB_SERVER`, else the
*Lab server* this machine's consoles saved: `lab_server` in `console.json` of the settings directory) the session
also connects to it, still listening on nothing, so the service is found over a VPN or where multicast is
dropped; scouting stays on unless `ROBO_DISCOVERY_SCOUTING=0`. A value that is not `tcp/host:port`,
comma-separated, is never given to Zenoh. The session opens and closes on threads of its own: a peer's open does
not wait for an endpoint that does not answer (Zenoh keeps retrying it), and closing one still trying an
unroutable address can take seconds. When the saved value changes while the dialog is open, a new session
replaces the old one the same way.

**The History tab's lab session.** The History tab asks the lab session service (§8) for the robot's sessions on
the window's bus, or, with a lab server endpoint set, on a session like the discovery session (the same code,
`robo/console/new_connection.py` `QuerySession`): peer mode, no listen endpoint, connected to the endpoints,
multicast scouting unless `ROBO_DISCOVERY_SCOUTING=0`; it sends queries and declares nothing else. It opens on
the tab's worker thread, is replaced when the setting changes, and closes on a thread of its own once its last
request is done. An endpoint links the session to the service
listening there; another service on the same host is reached through it only while the two are linked to each
other (Zenoh gossip gives the console its address; peers do not relay), so the setting lists both ports.

**Simulator and console registry** (`robo/registry.py`). One JSON file per process in the settings directory
(`ROBO_CONFIG_DIR`, default `~/.config/robo-control`), written atomically:

- `sims/<pid>.json`, written by the launcher for a `--sim` run once the adapter's endpoint is open, removed
  when it exits: `robot_id`, `name`, `namespace`, `endpoint` (the adapter's loopback endpoint), `pid` (the
  launcher's), `run_dir`, `started` (Unix time), `description` (the robot.json the stack was started from).
- `consoles/<pid>.json`, written by a console window when it shows, removed when it closes: `pid`, `ppid`,
  `robot_id`, `namespace`, `connect`, `scouting`, `started`, and from the robot's `Info` once it answers
  `hostname`, `endpoints`, `simulated`, `attached`.

The same directory holds each robot's console settings (`<robot_id>.json`) and this machine's, shared by every
window (`console.json`: `lab_server`).

A reader deletes a record whose process is gone, and a simulator record whose endpoint no longer accepts a
TCP connection. The simulator a launcher started stops when that launcher's console closes; a window another
process opened on it keeps running and reads *not attached*.

The logger of a real run reaches the robot by multicast, as the console does.

`Header.source_time_ns` is UTC. `Header.synced` is true only when the publisher knows its clock is
synchronised, judged without root (`robo/clock.py`; C++: `robo::bus::clock_synced()`, the kernel flag only):

- **Linux**: the kernel's NTP flag (`adjtimex`, read only: what chrony and systemd-timesyncd keep and
  `timedatectl` reports as NTPSynchronized), and where chrony runs, `chronyc tracking`: its leap status
  must not be "Not synchronised" and its offset must be within `ROBO_CLOCK_LIMIT_MS`.
- **macOS**: there is no flag a user can read, so the host measures. It asks the server Date & Time is
  set to (`/etc/ntp.conf`, else `time.apple.com`) over SNTP; synchronised when that server answers as
  synchronised and |offset| plus half the round trip is within `ROBO_CLOCK_LIMIT_MS`.
- Anything else: false.

A process re-checks every `ROBO_CLOCK_INTERVAL_S` in the background and never waits on the network to
publish. `HostClock` carries the detail: method, source, stratum, offset and its error bound.
`python -m robo.clock [--server HOST]` prints the same, and this host's offset from another NTP server.
The lab's time source is the lab server (plan.md §2, Time).

**Nothing moved the robot.** Two `State` fields answer "did anything that could have moved the robot get through since
an earlier `State`?" for a process that was not listening all the while (the rover's mapper after a restart, rover-bot#164):

- `adapter_instance`: this run of the adapter process. A random non-zero number drawn at each start, so a restart always shows,
  however short either run was.
- `motion_commands`: 1 at the adapter's start, and one more for each command the adapter gives the robot that can move
  or stop an actuator, whoever or whatever caused it: an `Intent` from any controller (one of all zeros too), a `Home`, the
  stop sent for a `Stop`, a release, a take-over or an expired lease, and what the adapter repeats on its own. It is counted
  as the command is handed to the robot's link. What never gets there does not count: an `Intent` or `Home` that is
  refused or dropped, anything while the link is closed, and questions that command nothing.

When both are the same as in the earlier `State`, and neither is 0, the adapter gave the robot no command in between: no
clock, rate or `Header.seq` is needed to say so. Any difference means "something may have". A hand that moved the robot,
and a motion already under way at the earlier `State`, are not seen. `last_intent_seq` does not answer this: it is the
sender's own number, so two senders can show the same one, and a `Stop` or a `Home` leaves it as it was.

0 in either field (absent, on the wire) means that this adapter does not say, never "no commands": a reader then has no
evidence from it. An adapter fills both or neither; the biped's `bipedd` fills neither.

## 2. Control

The adapter owns the robot's control lease. The rules are implemented once, in `core/` (C++), and used
by every adapter.

- **Take.** A controller publishes `ControlRequest{ACTION_TAKE}`. It is granted when control is free,
  when the requester is `ROLE_HUMAN` (a human takes from an agent or from another human), or when the
  requester already holds it. An agent's request while a human holds control is denied. Every grant
  and denial is an `Event` (`CONTROL_TAKEN`, `CONTROL_DENIED`) and a grant changes `ControlState`.
- **Hold.** The holder's `Intent` stream is the heartbeat. With no `Intent` from the holder for
  `LEASE_TIMEOUT_MS = 3000` the lease is released (`CONTROL_EXPIRED`).
- **Intent.** An `Intent` is relayed to the firmware only if `controller_id` is the holder and no stop
  is latched. Others are dropped and counted. Each relayed `Intent` produces exactly one firmware
  command; the adapter never repeats or synthesises one. Channels absent from an `Intent` keep their
  last value for position-like channels (`hold: true` in the description) and are zero otherwise.
  Values are clamped to the description's range.
- **Stop.** `Stop` from anyone: the adapter sends the firmware's stop at once, latches
  `ControlState.stopped`, and drops every `Intent` until the next granted `ACTION_TAKE` (the holder
  re-takes to resume). Event `STOP`.
- **Home.** `Home` takes the robot to its HOME state: the motion channels to zero and every
  position-like channel to its `home` value from the description (§3). It is a motion command: accepted
  only when `controller_id` is the holder and no stop is latched; otherwise it is denied
  (`HOME_DENIED`, with the reason) and nothing reaches the firmware. From the holder it counts as a
  heartbeat, like an `Intent`, whether accepted or denied. An accepted `Home` is an `Event` `HOME`;
  the adapter then reports `HOMED` once the robot is in its HOME state, or `HOME_TIMEOUT` if it is not
  within its HOME timeout. The timeout is the adapter's, as getting there is the robot's: the rover's
  `roverd` 3 s (a pan move), the biped's `bipedd` 20 s (a servo reset). An adapter whose timeout is not
  3 s says it in `Info.limits` as `home_timeout_ms`; a controller waiting for a Home waits for the
  adapter's `HOMED` or `HOME_TIMEOUT`, no longer than that timeout and a margin
  (`Controller.home_timeout_s()`). Until then it relays none of the holder's `Intent`s (they still
  count as heartbeats), so a setpoint sent before the `Home` cannot fight it. `State.at_home` is true
  whenever the robot is in its HOME state, whether or not a `Home` took it there.
- **Release.** `ACTION_RELEASE` from the holder frees control and sends the firmware's stop.
- **Command timeout.** The firmware stops by itself when commands stop arriving (rover: 300 ms). The adapter
  adds nothing to that; a controller that wants the robot to keep moving keeps sending.

Controller rules, implemented once in `robo/controller.py` and used by the console and the agent
interface (whose own rules on top of them are in [agent.md](agent.md)):

- A controller sends `Intent` at 20 Hz for as long as it holds control, with all motion channels zero
  unless its operator is driving.
- Keyboard: the held motion key is the hold-to-drive; key release or window focus loss zeroes motion on
  the next `Intent`.
- Game controller: the sticks drive directly; releasing them (inside the deadzone) zeroes motion on the
  next `Intent`. The deadzone is applied first and the output is rescaled so it ramps from zero at its edge.
- After a take, a cleared stop, HOME or leaving the console's Setup tab, motion stays zero until the motion
  input has been neutral once (keys released, sticks inside the deadzone).
- Quit, crash or unhandled exception: publish `Stop`, then `ACTION_RELEASE`.
- HOME (`Controller.home()`): only while holding control with no stop latched (otherwise nothing is
  published). It publishes `Home`, sets every position channel's setpoint to its home value, so the
  next `Intent`s carry home rather than the old setpoint, and disarms motion as a take or a stop does:
  the motion input must be neutral once before motion resumes.
- Arming, on a robot with an `arm` channel (§3): its setpoint is set only by `Controller.set_arm()`, for
  a human holding control with no stop latched: the console's ARM / DISARM button. No input role, no
  `set_position` and no agent reaches it. From a take until a `State` is received after the grant (and
  again at every grant), the setpoint is unknown: `Intent`s carry no `arm` at all (the adapter records
  nothing for an absent channel) and ARM / DISARM wait. That first `State` sets it from the robot's own
  word (1 if `State.flags` has `ARMED`, else 0), so the value the adapter records agrees with what the
  adapter itself just said; a `State` from before the grant is never used. ARM / DISARM then wait once
  more, until a `State`'s `last_intent_seq` is one of this hold's `Intent`s carrying `arm` (the adapter has
  relayed, so recorded, it). A stop (sent, or seen latched) and a HOME set it to 0, or leave it unknown.
  It never follows the robot up: the adapter's arm record and its lease are forgotten together (an
  adapter that restarts has no holder, so the controller's hold is lost and a take starts again). If the
  robot shows `ARMED` for 2 s against a setpoint of 0 anyway, DISARM sends `Stop`, which benches it. When `ARMED` leaves `State.flags`
  while it is 1 (the robot benched itself: a refusal, a fall, arm silence), or an ARM is not confirmed by
  `ARMED` within 2 s, it follows to 0, so the next ARM is a fresh 0→1 edge; the latest `BENCH_REASON`
  or `BENCHED` event says why.

Event codes (`Event.code`) from the adapter:

| Code | Severity | When |
|---|---|---|
| `CONTROL_TAKEN`, `CONTROL_RELEASED` | info | control granted, released |
| `CONTROL_DENIED` | warning | a take was refused |
| `CONTROL_EXPIRED` | warning | the holder's heartbeat stopped |
| `STOP` | warning | a stop was latched |
| `HOME` | info | a `Home` was accepted |
| `HOME_DENIED` | warning | a `Home` was refused: not the holder, or a stop is latched |
| `HOMED` | info | the robot reached its HOME state after a `Home` |
| `HOME_TIMEOUT` | warning | it did not within the adapter's HOME timeout (`home_timeout_ms`; 3 s when `Info.limits` does not say) |

Robot-specific codes (firmware flags, link and serial events) are listed with each adapter. One is known
to the console by name: `FIRMWARE_RESTART` (warning), an adapter's report that the robot's own controller
restarted (the rover's `roverd`: the firmware's clock started over, or it said it had just booted). The
text says why and how many times (`the controller restarted (cause: external reset), restart 3 since
roverd started`). The console shows it as a red strip above the tabs for a minute (until dismissed) and
as an error row in the Events tab: the wheels stopped and the pan went to centre, whatever was commanded.

## 3. Robot repository

A robot's repo sits beside this one (`../<repo>`; `ROBO_ROBOT_PATH_<ID>` overrides). It provides:

- `robo/robot.json`: the robot description (below), committed.
- `make robo-control`: builds everything the console needs from that repo (adapter, twin, model), only
  if stale. Run by `make console ROBOT=<id>` (and by the launcher a New simulator entry starts), with
  `ROBO_CONTROL_DIR`, the robo-control checkout, and `ROBO_CONTROL_BUILD`, that checkout's directory for
  the robot, `build/robots/<id>`. What it builds against the checkout (the rover's `roverd`) goes into
  `ROBO_CONTROL_BUILD`, so each checkout (the main one, each worktree) has its own, and two checkouts'
  gates build and run from the robot's repo at the same time. What it builds that does not depend on the
  checkout is shared by all of them, so a rebuild renames the new file into place.
- A make target with the robot's own tests that run off the robot against this checkout (`make
  robots-test`), with the same two variables, from the same build: the description's `test_target`,
  else `make test`. A repo whose `make test` is far more than its bus side names a narrower one: the
  biped's is `bipedd-test` (and until its description says so, `robo/robots.py`'s `TEST_TARGETS` does).

```jsonc
{
  "id": "rover",                    // bus id
  "name": "Rover",
  "kind": "diff_drive",
  "repo_dir": "rover-cam",
  "intent_channels": [              // what Intent.channels may carry
    {"name": "linear",  "min": -1, "max": 1, "default": 0, "hold": false, "label": "forward"},
    {"name": "angular", "min": -1, "max": 1, "default": 0, "hold": false, "label": "turn (+ = left)"},
    {"name": "pan",     "min": -90, "max": 90, "default": 0, "hold": true, "unit": "deg"}
  ],
  "home": {"pan": 0},              // HOME: each position-like channel's value; motion channels are 0
  "actuators": [ {"name": "left_wheel", "unit": "pwm", "min": -150, "max": 150}, ... ],
  "sensors":   [ {"name": "range", "unit": "cm", "min": 0, "max": 400, "warn_below": 80}, ... ],
  "power":     {"nominal_v": 11.1, "min_v": 10.5, "max_v": 12.6},
  "geometry":  { ... kind-specific, for the schematic ... },
  "mapper":    true,                // optional: the robot has a mapper (§10), so its console always has the Map tab
  "model":     "sim/rover.xml",     // MuJoCo model, relative to the repo
  "launch": {
    "sim":  [ {"name": "twin", "cmd": ["..."]}, {"name": "adapter", "cmd": ["..."]} ],
    "real": []                      // adapter runs on the robot; nothing to start locally
  }
}
```

In `launch` commands, `{repo}` is the robot repo, `{build}` the launching checkout's build of it
(`ROBO_CONTROL_BUILD` above, which each process also gets in its environment), `{python}` the console's
interpreter, `{run_dir}` a per-run scratch directory, and `{port:<name>}` a free TCP port chosen per run
(the same name gives the same port in every command), `{home:<channel>}` the channel's value in `home`, `{bind}` the address
a process that serves more than the bus listens on (`0.0.0.0` when the launcher runs with `--listen-all`, so a console on
another machine can connect; else `127.0.0.1`).

For a `biped`, `geometry` may give the segment lengths the console poses its figure with (docs/console.md, Current
state; metres, in the torso's frame: x forward, y left, z up, origin at the hip yaw axes' height on the centre line):
`hip_y_m`, `hip_roll_drop_m`, `hip_pitch_drop_m`, `thigh_m`, `shin_m`, `ankle_roll_drop_m`, `sole_drop_m`, the sole
about the ankle (`foot_fwd_m`, `foot_back_m`, `foot_out_m`, `foot_in_m`), `shoulder_y_m`, `shoulder_z_m`,
`upper_arm_m`, `forearm_m`, the head (`head_z_m`, `head_h_m`, `head_half_w_m`, `head_fwd_m`, `head_back_m`) and the
torso's box (`torso_fwd_m`, `torso_back_m`, `torso_half_w_m`, `torso_top_m`). A key that is absent takes the lab
biped's value (`Build` in `robo/console/schematic/biped.py`). The joints' order, axes and signs are not keys: they are
the kind's (§5a: the angles in `State.actuators` are the biped's simulator model's, radians, zero standing straight).

`geometry` may place a time-of-flight range sensor that rides on the pan head beside a camera (the console draws its
zones over that camera's video and on the map, docs/console.md "The range sensor's zones"): `tof_fov_deg` (its field,
each way; 45 when absent), `tof_x_m` and `tof_y_m` (its face ahead of the pan axis and to the left of it; absent: at the
lens), `tof_height_m` (above the floor; absent: the height of the camera in the mapper's keyframes), `tof_camera` (the
camera it sits beside; absent: `mast`) and `mast_lens_x_m` (that camera's lens ahead of the pan axis; absent: 0). These
keys say where the sensor is when the robot carries it, not that it does: the console shows it once a frame has been
heard (§15), as it shows a sensor of `sensors` once that has given a real reading (docs/console.md "A sensor that is
not there").

`launch.sim` lists the processes of the whole simulated robot, in the order they start (the rover's: the twin, `roverd
--simulated`, and its mapper `roverslam`). A process may have, besides `name` and `cmd`: `bus` (`"listen"` for the one the
others connect to; the default connects), `env` (more environment variables, expanded like `cmd`; a fixed one for the
mapper's settings file), `mkdir` (directories made first), and what says it is ready before the next starts: `ready_file`
(a path or a list), `ready_log` (a regular expression its log must match), `ready_timeout_s`; a `listen` process is also ready
when its bus port accepts connections. `optional` (true) marks a process the robot can run without: where its program (the
command's first word, a path) is not built, the launcher leaves it out, prints `<name>: not available on this machine (...)`,
and puts it in the simulator's record and in its console's environment (`ROBO_SIM_LEFT_OUT`, a JSON object of name and
reason); for the process named `mapper`, the Map tab says "mapper not available on this machine (...)" instead of "no mapper
heard". The rover's mapper, `roverslam`, is built on Linux only (rover-bot#203), so a simulated rover on the Mac runs without
a map; the lab server's simulators (§7) have it. A process that ends with exit code 75 (`EX_TEMPFAIL`, "start me again": the mapper does after New map, Load and Join and load) is
said (`mapper exited with code 75 (asks to be started again); starting it again in 2 s`) and started again with the same command,
environment and directory 2 s later, as the rover's systemd unit (`Restart=on-failure`, `RestartSec=2`) does, in every loop that
watches the processes; its log goes on in the same file, and its `ready_file`, `ready_log` and port are not waited for again. A
sixth restart within 30 s is not made: the process then ends the run (or is dropped, a helper or with a console) like any other.
Any other exit code is an ending as before. `launch.sim_core`, when given, is the same without the mapper and in the simplest
room: `robo.launch --core` starts it instead, for tests of the bus and the control. A console connected to the adapter at
another host reaches a camera the adapter announced on loopback at that host (`robo.endpoints.reachable_url`).

`mapper` (optional, true or false) says whether the robot has a mapper that answers §10. A console shows the Map tab
from the start for a robot that has one, and says what the tab waits for ("no mapper heard", "mapper up, no map yet");
for a robot without one the tab appears only when a pose or a map arrives. A description that says nothing has a
mapper when its `kind` is `diff_drive`.

Every robot has a HOME state ([requirements](../requirements.md), Safety and authority), so every
description has `home`. A position-like channel missing from it homes to its `default`.

Channel conventions the console and controllers key on (by name, never by `kind`):

- **`arm`**, a position-like channel 0..1: the robot is armed while its holder holds it at 1 and walks
  or moves only then; the adapter acts on its edges (0→1 arms, 1→0 benches) and reports `ARMED` in
  `State.flags` while armed. Only a person arms: the console gives it a button of its own and no key, stick
  or agent sets it (§2, controller rules; [agent.md](agent.md)). `home` has it at 0. After a take a
  controller sends no `arm` until a `State` received after the grant says what the robot is, and then
  sends that, so the value the adapter records is always the robot's own.
- **Input roles**: forward is `linear` or `vx`, turn `angular` or `wz` (+ = left), sideways `vy`
  (+ = left), and the aim (Q / E, the pad's aim buttons) `pan`, else `crouch`. A description without
  these names drives its first motion channels forward and turn, and its first position channel but
  `arm` as the aim.
- **`key_scale`** (optional, on a motion channel, 0..1, default 1): the share of the channel's range a
  key asks for with Shift; without Shift, that share times the console's max speed. The pad is
  proportional and is not scaled by it. A walking robot whose range is its policy's whole command
  envelope keeps a key well inside it.
- **`test_target`** (optional): the robot repo's make target for `make robots-test` (above).

## 4. Rover firmware serial protocol (v2)

115200 8N1. ASCII lines ending `\n`. Every line in both directions is `$<payload>*HH`, where `HH` is
the XOR of the payload's bytes in upper-case hex. A line with a bad or missing checksum is ignored (and
counted). Fields are space-separated decimal integers.

Pi → firmware:

| Payload | Meaning |
|---|---|
| `V <left> <right> <seq>` | Drive: PWM −255…255 per side, sign = direction. Valid for `CMD_TIMEOUT_MS = 300`; without a newer `V` the motors stop. |
| `P <deg>` | Pan target, -90…90: 0 straight ahead, positive to the left. The firmware clamps it to the pan's edges (±75) and moves there at 62.5 deg/s. |
| `S` | Stop now: the motors stop and the pan stays where it is. |
| `?` | Request the hello line. |

Firmware → Pi:

| Payload | Meaning |
|---|---|
| `H rover <version> pwm_max=<n> slow_cm=<n> creep_cm=<n> creep_pwm=<n> min_mv=<n> timeout_ms=<n>` | Hello: at boot and on `?`. |
| `T <ms> <mv> <cm> <left> <right> <pan> <flags> <loop_us> <seq>` | State, every 50 ms: `millis()`, pack mV, range cm (999 = no echo), PWM applied per side after limits, pan degrees (where the pan is, not its target), flags, longest loop in the last period in µs, `seq` of the last `V` accepted. |
| `E <code> <text…>` | A command was refused or malformed. |

Flags (bit mask): 1 `MOVING`, 4 `LOW_PACK`, 8 `CMD_TIMEOUT` (the last motion ended by timeout), 16 `BAD_LINE`
(a line failed its checksum since the last `T`), 32 `SLOWED` (forward speed is being capped by range).

Limits, enforced by the firmware:

- Each side's PWM is clamped to `PWM_MAX = 150`.
- Range cap: for a command with `left + right > 0` while range < `SLOW_CM = 80`, both sides are scaled by
  the same factor so the larger is at most a cap: `PWM_MAX` at 80 cm, falling linearly to `CREEP_PWM = 60`
  at `CREEP_CM = 10`, and 60 below that (a range of 0 included); `SLOWED` is set while it acts. Reversing
  and turning on the spot are not capped. Nothing is refused for range: whatever drives the rover decides
  when to stop. The adapter copies the hello line into `Info.limits` (`slow_cm`, `creep_cm`, `creep_pwm`).
- Low pack: below `MIN_PACK_MV = 10500` nothing drives and `LOW_PACK` is set.

The firmware logic is `firmware/rover/rover_core.{h,cpp}` in the rover repo: C++ with no Arduino
dependency and no heap. The sketch calls it; the simulated twin loads the same source as a host library
with this C ABI:

```c
void*  rc_host_new(void);
void   rc_host_free(void* rc);
void   rc_host_rx(void* rc, const uint8_t* data, size_t n);      /* bytes from the Pi */
void   rc_host_tick(void* rc, uint32_t now_ms, uint16_t pack_mv, uint16_t range_cm, uint32_t loop_us,
                    int16_t* left_pwm, int16_t* right_pwm, int8_t* pan_deg);   /* once per loop */
size_t rc_host_tx(void* rc, uint8_t* buf, size_t cap);           /* bytes to the Pi */
```

## 5. Rover adapter (`roverd`)

- Intent to firmware: `left = (linear − angular) · PWM_MAX`, `right = (linear + angular) · PWM_MAX`,
  scaled down together if either exceeds `PWM_MAX`; `PWM_MAX` from the hello line. Positive `angular`
  turns left. A changed `pan` sends `P`. A stop halts the pan where it is, and the next `pan` is sent
  again even if it is the same angle.
- `State.actuators`: `left_wheel`, `right_wheel` (`commanded` = what the intent asked, `applied` = the
  `T` line's value, no `measured`), `pan`. `State.sensors`: `range` (invalid at 999), `pack`.
  `State.mode`: `NO_LINK` (no `T` for 500 ms), else `LOW_PACK`, `MOVING`, `IDLE` in that
  priority. `SLOWED` is a flag, not a mode, and makes no event (as `MOVING`).
- Time: `source_time_ns` of a `State` is the firmware's `millis()` mapped onto the host clock (offset
  = minimum of host receive time − `millis()` over a sliding window, which tracks the least-delayed
  line).
- A firmware flag appearing produces one `Event`.
- `Event` `READY` once a subscriber is listening on the event topic (or 10 s after start), and
  `SHUTDOWN` when the adapter is stopping; its text says when the host itself is shutting down.
- HOME: motors stopped and the pan at its home angle (`--home pan=<deg>`, -90…90, default 0 = straight
  ahead; the launch recipe passes the description's `home`). An accepted `Home` sends `S`, which stops
  the motors and halts the pan, then `P <home>` (remembered as the pan last sent, so an `Intent`
  carrying the home pan sends no `P`). `HOMED` follows on the first `T` line with both sides' applied
  PWM 0 and the pan at home; the `T` line reports where the pan is, so the pan has arrived (from an
  edge it takes about 1.2 s). `State.at_home` is that same test on the latest `T` line.
- `State.motion_commands` (§1) counts every `V`, `P` and `S` line written to the serial port, so an `Intent` that moves
  the pan counts two and a `Home` two. The pan counts although it turns no wheel: it moves the camera, and what compares
  two views needs to know; it seldom comes alone (a `Home`, or the pan sent again after a firmware restart). `S` counts
  although it only stops: it ends a motion that was under way. `?` does not count.

## 5a. Biped adapter (`bipedd`)

The biped's adapter is `bipedd`, C++, in the biped's repo (`pi/bipedd`), built against this checkout's
`core/` and `schemas/` by its `make robo-control` and run on the biped's Pi (in simulation, beside its
link twin `link/link_twin.py`). It is the only commander of the robot's control board, over the board's
UDP link. Its contract, with the whole bus↔link mapping, every flag and event, its command line and its
registration rule, is its README:
[pi/bipedd/README.md](https://github.com/tomwhipple/biped-robot/blob/main/pi/bipedd/README.md). The
bus-level facts a controller needs:

- **Kind** `biped`. Intent channels: `vx` (m/s, + forward), `vy` (m/s, + left), `wz` (rad/s, + left),
  the swing-foot extras `lift`, `foot_dx`, `foot_dz` (motion), `crouch` (position, stance height, 1 =
  standing) and `arm` (position, 0..1). Their ranges are the deployed policy's command envelope;
  `Info.limits` also gives its holes (`vx_fwd_min`, `vx_back_min`, `vy_abs_min`). `home` is `crouch` 1,
  `arm` 0.
- **Arming** is the `arm` channel (§3), acted on by its edges from the holder: the first relayed
  `Intent` after a granted take only records it; after that 0→1 arms and 1→0 benches. A take, a
  release, expiry and pre-emption never arm or bench by themselves: the robot keeps its state (released,
  it stands, then relaxes, by the board's own watchdog). `ARMED` is in `State.flags` while it is armed.
  The robot can bench itself (a refused arm, a fall, a flail, or 10 s armed with nothing heard or sent):
  `bipedd` then drops its arm level and says `BENCHED` with the reason, so the next 0→1 is a fresh edge.
- **Stop** is a hard stop: an E-stop burst to the board, the robot benched (torque off), latched until the
  next take.
- **Home** is a servo reset: the robot benches and drives its joints to their zeros. It never arms. It
  takes up to 20 s (`home_timeout_ms` in `Info.limits`); `HOMED` or `HOME_TIMEOUT` follows. A Home
  within about 1 s of a Stop is denied (`HOME_DENIED`, the stop burst is still going out).
- **`State.mode`** is the link state: `BENCH` (not armed: the link commands nothing), `STAND` (armed, no
  command for 250 ms, or none yet), `LIVE` (armed and walking on the commands), `RELAX` (armed, no
  command for 5 s: torque off), `ESTOP`, `VLAND` (battery guard: lowering itself), `VSAFE` (battery
  guard: stopped, latched), `FALLEN`; `NO_LINK` after 500 ms without a beacon.
- **`State.actuators`**: the 17 joints of its description, `measured` only (rad); `active` false is a
  servo fault on that joint. **`State.sensors`**: `up_x`, `up_y`, `up_z` (the torso's up vector), `vbat`,
  `pack`, `rail`, `batt_level` (the battery guard, 0 ok … 3 safe), `loop_late_pct`.
- **Events** beyond §2's: `ARMED`, `BENCHED`, `BENCH_REASON` (why the robot is benched, or refused an
  arm), `LINK_STATE`, `NO_LINK` / `LINK_OK`, `BATT_WARN` / `BATT_LAND` / `BATT_SAFE`, `SERVO_ERR`,
  `BOARD_RESTART`, `CLI_DENIED` (§12).
- **Its command line** (the ESP32's CLI: `stat`, `cal`, `tether`, `track`, ...) is on the bus as §12's
  `cli/in` and `cli/out`; `Info.limits` says `cli_max_line`.
- **Its flight records** (the board's per-tick records on UDP 4220) are on the bus as §13's `flight`, raw;
  `Info.limits` says where they are taken from and counts them (`flight`, `flight_*`).

## 6. Cameras

A camera is an MJPEG-over-HTTP stream (`multipart/x-mixed-replace`), announced by name in
`Info.cameras`. Video is recorded at the camera with per-frame capture times, not on the bus; the recorder follows
`session/state` and reports each file it writes as a `VideoRecording` ([recording.md](recording.md#video)).
The lab's own cameras, which belong to no robot, report under the robot id `lab` (`<ns>/robot/lab/camera/<name>/video`);
no robot may use that id ([recording.md](recording.md#bench-cameras-lab-server)). What the lab cameras see of the
robots' tags is published under `<ns>/lab/pose/…` and `<ns>/lab/camera/…` ([lab-tags.md](lab-tags.md)).

**Frame numbers and catching up** (designed for robo-control#137 with §15; the rover's `rovercam`). Each part carries
`X-Frame-Seq`, the server's count of frames from 1, and `X-Stream-Id`, the server's start in microseconds (UTC), so a
restarted server is a new stream. The server keeps the last 180 s of frames in a ring allocated once (the rover: at most
96 MiB). Two ways to read:

- `GET /<camera>.mjpg`: the newest frame each time, skipping frames for a reader slower than the camera. This is what a
  console's camera pane reads.
- `GET /<camera>.mjpg?from=<seq>&stream=<id>`: every frame from `seq` on, in order, out of the ring and then live. A
  reader that falls behind (a Wi-Fi stall) is late but has every frame, until it is more than the ring behind; then
  it jumps to the oldest frame held, and the jump in `X-Frame-Seq` is the hole. A `seq` older than the ring starts at
  the oldest frame held. A `stream` that is not the current one starts at the current stream's oldest frame. The
  response's `X-Ring-Oldest` gives the oldest seq held when it began. This is what the recorder reads
  ([recording.md](recording.md#a-runs-record-from-the-robot)).

## 7. Lab simulators

The lab server runs simulated robots for other machines: the simulator service (`robo/labsim/service.py`,
the unit `robo-labsim@robo`, [lab-server.md](lab-server.md#simulator-service)) starts a robot's simulated stack
(twin, adapter, its own logger) on request and lists what it runs. Clients use `robo/labsim` (Python) or its CLI.

**On the bus**, in the lab namespace `<ns>`:

A client finds the service by multicast scouting on the lab network, or by connecting to its endpoint
(`tcp/<lab server>:7449`): the CLI's `--connect`, the console's `ROBO_LAB_SERVER` or saved *Lab server* (§1,
Discovery), which work over a VPN such as Tailscale or where multicast is dropped.

- `<ns>/lab/simulators`: `LabSimulators`, every 1 s and at once on each change: the service's `host` and `pid`,
  `max_running`, the `robots` it can start (robots.json's robots whose description has a `launch.sim`), and one
  `LabSimulator` per simulator it runs, starting, running or stopping. A simulator is listed while it is in
  the latest announcement; no announcement for 3 s means no service and so no lab simulators.
- `<ns>/lab/simulators/request`: a Zenoh query carrying a `LabSimRequest` (`START` with `robot_id`, or `STOP` with
  `id`; `requester` says who asks) answered with one `LabSimReply` (`ok`, else `error` for the operator; the
  `simulator`). A `START` is answered once the stack is up, which includes building the robot
  (`make robo-control`), so a client waits up to 4 min; a `STOP` once its processes are gone. The service
  publishes the changed list before it replies. A client sends a request only after it has heard an
  announcement, which shows its session has linked to the service.

**What makes a simulator unmistakable.**

- It runs in a namespace of its own, `<ns>_labsim<k>` (`robo_labsim1`), chosen by the service, never the lab's:
  a request names only a robot, never a namespace or an id. Its robot id inside that namespace is the
  description's (`robo_labsim1/robot/rover/…`), so no key of it is a key of a real robot.
- Its bus has multicast scouting off: nothing on the lab network finds it by scouting, and a console reaches
  it only by connecting to its adapter's endpoint. Its adapter listens on every interface of the lab server
  on a free port, and the rest of its stack does too, so a console that links to the adapter links to the
  others through gossip (peers do not relay).
- It is listed as running only once its adapter's `Info` has said `simulated`; a stack whose adapter says
  otherwise is stopped and the start fails. `LabSimulator.simulated` is always true. `LabSimulator.no_render` is true
  when the simulator was started without rendering (`--extra twin=--no-render`): its twin makes no camera pictures, and
  the console's camera panes say so. (A local simulator's registry record, `robo/registry.py`, says the same.)
- Its `id` is `<robot>-sim<k>` (`rover-sim1`), unique among the service's simulators while it runs.

**Limits.** At most `max_running` simulators at once (3 on the lab server; a starting one counts); one start
at a time. Each is one launcher (`python -m robo.launch --robot <id> --sim --no-console --listen-all`) in a
process group of its own. Stopping one sends SIGTERM to its launcher, which stops its stack in order, then
SIGKILL to whatever is left of the group 15 s later at most; a simulator whose stack dies by itself is
removed. When the service stops, it stops them all first. Its logs are in `run_dir` on the lab server
(kept only when it failed); its logger records into `~/lab-sessions/<its namespace>`.

**A console on a lab simulator** uses the bus environment `LabSimulator` gives, as for a running simulator
of the same machine (§1, "How a console window reaches its robot"), with the robot description of
`robots.json`'s repo for `robot_id` on the console's machine:

| | |
|---|---|
| `ROBO_NS` | its `namespace` |
| `ROBO_ZENOH_SCOUTING` | `0` |
| `ROBO_ZENOH_CONNECT` | its `endpoints`, comma-separated (the lab server's LAN address and the adapter's port) |
| `ROBO_ZENOH_LISTEN` | unset (Zenoh's default) |

`Simulator.bus_env()` returns it; `python -m robo.labsim env <id>` prints it. Its camera streams are not
reachable from another machine yet: the twin serves them on the lab server's loopback.

**Client API** (`robo.labsim`), on the bus of the environment or a given `robo.bus.Bus`:

```python
with labsim.Client(requester="tom@mac console") as lab:
    svc = lab.service()          # Service(host, pid, max_running, robots, simulators), or None: none within 4 s,
                                 # or the latest is over 3 s old; service(0) never waits (a dialog's refresh)
    sims = lab.list()            # [Simulator(id, robot_id, name, namespace, endpoints, state, host, ...)]
    sim = lab.start("rover")     # the running Simulator; LabSimError(message) when refused or failed
    env = sim.bus_env()          # the console's bus environment (above)
    lab.stop(sim.id)             # once its processes are gone
```

`NoService` (a `LabSimError`) when no service answered. **CLI:** `python -m robo.labsim [--json] [--connect EP]
list | start ROBOT | stop ID | env ID`; exit 0 done, 1 refused or failed, 3 no service.

## 8. Lab sessions

The lab logger service writes its sessions on the lab server; the session service (`robo/labsessions/service.py`,
the unit `robo-sessions@robo`, [lab-server.md](lab-server.md#session-service)) serves them to consoles on other
machines, which copy a session into a local cache when it is opened. Clients use `robo/labsessions` (Python) or its
CLI.

**On the bus**, in the lab namespace `<ns>`: `<ns>/lab/sessions/request`, a Zenoh query carrying a
`LabSessionsRequest`, answered with one `LabSessionsReply` (`ok`, else `error` for the operator; always the
service's `host` and the `sessions_dir` it serves):

| `action` | Asks with | Reply |
|---|---|---|
| `LIST` | `robot` (optional) | `sessions`: one `LabSession` per session directory (one holding a `bus.mcap`), newest first; with `robot`, those whose manifest lists it |
| `FILES` | `session_id` | `sessions`: that session's `LabSession`; `files`: each of its files (`path` relative to the session directory, `size`, `mtime_ns`, `video` for those under `video/`) |
| `READ` | `session_id`, `path` (one of `FILES`' paths), `offset`, `length` | `data`: up to `length` bytes from `offset`, at most 1 MiB, fewer only at the end of the file; `crc32` of `data` (zlib); the file's `size` now |

A `LabSession` is the manifest's `id`, `start_ns`, `end_ns`, `robots`, `messages`, `label`, `finalized` and
`namespace`, the `cameras` that have video (`<robot>/<camera>`), the session's `bytes` and `video_bytes` on disk,
and `recording` when the service logger's `session/state` (fresh, from the same host and directory) names it.
Dot files and `*.tmp` files are not listed; a `session_id` that is not a directory directly under the sessions
directory, a `path` that leaves it (`..`, an absolute path, a symbolic link) or is not a regular file, and an
`offset` past the end are refused. The service only reads: nothing a request carries is written anywhere.

Every file of a session but `manifest.json` only grows (the logger appends to `bus.mcap`, a camera to its files),
so a copy shorter than the original is a prefix of it; `manifest.json` is replaced as a whole.

A client finds the service by multicast scouting on the lab network, or by connecting to its endpoint
(`tcp/<lab server>:7450`): the CLI's `--connect`, the console's `ROBO_LAB_SERVER` or saved *Lab server* (§1). The
console's History tab lists the sessions and opens one ([console.md](console.md#history)).

**Client API** (`robo.labsessions`), on the bus of the environment or a given `robo.bus.Bus`; every call blocks, so
a window calls it from a worker thread:

```python
with labsessions.Client(bus, cache_dir=None, requester="tom@mac console") as lab:
    sessions = lab.list(robot="rover")    # [RemoteSession], newest first; NoService when none answered within 4 s
    s = sessions[0]                       # id, start_ns, end_ns, robots, messages, label, finalized, recording,
                                          # bytes, video_bytes, has_video, cameras, host, duration_s,
                                          # path: the cached copy or None (the fields of reader.SessionInfo)
    path = lab.fetch(s.id, progress=cb, cancel=event)   # manifest.json, bus.mcap: an ordinary session directory
    path = lab.fetch(s.id, video=True)                  # and every video file; video=["lab/emeet"]: that camera's
    lab.cached(s.id)                      # the cached directory when its bus.mcap is there, else None
```

`fetch` asks `FILES`, then copies what the cache lacks with up to 4 `READ`s in flight, writing each file in order
into `<file>.part` and putting it in place when complete, `bus.mcap` last. A file the cache has at the listed size
is kept, a shorter one (a still-recording session) is extended, a `.part` left by a failed or cancelled fetch is
resumed; `manifest.json` is copied whole unless its size and time are unchanged. A `READ` whose `crc32` does not
match, or that goes unanswered for 10 s, is asked again, up to 3 times; then the fetch fails (`LabSessionsError`)
and the `.part` keeps what was checked. `progress(Progress)` is called on the fetching thread after each piece:
`done` and `total` bytes of the wanted files (cached ones count as done), the `file` being copied, `finished`.
`cancel` (a `threading.Event`) stops it with `FetchCancelled`. One fetch of a session at a time (a lock file in its
cache directory). The cache is `$ROBO_LAB_SESSIONS_CACHE`, else `~/robo-sessions/lab`, as
`<cache>/<namespace>/<session id>/`, plus `.fetch.json` (the entry and the files of the last fetch); nothing
evicts it. A fetched session opens like a local one (`python -m robo.logger.to_rerun --session <path>`); one fetched
without its video opens without camera views.

**CLI:** `python -m robo.labsessions [--json] [--connect EP] [--cache DIR] [--wait S] list [--robot ID] |
fetch ID [--video | --camera ROBOT/CAMERA ...] | open ID [...]`; `open` fetches, then opens the viewer. Exit 0
done, 1 refused or failed, 3 no service.

## 9. A robot's own pose and map

What a robot that localises itself and maps its surroundings publishes: `PoseEstimate`, `MapTiles`, `MapStations`,
`Keyframe` and `MapObjects` (`schemas/robo_v1.proto`, after `LabTags`). They are not specific to the rover (the
rover's design is rover-bot `docs/slam.md`); the lab cameras' `LabPose` (§1, [lab-tags.md](lab-tags.md)) is a
different thing, the lab's view of where a robot is. The keys are built by `bus.pose_key`, `map_tiles_key`,
`map_stations_key`, `map_keyframe_key`, `map_objects_key` (C++: `robot_key(id, TOPIC_POSE)` and the other
`TOPIC_MAP_*` names in `bus_env.hpp`); `bus.message_type(key)` knows each. The recorder takes them like any message
(`<ns>/**`), and none of them is activity: a pose stream alone does not start a recording, as for `LabPose`.
`robo/slam.py` holds the rules below once for Python publishers and consumers (building and splitting messages,
`MapMirror`, `SnapshotAssembler`); `robo/testing/slam_fake.py` is a fake robot that publishes all of them.

**Frames and units.** One 2-D map frame per map: metres, radians, x forward at yaw 0, y left, yaw counter-clockwise.
Its origin is where the map began. `PoseEstimate` carries the pose in that frame (`map_pose`, which jumps when the map
is corrected) and in the odometry frame (`odom_pose`, continuous, drifting). `map_id` names the frame: a new map is a
new id, and a consumer drops what it holds for the old one. The map frame and the lab frame (`LabPose`) are not
related by anything on the bus, so History draws them in separate views.

**Time.** `Header.source_time_ns` is UTC where the message was made, as everywhere (`Header.synced` says whether that
clock is synchronised). A stamp inside a message (`PoseEstimate.stamp_ns`, `MapTiles.stamp_ns`, `Keyframe.capture_ns`,
`Station.stamp_ns`, `MapObject.first_seen_ns`) is on the clock its message's `*_clock` field names, a `TimeBase`:
`TIME_BASE_UTC` (the default), or `TIME_BASE_BOOT`, nanoseconds on the publisher's monotonic clock, which only the same
message's `Header` relates to UTC. The rover fuses on its boot clock and puts UTC on what leaves it, so it publishes
`UTC`; `BOOT` is for a publisher with no wall clock. A pose's `stamp_ns` is the moment of its newest measurement (the
frame's exposure start), a little before the Header's time.

**`PoseEstimate`** (`robot/<id>/pose`). `map_pose`, `odom_pose`; `covariance`, the 3x3 of (x, y, yaw) of `map_pose`
row-major, nine floats (empty = not known; `LOST` then); `forward_mps`, `turn_radps`; `surface_gains` by name (the
rover: `gain_left`, `gain_right` in m/s per volt, `deadband_v`; others add names); `state` (`POSE_TRACKING`,
`POSE_SLIPPING`, `POSE_STUCK`, `POSE_LOST`: the worst of the flags: LOST, else STUCK, else SLIPPING, else TRACKING);
`flags`, which can hold several (`STUCK`, `SLIP`, `VISION_LOST`, `TILTED`, `LOST`; `TILTED` is the body off level, it does not change `state`); `sources`, the measurements that contributed
(`wheels`, `camera`, `sonar`, `imu`, `tag`; written joined, "camera+sonar+imu"); `map_id` and `map_revision`. Every
message stands alone: the newest replaces the last, and a lost one costs nothing. Best effort, dropped on congestion
(the same as `state`).

*No map yet, no pose.* Before the rover has a map, `map_id` is empty and `map_pose` equals `odom_pose`: a pose in the
frame the rover started in, which no map shares. The rover sets `map_pose` in every message. A message whose `map_pose`
is absent (`HasField("map_pose")` is false) carries no pose, which is not a pose at (0, 0, 0): a consumer draws and
reports no position from it and keeps the last pose it had, which goes stale as if nothing had been heard. The rest of
the message holds: its `map_id`, when not empty, still names the map. A `map_pose` that is present with every field
zero is a pose, at the map's origin.

The same holds for the `pose` of a `Station`, a `Keyframe` and an `ExploreCandidates` (§11); the rover sets all of them.
A station without one is counted, and drawn and archived nowhere. A keyframe without one keeps its picture, but no object
is framed in it and the labeller does not label it. The director's brief for an offer without one says that the rover's
place is not known, and gives the frontiers' places on the map instead of their directions from the rover.

**`MapTiles`** (`robot/<id>/map/tiles`). The grid is `cell_m` (0.05 on the rover) cells in tiles of `tile_cells` (64)
square, a tile `(tx, ty)` holding cells `tx*n .. tx*n+n-1` by `ty*n ..`; both can be negative, because the map grows
every way. A tile that does not exist is unknown. Each tile is one layer of one tile: `MapTile{tx, ty, layer, cells}`,
`cells` being `n*n` values row-major (x fastest, the lowest y row first) of the layer's `CellType`, little-endian,
zlib-compressed (`compression`). What a layer's numbers mean is a `LayerSpec` in the same message (`value = raw *
scale + offset`, unit, the raw value of an unwritten cell), so **a new layer is a new name and a spec, with no schema
change**; a consumer ignores layers it does not know. The rover's:

| layer | type | scale | meaning |
|---|---|---|---|
| `occupancy` | int8 | 0.1 | log-odds that the cell is occupied: 0 unknown, positive occupied, negative free |
| `surface_gain` | uint8 | 0.01 | the forward gain (m/s per volt) seen on the cell; 0 = not known |
| `stuck` | uint8 | 1 | 1 = an obstacle found by getting stuck (the sonar could not see it) |
| `seen` | uint8 | 1 | how often the cell was in view, saturating at 255 |
| `off_limits` | uint8 | 1 | 1 = a cell a person marked off limits (one an off-limits rectangle of §10 covers) |

*Revisions.* The map has a `revision` that rises with every change. A message takes the map from `base_revision` to
`revision`; a `full` one has `base_revision` 0 and every tile of every layer, and replaces whatever the consumer held.
A consumer whose revision is not the message's `base_revision` (or whose `map_id` differs) has missed one: it keeps what
it has, and either sends the query below or waits for the next full message, which the robot sends every 60 s, so a
recording that begins late settles within a minute with nobody asking. A revision too big for one message is sent in
`parts` of them (`part` 1..n, the same `base_revision` and `revision`); the consumer moves to `revision` once it has all
n. `MapMirror.apply` does exactly this and says when it needs a full map.

*Query.* A Zenoh query on the same key with a `MapRequest` (`map_id` empty = the map the robot is on; `layers` to ask for
some) is answered with the whole map as one or more `full` `MapTiles`, each within the size limit below. A full message
replaces the layers its `LayerSpec`s name: an answer for some layers names only those, and a consumer keeps the other
layers' tiles as they were (`MapMirror`, the console's `MapModel`) (`Bus.serve`
returns a list to send several; `Bus.request_all` collects them). The same query on `map/stations` and `map/objects` is
answered with the snapshot in its parts.

*A saved map's grid* (rover-bot#164, additive). A query on `map/tiles` whose `MapRequest.saved_map` (4) names a saved map (as
`MapStatus.saved_maps` lists it) is answered with that map's grid as it was saved, not the live map's: `full` `MapTiles` in parts as
above, the saved map's `map_id` and revision, the occupancy layer only, and every message carries the name in `MapTiles.saved_map`
(15), which no other message sets. `map_id` in the request is not looked at. A name that is not saved, or a map that cannot be read, gets
no answer. A saved map with no grid gets one message without tiles. A mapper from before this ignores the field and answers with the
live map, whose messages have no `saved_map`: an asker drops those and knows the mapper does not serve saved grids. The console's join
preview asks for A's and B's grids this way (`BusBridge.fetch_saved_map`, `robo/console/join_preview.py`); the rover reads them from its
map store on a thread of their own (`rs-savedmap`), so the live map's answers do not wait behind the card.

**`MapStations`** (`robot/<id>/map/stations`): the station graph, whole every time: `Station{id, pose, stamp_ns,
keyframe_ids}` and `StationEdge{from_id, to_id, kind, relative, sigma_m}` (`kind` "odometry" for consecutive stations,
"match" for the same place seen again). It is sent when a station is added or a correction moves poses, and every 30 s,
so a late subscriber waits at most 30 s and a correction redraws the path. `revision` is the map revision the poses
were corrected against. **`MapObjects`** (`robot/<id>/map/objects`), from the labeller on the lab server: the whole
list, `MapObject{id, label, confidence, x_m, y_m, size_x_m, size_y_m, yaw_rad, height_m, keyframe_ids, first_seen_ns,
last_seen_ns}`, the footprint a box at (x, y) of that size turned by `yaw_rad`; on change and every 30 s. `confidence` says
whether the labeller stands by the object: 0.5 and over when it has seen it often enough, at most 0.4 when not
(`slam.established`; the rule is the labeller's, [labeller.md](labeller.md#merging)). A snapshot
too big for one message is sent in `parts`, as above (`SnapshotAssembler`).

**Editing the objects** (`map/object_edit`, `map/object_edit_ack`, `map/object_edits`; [labeller.md](labeller.md#operator-edits-combine-separate-undo)).
`ObjectEdit.kind` is COMBINE, SEPARATE, UNDO (of an edit) or, additive, `OBJECT_EDIT_UNDO_SPLIT` (4) with `undo_split_id`
(field 9): take back a split the labeller made by itself. Those are in `ObjectEditLog.splits` (field 4): `ObjectSplitRecord{split_id, time_ns,
object_ids, keyframe_ids, undone}`, `object_ids` being the objects that hold the parts now and `keyframe_ids` the keyframes
that named the one object twice. In the edit log such an undo is an `ObjectEditRecord` with `undo_split_id` (field 10) and the
objects it joined, and an ordinary UNDO takes it back. `undo_split_id` is required: 0 is refused, it does not mean the newest.
A labeller from before this publishes no `splits` and refuses the kind with `BAD_REQUEST`.

**`MapTrail`** (`robot/<id>/map/trail`; rover-bot#163, robo-control#148): the path the robot drove on this map, thinned, so a
console that opens mid-run draws the history it never heard. `map_id`; `revision`, which rises with every change of the trail
within a map (it is not the tiles' revision); `spacing_m`, the distance the robot now keeps between kept points; and packed
parallel arrays of equal length: `x_mm` and `y_mm` (`sint32`, the map frame, millimetres) and `flags` (`uint32`, `TrailFlag`
bits: bit 0 `TRAIL_SEGMENT_START`, no line into this point, set on the oldest point, after a correction of the pose (a home
fix, a landmark correction, a confirmed pose) and where the pose jumped; bit 1 `TRAIL_BY_HAND`, the robot was driven by hand
there); `first_stamp_ns` and `last_stamp_ns` (on `stamp_clock`) of the first and last point. No headings. The rover holds at
most 2048 points; when full it widens `spacing_m` and drops every second point, then the oldest. Nothing is added while the pose
is LOST. Delivery as the tiles': reliable, dropped on congestion, sent when the trail changed and at most every 10 s, and
*Query*: a Zenoh query on the same key with a `MapRequest` (`map_id` empty = the map the robot is on) is answered with the whole
trail as one message (2048 points are about 14 KiB). A console asks once it knows the map and holds no trail
(`MapModel.apply_trail`): the trail replaces what it drew itself up to `last_stamp_ns`, the poses it heard after that stay and
the line goes on from the trail's end. A robot without a trail answers nothing and the console draws from the moment it joined.

**`Keyframe`** (`robot/<id>/map/keyframe`): a keyframe exists, once: `id`, `station_id`, `pose` (the robot when it was
taken, before later corrections), `pan_rad`, `capture_ns` (the exposure start; `capture_clock`), the `CameraModel`
(intrinsics, distortion and the mount: forward offset, height, pitch, which with the pose and pan turn a pixel into a
bearing and a floor point) and `image_url`, the JPEG on HTTP. Images do not travel on the bus. The rover serves a
keyframe's JPEG when it announces it, at `http://<host>:<port>/keyframes/<id>.jpg` (the shape the lab server's mirror
accepts, and fetches without following a redirect); the mirror keeps it and serves it as
`GET http://<lab server>:7453/keyframes/<robot id>/<map_id>/<id>.jpg` after the rover is off
([lab-server.md](lab-server.md#keyframe-mirror)). A consumer that wants the picture of an old keyframe takes `map_id`
and `id` from this message and asks the rover first, the mirror second. What the labeller
needs of each field is in [labeller.md](labeller.md#what-the-labeller-needs-from-a-keyframe-message). A keyframe lost to
congestion is not resent, and those of a map the robot loaded, continued or joined are not announced again: a message on this
key always means a keyframe was taken now. The station graph lists every station's keyframe ids, so a consumer can tell what it lacks, and
*Query*: a Zenoh query on the same key with a `MapRequest` (`map_id` empty = the map the robot is on; any other map, or a
`saved_map`, is not answered: the picture URLs name no map) is answered with every keyframe of the map, one `Keyframe` a
reply (`Bus.request_all`), the ones taken in this run too. The replies reach the asker alone: no subscriber, session or ring has
them. In a reply `pose` is the keyframe's pose **now**, after the corrections so far (a station's keyframe stands where its
station does in the graph of `map_revision`), `camera` is the one it was taken with, left out when the robot does not know it
(such a keyframe cannot be placed), and `header.seq` counts replies, not announcements. A map of 600 keyframes is about 150 KB of replies, so
a consumer asks when the graph names something it lacks, not on a timer. A robot without the query answers nothing. The keyframe mirror
and the labeller ([labeller.md](labeller.md#keyframes-nobody-announced)) ask it.

**Delivery, sizes and rates.** Nothing here may block a robot's publisher, and the Wi-Fi to the rover is the narrowest
link. `pose` is best effort and dropped on congestion; the four `map/` keys are reliable but also dropped, not blocked,
on congestion (`bus.DROP_ON_CONGESTION`; C++ `drop_on_congestion()`), because each repairs itself: a gap in the revisions
is seen and a full map follows, and the snapshots are republished. Every message of `map/` stays at or under
**32 KiB serialised** (`slam.MAX_MESSAGE_BYTES`), split into parts if need be; a tile of cells that is all unknown
compresses to about 100 bytes, a tile of a mapped room to about 0.2-1 KiB. Expected, for the rover:

| message | rate | size |
|---|---|---|
| `PoseEstimate` | 15 Hz | about 200 bytes: 3 KB/s |
| `MapTiles`, changed | at most 1/s, only while the map changes | 1-4 KiB with a few tiles; 32 KiB at most |
| `MapTiles`, full | every 60 s, and on a query | a house (about 12 x 12 m, 16 tiles x 4 layers): an estimate of 30-60 KiB with real, noisier cells (the fake room's whole map is 1 KiB), in a few parts |
| `MapStations` | on change and every 30 s | 30 bytes a station and an edge: under 32 KiB up to a few hundred stations |
| `MapTrail` | on change, at most every 10 s | about 7 bytes a point: 14 KiB at 2048 points |
| `Keyframe` | a few a minute | about 250 bytes |
| `MapObjects` | on change and every 30 s | about 60 bytes an object |

Together the rover's steady load is a few KB/s, far below its Wi-Fi; a full map is a burst of tens of KiB once a minute.
`roverd` publishes `pose` from the thread that has the estimate and never waits on a subscriber.

**History** ([recording.md](recording.md)) draws each robot with a pose or a map in a view of its own map frame:
the occupancy grid (a textured quad per revision, the `stuck` cells red), the estimated path, the stations and their
edges, the objects with label and confidence; and plots the estimate and its state. A recording whose first tiles
are deltas draws nothing until a full map arrives.

## 10. Driving a robot's mapper: explore, new map, save

What lets the console start and stop a robot's exploring and manage its map: `MapCommand` and `MapStatus`
(`schemas/robo_v1.proto`, after `MapObjects`; additive, nothing above them changed). Not specific to the rover (its
side is rover-bot `docs/slam.md`). Keys: `bus.map_command_key`, `bus.map_status_key` (C++: `TOPIC_MAP_COMMAND`,
`TOPIC_MAP_STATUS`). Neither is activity for the recorder. `robo/mapcontrol.py` holds the console's side without Qt
(`MapControl`: the commands, the newest status, which button can work and why not, the words) and
`robo/testing/slam_fake.py` `FakeMapper` is a fake robot that answers them.

**`MapCommand`** (`robot/<id>/map/command`, a publication, reliable, never dropped): `kind` is one of
`MAP_COMMAND_EXPLORE` (start exploring within `limits`), `MAP_COMMAND_STOP_EXPLORING`, `MAP_COMMAND_NEW_MAP`,
`MAP_COMMAND_SAVE_MAP` (`name`, 1 to 64 characters, no control characters), `MAP_COMMAND_SET_OFF_LIMITS` (`off_limits`,
below) and `MAP_COMMAND_LOAD_MAP` (`name`, as for save). `request_id` is the sender's own and rises
(a sender starts from the time in microseconds, so two senders started within a second do not repeat an id); the robot acts on each id once, so a command sent twice does one thing.
`requester` is for the log. `ExploreLimits`: `has_box` (false: no box, the whole map, in a command and in a `MapStatus`; the box is optional, robo-control#172) with `box_min_x_m`, `box_min_y_m`, `box_max_x_m`,
`box_max_y_m` (the area, in the map frame of §9: nothing outside it is driven; at least 0.5 m on a side), `time_limit_s`
(0 = the robot's default, at most 3600), `speed_cap_mps` (0 = default, else 0.03 to 0.5; the robot's cruise speed is at
most this and never above its own default). `director` (`ExploreDirector`: `DIRECTOR_UNSPECIFIED` = the robot's own rule,
`DIRECTOR_ONBOARD`, `DIRECTOR_EXTERNAL`) says who chooses the next frontier (§11). `robo.mapcontrol.limits_problem` and
`name_problem` are the rules; a robot applies the same and answers `REFUSAL_BAD_LIMITS` or `REFUSAL_BAD_NAME` otherwise.

**`MapStatus`** (`robot/<id>/map/status`): on every change, once a second while a run is on, and every 2 s otherwise,
so a console that has heard nothing for 6 s (`mapcontrol.STATUS_STALE_S`) knows the robot has no mapper (or it is
down). It carries the answer to the newest command (`reply_to` = its `request_id`, `reply_kind`, `reply_accepted`,
`reply_refusal`, `reply_text`), so a console learns what became of its request without a query.
`explore_state`: `EXPLORE_IDLE` (nothing asked yet), `EXPLORE_EXPLORING`, `EXPLORE_ENDED` (`end_reason` says why;
a new run may be asked for in this state). `activity`: `STARTING` (waiting for the robot to be fit, asking for
control), `PLANNING`, `TURNING`, `DRIVING` (to a frontier), `SWEEPING` (head), `BACKING_OFF`, `FINISHING` (zero, HOME,
RELEASE), `NONE`. `end_reason`: `DONE` (nothing reachable left to see), `STOPPED_BY_REQUEST`, `STOPPED_BY_PERSON`
(a person took control, a Stop was latched, control went to anyone else), `BLOCKED`, `POSE_LOST`, `TIME_LIMIT`,
`DISTANCE_LIMIT`, `REFUSED` (with `refusal`), `ROBOT_UNFIT`, `SHUTDOWN`, `OTHER`; `end_text` is the same in words.
Also `frontiers_known`/`frontiers_left`, `explore_time_s`, `path_m`, `limits` (the values in force, defaults filled
in), `map_id`, `map_name` and `saved_revision` (what the last save did). `MapRefusal`: `CONTROL_HELD`,
`STOP_LATCHED`, `POSE_LOST`, `MAP_UNVERIFIED`, `ROBOT_UNFIT`, `ALREADY_EXPLORING`, `BAD_LIMITS`, `BAD_NAME`,
`NO_MAP_STORE`, `NOT_SUPPORTED`, `BUSY`, `CONTROL_NOT_GRANTED`, `BAD_OFF_LIMITS`, `NO_SUCH_MAP`, `JOIN_REFUSED`, `BAD_ALIGNMENT`, `NOT_CONTINUED`. A robot that does not
know a command answers `NOT_SUPPORTED`. Also `off_limits` and `saved_maps` (below), and `director`,
`last_choice_source`, `last_choice_reason`, `last_choice_decision_id` and `last_choice_candidate_id` (§11).

**How exploring meets the control rules (§2).** The robot's mapper explores as an agent, through the same rules as any
controller. A start is refused, with the reason in the reply and in the status (`END_REFUSED`), when someone holds
control (`CONTROL_HELD`: an explorer never takes control from a holder, a person included), a Stop is latched, the
pose is LOST, the map was continued without a check of where the robot is (`MAP_UNVERIFIED`), the robot is not fit,
or a run is on. Otherwise it sends `ACTION_TAKE` once and drives while it holds control. A person's `ACTION_TAKE`
(a human takes from an agent), a `Stop` from anyone, or control going elsewhere ends the run at once (no more
`Intent`, no release: the control is not its own) and it does not resume by itself. `MAP_COMMAND_STOP_EXPLORING` ends
it the orderly way: zero, HOME, RELEASE. So a console that holds control cannot start a run (it must release first),
and the console's ordinary Stop and Take control end one without any `MapCommand`.

**New map and save.** `MAP_COMMAND_SAVE_MAP` keeps the map as it is now (a saved revision) and names it;
`MAP_COMMAND_NEW_MAP` keeps this map and begins another where the robot is, so the pose frame jumps and `map_id`
changes (§9). New map is refused while a run is on (`BUSY`); save is not. What a robot does to carry them out is its
own: the rover's roverslam saves, and for a new map restarts its mapper (rover-bot `docs/slam.md`); the status and the
`map_id` of §9 are what a console sees.

**Off limits.** `MAP_COMMAND_SET_OFF_LIMITS` carries the whole list of rectangles the robot is to keep out of (`MapRect`:
`min_x_m`, `min_y_m`, `max_x_m`, `max_y_m` in the map frame of §9, sides along its axes), replacing the list it held; an
empty list clears it. The robot takes the list whole or not at all: more than 64 rectangles, a coordinate that is not a
number or is more than 1000 m out, or a side shorter than 0.02 m refuses it with `REFUSAL_BAD_OFF_LIMITS` and words
that name the rectangle (`robo.mapcontrol.off_limits_problem` is the rule). Its planner keeps the body clear of every
rectangle. `MapStatus.off_limits` is always the list in force, so a console draws what the robot holds, and the cells
the rectangles cover are the map's `off_limits` layer (§9), saved with the map. The list belongs to the map: a saved
map keeps its own. A console sends the whole list each time, so its undo is sending the list as it was; the Map tab
grows a dragged rectangle out to whole cells (`mapcontrol.snap_rect`).

**Loading a saved map.** `MAP_COMMAND_LOAD_MAP` names a saved map (`MapStatus.saved_maps`: the names a load can use,
newest saved first, at most 16). The robot keeps the map it is on and goes on with the named one, as a map continued
after a restart: its `map_id` and off-limits list come back and the pose is unverified (`REFUSAL_MAP_UNVERIFIED` for a
start) until the robot's place on it has been checked. Refused while a run is on (`BUSY`), without a map store
(`NO_MAP_STORE`), for a name that is not usable (`BAD_NAME`) or that no saved map has (`REFUSAL_NO_SUCH_MAP`).

**Confirming the pose.** `MAP_COMMAND_CONFIRM_POSE` (added for rover-bot#46) is the operator saying the robot is where the map
says: a continued map's pose is unverified until something checks it, and a start is refused with `REFUSAL_MAP_UNVERIFIED`. The
robot's own pose estimate at that moment is the one vouched for, so it covers a person having driven the robot by hand since the
map was continued. The robot logs who sent it. Refused while a run is on (`BUSY`); on a map already verified it changes nothing
and is accepted. A robot whose mapper does not know the kind refuses it as `REFUSAL_NOT_SUPPORTED`. `maprun confirm-pose` sends it.
The same word finds a **LOST** pose again (rover-bot#46), with the robot standing still (a moving robot refuses it): the mapper sets
the pose's covariance (an sd of 0.6 m and 0.3 rad, UNCERTAIN, not LOST) and a start is allowed. With `at_home` (8) set, as on
`LOAD_MAP`, the robot stands ON THE HOME MARKER, facing along its centre line, on a map whose origin is the marker: its pose becomes
the map's origin (good to about 5 cm and 5 degrees) whatever it was; a map that did not begin on the marker refuses it.
`maprun confirm-pose --at-home` sends it. The Map tab shows **Confirm position** (with an "on the home marker" tick that is sent as
`at_home`) while the pose is unverified or LOST.
`MapStatus.map_unverified` (30, rover-bot#46) is set while the map's pose is unverified, and the Map tab shows its **Confirm
position** button only then. A start of the mapper continues the newest cleanly saved map by itself, verified, when the first
frame at rest agrees with the one saved with it; if the views differ it begins a new map and says why; a `LOAD_MAP` is checked the
same way, and continued unverified when the check fails.

**Loading with the robot on the home marker.** `MapCommand.at_home` (8, rover-bot#46) on `MAP_COMMAND_LOAD_MAP` is the operator
saying the robot was switched off and set ON THE HOME MARKER, facing along its centre line: the loaded map's pose is then the map's
origin (a hand placement: 5 cm and 5 degrees standard deviation) instead of the pose the map was saved with (a drifted estimate),
and counts as verified by that word, with the sender logged. It only means something for a map that was begun on the home marker;
for another map the mapper takes the saved pose and says so. `maprun load NAME --at-home` and the Map tab's **at home** box beside
Load send it.

**Going home.** `MAP_COMMAND_GO_HOME` (added for rover-bot#149) asks the robot to drive to the origin of the map it is on and
park on it: for a map begun on the home marker (a yellow tape triangle on the floor, the map's origin at its centre, map +x
along its centre line toward its point), centred on the triangle and facing the point. `limits.time_limit_s` and
`limits.speed_cap_mps` apply as for an explore start (0 = the robot's default); the box is ignored. It is started, refused and
ended like an exploring run (the same control rules, the same refusals, `EXPLORE_EXPLORING` and `activity` while it goes, `END_*`
at the end), so a console treats it as a run: the Stop button and `MAP_COMMAND_STOP_EXPLORING` end it the orderly way. Beyond
the explore run's own words the status says (additive fields of `MapStatus`): `home_phase`, the phase it is in, `"approach"`
(driving to a place where the marker is in view), `"search"` (standing and looking for it) or `"final"` (the last leg onto it),
and `"parked"` after the run has parked; `home_seen`, whether the marker was seen and agreed upon (with `"parked"`: false is
a park by the robot's estimate alone, which can be a metre off after a long run); and `home_park_error_m`, how far from the
triangle's centre the robot believes it stopped (the finds' spread and the blind part of the drive, or with no marker seen the
position filter's own uncertainty). The end is `END_DONE` with `end_text` "parked at home ..." (also when the marker was not
seen: `home_seen` says so), `END_BLOCKED` with "no known way home" when no floor the map holds as free leads there (the robot
does not explore to find one), or the explore run's other ends (`TIME_LIMIT`, `STOPPED_BY_PERSON`, `POSE_LOST`, ...). It is
refused while a run is on (`REFUSAL_ALREADY_EXPLORING`). A robot may also return home at the end of an explore run it
was set up to (rover-bot `slam_explore_return_home`): then `home_phase` is set during that part of the run and the end
is the explore run's. Also for the console's Home layer (robo-control#124; additive): `home_map` (field 31; 30 is `map_unverified`), this map's origin is
the home marker (the tape triangle's centre is map (0, 0), its point toward +x); `home_fixes`, `home_fix_age_s` and
`home_fix_shift_m`, the home fixes applied to this map's frame, how long ago the last one was and how far it moved the pose;
and `home_stage_x_m`, `home_stage_y_m`, `home_stage_valid` (fields 35 to 37), the staging pose a go-home run drives to first
(map frame; valid while `home_phase` is `"approach"` or `"search"`), which the Map tab draws as a ring named "stage". A
mapper that does not publish them leaves them 0/false and the console draws no marker. `python -m robo.maprun home [--wait] [--time-limit S]` sends it; the Map tab's Mapper group has a
"Go home" button beside Explore and Stop (the top bar's HOME button homes the servos and is another thing).

**Joining saved maps.** `MAP_COMMAND_JOIN_MAPS` (9, added for rover-bot#164) asks the robot's mapper to join two of its saved
maps into a NEW saved map: `join_a` (9) and `join_b` (10) name them as `saved_maps` does, `name` is the new map's
name (empty: the robot's default, `join-<A>-<B>`, `mapcontrol.join_default_name`). A and B are left as they were, and the joined map
is not loaded unless `load_joined` (12) asks for it (then the mapper restarts onto it as for `LOAD_MAP`, unverified). With `dry_run`
(11) the robot does the same computation and saves nothing: how a console looks before it joins. The join runs where the maps are,
on the robot (the rover's `map_join.hpp`, as its `make slam-join`), and takes seconds, so the answer (`reply_to`) comes when it is
done; meanwhile `MapStatus.join` (40, a `MapJoinReport`) names the request and says `running`. Its verdict stays in `join` after:
`joined`, `result_name`, B's transform into A's frame (`t_x_m`, `t_y_m`, `t_heading_rad`, A's pose = T o B's pose; `has_transform`,
and its sd), `matches_used` and `matches_left_out` (the accepted matches inside and outside the largest set that agrees),
`home_used`, `frame_is_b` (the joined map is in B's frame: only B began on the home marker), the stations of each map and the
`seconds` it took. Refused at once while a run is on or another join is computed (`BUSY`), without a map store, for a name that
is not usable or that no saved map has (`NO_SUCH_MAP`); refused when done on evidence that is too thin or disagrees
(`REFUSAL_JOIN_REFUSED`, 15), with the numbers in `reply_text`. `python -m robo.maprun join A B [--name N] [--dry-run | --load]`
sends it and prints the verdict. The transform is the claim that placed B; the joined graph is then solved once, which moves B a
little: `has_solved_origin` (21) and `b_origin_x_m`, `b_origin_y_m`, `b_origin_heading_rad` (22 to 24) say where B's origin is in A's
frame after that solve (also with `dry_run`; not set for a refusal before the solve, nor by a mapper from before them). The Map tab's
Join control previews a join with them ([console.md](console.md)).

A join can carry an operator's alignment, about where B lies in A: `has_align` (13) with `align_x_m`, `align_y_m` and `align_heading_rad` (14 to
16), B's origin in A's frame and its heading, the convention of the report's transform. Without `has_align` the three are ignored, so zeros with it
(B's origin on A's) are told from no alignment. The robot judges the maps without it first. Then it checks the alignment: it agrees, it decides
between two answers the matches leave open or makes a few matches enough, or the join is refused (`JOIN_REFUSED`) because the evidence contradicts it
or no match checks it. It never moves a join the evidence makes alone. One that is not finite, over 100 m or over a turn is
`REFUSAL_BAD_ALIGNMENT` (16; `mapcontrol.align_problem` is the same rule). The report repeats it (`has_align` 25, `align_x_m`, `align_y_m`,
`align_heading_rad` 26 to 28), says whether it decided (`align_decided` 29) and how far B's origin ended from it (`has_align_off` 30, `align_off_m`,
`align_off_heading_rad` 31 and 32). A join refused because strong evidence contradicts the alignment still has its transform: where the evidence puts
B. A mapper that does not know alignments joins without it, and its report has no `has_align`: a sender must look. `maprun join --align X Y DEG`
sends one (degrees there, radians on the bus). The Map tab has no control for it: [2026-12-20-join-alignment-ui.md](2026-12-20-join-alignment-ui.md)
says what one sends and gets back.

**Continuing a saved map from here.** `MAP_COMMAND_JOIN_AND_CONTINUE` (10, added for rover-bot#164) is "continue map A from here": the
map being built (B) is saved, joined to the saved map `join_a` as `JOIN_MAPS` joins, and the mapper goes on with the joined map (it
restarts) with the robot's pose carried through the join into the joined map's frame and taken as verified by the join's evidence, so no
`CONFIRM_POSE` is needed. `join_b` is the name B is saved under (empty: the name it has, or its map id when it has none), `name` the joined
map's (empty: `join-<A>-<B>`), and the alignment (13 to 16) is as for `JOIN_MAPS`. With `dry_run` B is saved and the join computed, nothing
else is saved and the mapper does not restart: the report says where the robot would be. Refused while a run is on or a join runs (`BUSY`),
while the pose is LOST (`POSE_LOST`) or unverified (`MAP_UNVERIFIED`), when A is the map being built (`BAD_NAME`), for an A no saved map has
(`NO_SUCH_MAP`), and on the evidence (`JOIN_REFUSED`); the answer comes when the join is done, as for `JOIN_MAPS`, and `MapStatus.join` is
its report. The answer is accepted only when the mapper goes on with the joined map (or, with `dry_run`, would): if the robot moved or
lost its pose while the join was computed, the joined map stays saved, is not gone on with, and the answer is refused as
`REFUSAL_NOT_CONTINUED` (17) with `reply_text` saying why. That value covers every way a join that held is not gone on with (the robot moved;
its pose was lost or not fresh at the join's end; no pose carried, or one too uncertain to take as verified; the mapper busy or ending; the
restart not prepared), so it always means "the join held, the joined map is saved (with `dry_run`: would be), the mapper stays on B"; the
refusals before the join and on its evidence keep their own values and leave no joined map. A mapper from before it answers these `NONE`,
`POSE_LOST` or `BUSY`, so a reader goes by the report (`joined` and not `continued`), as `mapcontrol.held_not_continued` does. The
report's own fields (33 to 40; a mapper from before them leaves them unset): `continue_here`, the report is of this kind (then `map_b` is
the name B was saved under); `has_carried_pose` with `carried_x_m`, `carried_y_m`, `carried_heading_rad`, the robot's pose at B's save
carried into the joined map's frame (A's pose = T o B's pose; also with `dry_run`), and `carried_sd_m`, `carried_sd_heading_rad`, its
uncertainty as the next start takes it (the pose's own and the transform's, the larger axis); `continued`, the mapper goes on with the
joined map (false with `dry_run`, a refusal, or a joined map not gone on with). `MapControl.join_and_continue` builds it and counts an
accepted one that is not a dry run as a restart (unless its report says it was not continued); `python -m robo.maprun continue A
[--here NAME] [--name N] [--dry-run] [--align X Y DEG]` sends it and prints the verdict and where the robot is in the joined map (exit 2
when refused, also for a joined map not gone on with, which it calls "joined, not continued", not "refused"). In the Map tab it is *Continue A from here*. The design is rover-bot's
`docs/2026-12-21-continue-from-join.md` and `docs/slam.md` ("Joining two maps").

*The objects of a joined map.* The mapper announces no keyframe of A or B on the joined map, only its station graph. The labeller
finds A and B in it by the times (`Station.stamp_ns`, `Keyframe.capture_ns`, which a save and a join keep), carries its objects and
the operator's edits of both into the joined map, publishes them under the joined map's id, and says in a `session/note` what it
carried and which stations it knows nothing of ([labeller.md](labeller.md#joined-maps-the-objects-of-both)).

The mapper's judgment of its sensors (robo-control#205; additive): `sensors` (field 38), one `SensorStatus` per sensor the mapper judges
(`kind` gyro, time-of-flight or camera; `state` not configured, present, absent or failed; `reason`, short words), in every status, idle
too; and `no_gyro_run` (field 39), true while a run is on without the gyro. A mapper that sends no list reads as `SENSOR_STATE_UNKNOWN`
for each sensor: the console then goes by the robot's data alone (#203, #204). `maprun status` prints a line per configured sensor; the
Map tab shows them (absent and failed in the warning colour, not configured nothing), marks a no-gyro run, and draws the time-of-flight
overlay only while the sensor is not said to be absent or failed.

## 11. The explore director: who chooses the next frontier

An exploring run picks, again and again, a frontier (floor the robot has seen, next to floor it has not) to drive to.
`ExploreLimits.director` of the `MAP_COMMAND_EXPLORE` says who picks: `DIRECTOR_UNSPECIFIED` and `DIRECTOR_ONBOARD`, the
robot's own rule (the nearest it can reach); `DIRECTOR_EXTERNAL`, a service on the lab network, which for the rover is the
explore director (`python -m robo.director`, [director.md](director.md)): a local language model that is shown the map, the
objects and the run so far. The robot still plans the way, drives it and keeps every safety rule; the director only chooses
among the places the robot offers. Added for robo-control#122 (`schemas/robo_v1.proto`, after `MapStatus`; additive, nothing
above changed). Keys: `bus.map_candidates_key`, `bus.map_choice_key` (C++: `TOPIC_MAP_CANDIDATES`, `TOPIC_MAP_CHOICE`). Neither
is activity for the recorder. `robo.maprun explore --director onboard|external` sets the field; `robo/testing/slam_fake.py`
`FakeMapper` is a fake robot that makes the offers and takes the choices.

**`ExploreCandidates`** (`robot/<id>/map/candidates`, from the mapper, reliable but dropped on congestion, so it never blocks
the mapper): sent each time the mapper is about to choose in a run whose director is external (and, `for_information` below, by a
mapper that offers them in an on-board run).
`map_id`; `decision_id`, rising within the run from 1; `wait_s`, how long the mapper will wait for a choice, counted from
this message; `pose` (x, y, yaw in the map frame of §9); `explore_time_s` and `path_m`, the run's time and path so far;
`limits`, the limits in force (`time_limit_s - explore_time_s` is the time left); and `candidates`, each an
`ExploreCandidate`:

| field | |
|---|---|
| `id` | stable for the same frontier within a run: a frontier offered again keeps its id, a new one gets a new one, an id is not reused |
| `x_m`, `y_m` | its middle, map frame |
| `size_m` | its length along the edge of the known floor |
| `path_m` | the length of the way the robot's planner found to it; 0 when it found none |
| `reachable` | the planner found a way its safety rules allow; a candidate that is not reachable is offered for the record and cannot be chosen |
| `tries` | legs already driven at it in this run |
| `stops` | of those, how many ended on a stop short of it (a bump, stuck, blocked, a safety stop) |
| `own_choice` | the one the robot's own rule would take (exactly one candidate has it) |
| `unknown_m2` | how much unseen floor (m2) a look from the place the robot would stand to look at this frontier would show (the robot's view-gain estimate); 0 when the robot does not estimate it |

`for_information` (field 10, added for robo-control#124): the mapper offers the candidates in a run whose director is on-board,
only to be shown (the console's Frontiers layer): `wait_s` is 0, it waits for nothing, no `ExploreChoice` is wanted or acted on
(the explore director ignores such an offer), `decision_id` counts the run's decisions from 1 and the candidate with `own_choice`
is the one it takes. A mapper that never sets it publishes offers only in external runs, as before.

**`ExploreChoice`** (`robot/<id>/map/choice`, from the director, reliable, never dropped): `decision_id` and `map_id` of the
`ExploreCandidates` answered; `candidate_id`, the `ExploreCandidate.id` chosen (0 = no opinion: the robot takes its own);
`end`, the director thinks the run is done (`candidate_id` is then ignored); `reason`, one sentence, at most 200 characters;
`director`, who chose, for the log (`"qwen4:35b-a3b-nvfp4@100.122.143.78"`: the model and the host it ran on); `took_s`, how long the
director took from the offer to this message. One `ExploreChoice` per offer; the mapper ignores a second.

**The mapper's promise.**

- It **never waits while moving.** It stops, offers, and waits; the robot does not drive during `wait_s`, and an offer is made
  only when it is standing and ready to choose. A run with an external director still ends on its time limit, a person taking
  control, a stop and every other end of §10, whatever the director does or does not say.
- **No valid choice within `wait_s` means its own choice.** A choice counts only if its `decision_id` is the one being waited on,
  its `map_id` is the map's, and it arrives within `wait_s` of the offer. The mapper may choose earlier than `wait_s` once a valid
  choice has come. A director that is switched off, unreachable, slow or wrong costs `wait_s` per decision, never a run: the
  robot takes the choice its own rule would have made, and says so (`MapStatus` below).
- **A choice naming an unknown or unreachable candidate is invalid** (an id that was not in the offer, or one with `reachable`
  false) and the robot takes its own choice; the same for a choice that names no candidate and does not `end`.
- **The director can never make it drive anywhere its planner and safety rules would not.** It chooses among candidates the
  robot offers, each already planned and checked by the robot; the way, the speed, the box, the off-limits rectangles, the stop
  and the time limit are the robot's. A director cannot name a place, only an id. `end` ends the run the orderly way (zero,
  HOME, RELEASE) as `END_DONE` with an `end_text` that says the director ended it and why; it is the only thing a director
  can do that makes the robot do less, and a robot may refuse to honour it while it has unvisited candidates (it then says
  so in `last_choice_reason`).

**`MapStatus`** (§10) says who chose: `director` (the `ExploreDirector` in force, the same as `limits.director`);
`last_choice_source` (`ChoiceSource`) with `last_choice_decision_id` and `last_choice_candidate_id` (0 when the run was ended
or there is no choice yet) and `last_choice_reason`:

| `ChoiceSource` | meaning |
|---|---|
| `CHOICE_SOURCE_UNSPECIFIED` | the run has made no choice yet |
| `CHOICE_ONBOARD` | the robot's own rule, because the run's director is on-board |
| `CHOICE_DIRECTOR` | the director's choice, valid and in time; `last_choice_reason` is its `reason` |
| `CHOICE_ONBOARD_LATE` | the robot's own: no valid choice for this decision came within `wait_s`, though a director has been heard in this run (a choice that came after `wait_s` counts here too) |
| `CHOICE_ONBOARD_INVALID` | the robot's own: the director's choice named an unknown or unreachable candidate |
| `CHOICE_ONBOARD_NONE_HEARD` | the robot's own: no choice came within `wait_s` and no director has been heard in this run |

For the four fallbacks `last_choice_reason` is the robot's words for it. A report of a run can therefore say, for every leg, who
chose and why. `robo.mapcontrol.director_text` and `robo.maprun status` print it ("director: external, last choice: director
(decision 7, candidate 7): ...").

**Instructions to the director** (`robot/<id>/map/instruction` and `robot/<id>/map/director`; added for robo-control#122 after
`FlightRecord`, additive; keys `bus.map_instruction_key`, `bus.map_director_key`; neither is a robot topic and neither is activity for
the recorder, which records both like any topic). An operator at a console (or `maprun`) tells the director what the run is for
without anything being written to the robot, and the director says what it holds.

**`DirectorInstruction`** (`robot/<id>/map/instruction`, from a console or `maprun`, reliable, never dropped): `kind`,
`INSTRUCTION_GOAL` (`text` replaces the goal), `INSTRUCTION_HINT` (`text` is one more hint to the goal in force) or `INSTRUCTION_CLEAR`
(drop the goal and hints sent this way); `text`, the goal at most 400 characters and a hint at most 200 (the director cuts more and
logs it), newlines and control characters collapsed; `sender`, who sends, for the director's log (`console tw@mac`,
`<user>@<host> maprun`); `instruction_id`, the sender's own and rising (the time in microseconds): the director acts on each
`(sender, instruction_id)` once. The robot does not subscribe. The director's model can only choose among the candidates the robot
offers, so an instruction needs no authority beyond what anyone on the bus has; the director logs each with its sender.

**`DirectorState`** (`robot/<id>/map/director`, from the director, reliable, dropped on congestion): sent when anything in it changes
and at least every 5 s, for every robot whose `MapStatus` (or offer, or instruction) the director has heard, so it is on the bus
before a run starts and a console that opens later has it within 5 s; a console takes a director not heard for 15 s as gone.
`director` (as `ExploreChoice.director`) and `model`; `goal` in force with `goal_source` (`GOAL_SOURCE_CONSOLE`, `_FILE`,
`_ARGUMENT`, `_NONE`) and, for the console's, `goal_sender`; `fallback_goal` and `fallback_source`, the file's or argument's goal a Clear
returns to; `hints`, each with its text, sender and time (oldest first, at most 6), and `map_id`, the map they belong to (a new map
drops the hints and keeps the goal); the newest decision's id, `last_candidate_id`, `last_end` and `last_reason`; `last_instruction` in
words; `offers`, `sent`, `not_sent` (for the whole director) and `last_error`. The precedence, the bounds, the persistence and an
example session are in [director.md](director.md).

**Questions to the director** (`robot/<id>/map/ask` and `robot/<id>/map/answer`; added for robo-control#173 after `CameraView`,
additive; keys `bus.map_ask_key`, `bus.map_answer_key`). Anyone on the lab bus asks what the robot and the lab cameras see now and
gets words back: a model's opinion from pictures, never a measurement, with the robot's measured values beside it.

**`DirectorQuestion`** (a Zenoh query on `robot/<id>/map/ask`, `Bus.request`; not published): `sender`, `question_id` (the sender's
own, rising), `text` (at most 400 characters; the director cuts more), `views` (`AskView`: `ASK_VIEW_ROBOT`, a fresh frame of each
of the robot's `Info.cameras`; `ASK_VIEW_LAB`, of each lab camera the director knows, its `cameras.json` and `--camera`;
`ASK_VIEW_MAP`, the map picture it draws for decisions, without candidates; `ASK_VIEW_KEYFRAMES`, the newest `keyframes` keyframes,
default 3, at most 6; none = robot, lab and map).

**`DirectorAnswer`** (the one reply, and the same message published on `robot/<id>/map/answer`, from the director, reliable, never
dropped, so a recording session has the exchange; the recorder takes it as activity): `question_id`, `sender` and `question` as
asked; `ok` with `text`, the model's words, or `error` (the egress check refused, no picture could be had, the model failed, busy);
`director` and `model`; `seconds` from the question's arrival to the answer, `model_s` the model's part; `frames`, each picture
(`DirectorFrame`: `view`, `name`, `time_ns` UTC with `time_source` "camera" (capture), "receipt", "keyframe" or "drawn", `sent`, and
a `note` for one not had); `measured`, lines in words of the robot's own measured values with their source and age (its pose and
distance from the map's origin, a parked go-home run's marker result, home-marker fixes, the lab cameras' tag pose); `map_id`. No
picture bytes are ever in it. A director that does not serve the robot (`--robot`) does not reply.

**The director's side.** One request to the model at a time, only the newest offer is worked on (a question waits behind any offer), an answer is sent only if it is
valid and in time (`wait_s` less a margin for the transport), and otherwise nothing is sent: never a late answer, never a
made-up one. [director.md](director.md) has what the model is given, the settings, and the measurements.

## 12. A robot's own command line

A robot whose firmware has a text command line can put it on the bus: lines in from the person holding control, the
robot's text out to everyone, both recorded like any message. The biped's adapter (`bipedd`, §5a) carries its ESP32's
CLI this way, over the board's UART (its USB tether's port) or the board's Wi-Fi CLI; what that relay does on the
robot's side is its README's. Added for robo-control#132 (`schemas/robo_v1.proto`, after `ExploreChoice`; additive,
nothing above changed). Keys: `bus.cli_in_key`, `bus.cli_out_key` (C++: `TOPIC_CLI_IN`, `TOPIC_CLI_OUT`).

**`CliLine`** (`robot/<id>/cli/in`, reliable, never dropped): `controller_id`, the sender; `line_seq`, the sender's
own, rising (a sender starts from the time in microseconds, as a `MapCommand`'s `request_id`); `text`, one line
without its line end. A typed line is activity for the recorder.

**Who may send.** The rule is `core/`'s (`ControlLease::accept_cli`), used by every adapter that has a command line:

- only the controller holding control: a line from anyone else is refused, as a `Home` is;
- only a `ROLE_HUMAN` holder: an agent holding control may not send one, as it may not arm (§3, [agent.md](agent.md)).
  A command line reaches everything the robot can do, its arming and its stored calibration included;
- not while a Stop is latched: the holder takes control again first (which clears it), as for an `Intent`.

From the holder a line counts as a heartbeat, relayed or refused, as a `Home` does. The adapter also refuses a line
it cannot pass on as one: empty, longer than the robot's limit (`Info.limits` `cli_max_line`; the biped's is 192, its
firmware's `linkproto::kMaxCliLine`), or holding anything but printable ASCII (a control character, a line end, a
byte above 126); and every line while it has no way to the robot (no board configured: `NO_LINK`). Each refusal is an
`Event` `CLI_DENIED` (warning) whose text names the sender, the `line_seq` and the reason; nothing reaches the robot.
`robo.cli_relay.line_problem` is the same text rule for a client, which checks before it sends.

**`CliOutput`** (`robot/<id>/cli/out`, from the adapter, reliable but dropped on congestion, so the robot's text
never stalls its adapter): one message per line, `text` without its line end. `input` is true for a line the
adapter has just passed to the robot (its echo, so the stream reads as a transcript) and false for a line the robot
printed: an answer, or something it says by itself (a verdict, a link edge, its boot log), published whoever holds
control and whether or not anyone does. `controller_id` and `line_seq` name the latest line relayed before this one
(empty and 0 when none since the adapter started): a loose correlation only, because the robot's command line says
nothing about which line a reply answers, and its own lines come between.

| Code | Severity | When |
|---|---|---|
| `CLI_DENIED` | warning | a line was refused: not the holder, not a human, a stop latched, too long, not printable, no link |

**Clients.** `robo.cli_relay.CliClient(bus, robot_id, controller_id)` sends lines (`send(text)` returns the `line_seq`;
`ValueError` when `line_problem` refuses it) and collects `outputs` and `denials`. `python -m robo.cli_relay
[--robot biped] [--connect HOST]` is a terminal for a person: it takes control as a human (pre-empting whoever
holds it), keeps it with neutral `Intent`s at 20 Hz, sends each line typed, prints `> line` for each relayed line,
the robot's lines as they come and `! ...` for a refusal; at the end of its input (Ctrl-D) or on Ctrl-C it sends
`Stop` and releases control, as every controller does (§2). `--listen` only prints `cli/out`. The console's
Command line tab ([console.md](console.md)) is the same client in a window; `cli_relay.cli_path`, `no_path` and
`parse_denial` read the Info's `cli` and a `CLI_DENIED` text for it.

## 13. A robot's flight records

A robot whose firmware sends records of its own puts them on the bus through its adapter, raw, so they are recorded
with the session instead of by a collector of their own. The biped's board sends one UDP datagram per control tick
(50 Hz armed), its events and a hello every second (its repo's `firmware/main/flight_rec.h` and
`docs/flight-recorder.md`); its adapter (`bipedd`, §5a) relays each one. Added for robo-control#134
(`schemas/robo_v1.proto`, after `CliOutput`; additive, nothing above changed). Key: `bus.flight_key` (C++:
`TOPIC_FLIGHT`).

**`FlightRecord`** (`robot/<id>/flight`, from the adapter, reliable but dropped on congestion, so a record never stalls
its adapter): one datagram per message. `data` is every byte of it, unparsed: the robot's format, which only the
robot's own tools decode. `header.source_time_ns` is the adapter's UTC clock when the datagram arrived
(`header.synced` says whether that clock was synchronised), the receive time the robot's own collector would have
written; the robot's own time is inside `data`. `sender` is the address it came from, `<ipv4>:<port>`. The adapter
never decodes, reorders, merges or repeats a record. The records carry their own sequence numbers, so every loss (on
the robot's Wi-Fi, a drop on congestion) shows as a hole.

**Who may send.** An adapter never takes records silently from anyone on its network: it says in `Info.limits`
where it takes them from, and every message names its sender. The biped's adapter takes them only from its board's
address when the board is on UDP; when the board is on the Pi's UART (and talks over Wi-Fi only for these records) it
takes them from any address that reaches its socket, and announces each new sender with an `Event` `FLIGHT_SENDER`.
Its README has the rule and its settings (the port, an off switch, the address to bind, a sender to pin).

| Code | Severity | When |
|---|---|---|
| `FLIGHT_SENDER` | info for the first sender, warning for a different one | records come from an address not heard from before |

**Recording.** The logger records them as any message ([recording.md](recording.md)); they are not activity. Only
the records in a recorded segment (with its pre-roll) are in the session.

**The robot's own file.** The biped's `tools/flight_export.py` (its repo) writes, from a session's `bus.mcap`, the
`.frec` files its standalone collector (`tools/flight_collector.py`) would have written for the same datagrams and
receive times, byte for byte; `tools/flight_reader.py` reads them unchanged.

## 14. What a robot believes it sees: the camera view

A robot whose only range sensor is its camera stops in front of things it does not name, and nobody watching the video can tell
which pixels it means. The robot's mapper publishes, about four times a second and at every stop decision, one small message about
ONE camera frame: where its floor model says the floor ends in each column band of the picture, what it treats as a foot (an
obstacle's base), the ranges it estimates, the body's corridor and the line it stops at. The console draws it over the video
(console.md, "The rover's view"). Added for robo-control#125 (rover-bot#123): `schemas/robo_v1.proto`, at the end; additive,
nothing above changed. Key: `bus.map_camera_view_key` (C++: `TOPIC_MAP_CAMERA_VIEW`); reliable, dropped on congestion (the next one
replaces it).

**`CameraView`** (`robot/<id>/map/camera_view`, from the robot's mapper). `frame_ns` (clock `frame_clock`, UTC) and `frame_seq`
name the frame it describes; `frame_ns` is the video's `X-Timestamp-Ns` for that frame, so a viewer matches by time. `pan_rad` is the
head's pan at the exposure. Everything is in pixels of the full-size picture (`image_width` x `image_height`) and in
millimetres along the floor from the lens along the robot's heading, so **a viewer needs no camera model**: every row it draws and
the range it labels it with are in the message.

- **Bands.** `bands` equal column bands from `band_x0`, `band_width` wide (the rover: 40 of 16 px). `band_state` is a byte each
  (`CameraBandState`: `NOT_DECIDED` the frame was not followed, `UNKNOWN` no model or no floor in this band, `CLEAR` the floor was
  followed to the reach, `FOOT` the floor ended). `band_row` is the picture row of the foot or of the reach, `band_range_mm` its range
  on the floor (-1 above the horizon: the camera does not place it; 0 none), `band_lateral_mm` its place to the left of the
  heading, `band_flags` bit 0 inside the body's corridor, bit 1 a foot in the nearest row (a bound, not a place). `status` and
  `used` say whether the frame was followed and why not ("blur (turning)").
- **Frame geometry.** `horizon_row`, `blind_row` and `blind_range_mm` (the strip below the nearest floor the camera shows).
- **Corridor.** `corridor_half_mm` and, for each of `corridor_range_mm` (ten, 0.4 to 2.4 m), the left and right edge as (u, v)
  pairs in `corridor_left` and `corridor_right`; a viewer joins them. `lens_ahead_of_front_mm` is the lens's distance ahead of the
  body's front.
- **`CameraStopView stop`.** The rule in force (`FAR`: stop when the nearest foot in the corridor is nearer than `stop_range_mm`;
  `NEAR`: remember feet, drive on certified floor, come to rest `rest_gap_mm` from the nearest); `stop_line` (u0, v0, u1, v1; empty
  when the distance is inside the blind strip); the nearest foot (`foot`, `foot_range_mm`, `foot_bearing_mrad`, `foot_band`,
  `foot_trusted`, `foot_frames` held in a row); `remembered` feet (each with a `line` when it is inside the picture); and
  `stopping` with `verdict` (the robot's own words, "camera stop: nearest floor end 56 cm at bearing -15 deg, stop distance 72 cm")
  and `verdict_age_ms`.
- **Floor model.** `floor_model` in one line ("6 prototypes, exposure gain x1.00"), `model_protos`, `exposure_gain`. (Whether a
  foot was decided by the model or by the reference's drift limit is `band_flags` bit 2, not set yet.)

**Size and rate.** Rows, ranges and flags are packed (`bytes`, packed `sint32`): a typical message of 40 bands with a verdict is
668 bytes, the largest the encoder allows (48 bands, a 199-character verdict, widest numbers) 1048 bytes; about 4 a second, plus one
at each stop decision. The rover's publisher is hand-written and byte-identical to the library's serialisation
(rover-bot `sim/tests/test_camera_view_wire.py`).

**Matching.** The head sweeps, so a message is drawn only over the frame it describes (`frame_ns` within 70 ms of the frame's
exposure), or over frames taken while the pan has not moved (the same picture of the same floor), fading after 0.15 s and hidden after
0.5 s. A viewer with no exposure time for its frame draws nothing.

## 15. A run's record: the robot's streams, its ring, catching up

*Designed for robo-control#137 and rover-bot#163. The messages are in `schemas/robo_v1.proto`, additive: nothing above
changes. `robo/testing/record_fake.py` publishes them with a ring and answers `rec/replay`; `robo/record.py` holds the
ring's and the replies' limits and what of a request a reply leaves unfilled. [recording.md](recording.md#a-runs-record-from-the-robot) has the reasons, the measured rates, what the logger
does with a gap, how a session is cut into runs and the order of work.*

A robot whose fusion must be replayable (the rover's `roverslam`) publishes what it would otherwise write to a
recording on its own disk. That covers its inputs, as it took them, and the rows its filter and explorer write. The
lab's logger records them like any message, and the robot writes no record file. Everything such a robot publishes
also goes into a ring of the last 180 s. A subscriber that joins late or loses the link asks for what it missed by
sequence number. Camera frames stay off the bus: their ring is the camera server's (§6, "Frame numbers and catching
up"). The robot publishes only an index of the frames its fusion took. The keys are built by `bus.rec_events_key`,
`rec_frames_key`, `rec_table_key(id, name)`, `rec_run_key`, `rec_status_key`, `rec_replay_key` and
`session_hole_key`; in C++ (`core/include/robo/bus_env.hpp`) they are `TOPIC_REC_*`, `rec_table_topic(name)` and
`TOPIC_SESSION_HOLE`. `rec/table/<name>` is matched by `bus.message_type` the way `camera/<name>/video` is.

**Sequence numbers.** `Header` gains `stream` (field 5): the publishing process's instance, which is its start time in
microseconds (UTC). It is the same on every topic that process publishes, and 0 on a topic that no ring keeps.
`Header.seq` already counts from 1 per publisher and topic. So `(key, stream, seq)` names one message, and a gap in
`seq` within a stream is a missed message. A publisher that restarts is a new stream with `seq` from 1 again; what was
not received of the old stream is gone. A robot with a ring sets `stream` and `seq` on every topic it publishes: the
`rec/` keys, and also `pose`, its `map/` keys (§9 to §11) and `map/camera_view` (§14). The ring holds all of them.

**The streams** (the rover's rates, measured on three runs of 2026-12-12; sizes as serialised):

| Key | Carries | Rate, size | Bytes/s |
|---|---|---|---|
| `rec/events` | the robot's own event records in its recorder's order: IMU reports at full rate (the rover: game rotation vector, gyroscope and accelerometer at 100 Hz each, 324 a second), and the `State`, `Intent`, `Event` and `ControlState` its fusion took, with its arrival times; also IMU restarts, camera-stream notes and, once fitted, time-of-flight frames | a batch every 100 ms, about 1.7 KB (32 IMU reports, 2 States, 2 Intents) | 17 KB/s (24 KB/s with an 8x8 time-of-flight sensor at 15 Hz) |
| `rec/frames` | one row per camera frame the fusion took: the server's frame seq, exposure and arrival times, size, CRC and the pan at exposure | a batch every second, 15 rows | 0.5 KB/s |
| `rec/table/odom` | the filter's row per frame (rover-bot `odom_csv.hpp`, 36 columns) | a batch every second, 15 rows of about 240 B, with the header line | 4.0 KB/s |
| `rec/table/explore-trace` | the explorer's row every 100 ms while a run is on (37 columns) | a batch every second, 10 rows of about 168 B | 2.0 KB/s |
| `rec/table/home`, `home-fixes`, `corrections`, `explore-decisions` | the home marker's finds and fixes, the corrector's matches, the director's decisions: one row per occurrence | a batch at most every second while rows come | under 0.2 KB/s together |
| `rec/run` | a run's start and end: its id, map, limits, the lines of the rover's `run.txt` and `meta.txt` | 2 a run, 3 to 7 KB each | (none) |
| `rec/status` | what the ring holds | 1 Hz, about 400 B | 0.4 KB/s |

Together that is about 24 KB/s (0.2 Mbit/s), beside about 300 KB/s for one reader of the camera stream. Every batch
stays under 32 KiB (`slam.MAX_MESSAGE_BYTES`): a batch is closed at its period or at 16 KiB, whichever comes first,
and every open batch is closed at a run's start and end. The rover publishes these always, not only during runs (an
idle rover adds the same 24 KB/s), so the logger's pre-roll holds the seconds before a run. None of them is activity
for the recorder except `rec/run`.

**Time-of-flight frames in `rec/events`.** In the format `rover-events-1` a record is `int64 boot_ns`, `u16 kind`,
`u16 0`, `u32 len`, then `len` bytes. A depth frame of the rover's range sensor is a record of kind 19 whose `boot_ns` is
the end of the sensor's read and whose payload is (rover-bot `pi/slam/tof_record.hpp`): `u8 side` (4 or 8), 7 zero bytes,
then for the `side * side` zones in row order `u16 range_mm[n]` (0: no target), `u16 sigma_mm[n]`, `u8 status[n]` (the
sensor's own code) and `u8 valid[n]` (1: a range the sensor vouches for), little endian: 392 bytes for 8 x 8. Row 0 is
the top row of the sensor's view and column 0 its left column, seen from behind the sensor. The console reads these
records for its display (`robo/console/tof.py`); no other key carries the frames.

**Messages** (as in the schema, comments shortened there and here):

```proto
// robot/<id>/rec/events: a run of the robot's own event records, exactly as its recording format holds them.
message RecordEvents {
  Header header = 1;             // stream and seq set; source_time_ns when the batch was published
  string format = 2;             // the robot's record format: "rover-events-1" (rover-bot pi/vision/recording.hpp, events.bin)
  uint32 count = 3;              // records in `records`
  bytes records = 4;             // `count` records back to back (the rover: int64 boot_ns, u16 kind, u16 0, u32 len, payload)
  int64 first_boot_ns = 5;       // the first and last record's time on the robot's boot clock, to cut by time without decoding
  int64 last_boot_ns = 6;
}

// robot/<id>/rec/frames: the frames the robot's fusion took from one camera, in order.
message FrameIndex {
  Header header = 1;
  string camera = 2;                    // "mast", as Info.cameras
  uint64 camera_stream = 3;             // the camera server's X-Stream-Id: `seq` below counts in it
  repeated uint64 seq = 4;              // X-Frame-Seq of each frame
  repeated int64 sensor_boot_ns = 5;    // exposure start, boot clock (X-Sensor-Boot-Ns; the arrival time when the frame had none)
  repeated int64 arrival_boot_ns = 6;   // when the fusion had the whole frame, boot clock
  repeated uint32 size = 7;             // JPEG bytes
  repeated fixed32 crc32 = 8;           // of the JPEG (zlib's), so a reader knows the frame it holds is this one
  repeated sint32 pan_mrad = 9;         // the head's pan at the exposure, milliradians, counter-clockwise, 0 ahead
  repeated uint32 flags = 10;           // bit 0: the stream gave no sensor time for this frame
}

// robot/<id>/rec/table/<name>: rows of one of the robot's tables, as CSV text.
message RecordRows {
  Header header = 1;
  string table = 2;              // <name>, the file the rows belong in without ".csv": "odom", "explore-trace", ...
  string columns = 3;            // the header line, without its line end; in every message, so a late joiner can read the rows
  repeated string rows = 4;      // each row without its line end, exactly as the robot's file would hold it
  string run_id = 5;             // the run the rows belong to (RunRecord.run_id); "" outside a run
}

enum RunPhase { RUN_PHASE_UNSPECIFIED = 0; RUN_START = 1; RUN_END = 2; }
message KeyValue { string key = 1; string value = 2; }

// robot/<id>/rec/run: a run begins or ends (an exploring run, a go-home run, or driving by hand while mapping).
message RunRecord {
  Header header = 1;
  RunPhase phase = 2;
  string run_id = 3;             // the run's UTC start, "20261212-212816": the name the robot's tools know a run by
  string kind = 4;               // "explore", "go_home", "hand"
  string map_id = 5;
  uint64 request_id = 6;         // the MapCommand that started it; 0 for none
  int64 start_boot_ns = 7;       // the start on the robot's boot clock, and the same moment in UTC: the pair that puts
  uint64 start_utc_ns = 8;       //   the record's boot times on the wall clock
  int64 pre_ns = 9;              // the run's record begins this long before the start (the rover: 4 s)
  int64 end_boot_ns = 10;        // RUN_END only
  int64 tail_ns = 11;            // the run's record ends this long after the end (the rover: 4 s)
  ExploreEnd end_reason = 12;    // RUN_END only, with end_text
  string end_text = 13;
  repeated KeyValue run = 14;    // run.txt's lines in order: at the start the opening ones, at the end all of them
  repeated KeyValue meta = 15;   // meta.txt's lines: at the start the recording's own, at the end the closing run_ lines
}

message RecordTopic {
  string topic = 1;              // "rec/events", "pose", "map/tiles", ...
  uint64 newest_seq = 2;         // the newest published
  uint64 oldest_seq = 3;         // the oldest the ring still holds, and its time (UTC)
  uint64 oldest_ns = 4;
  uint64 run_first_seq = 5;      // the first message of the current run's record, its pre-roll included; 0 = no run on
}

// robot/<id>/rec/status: what one publisher's ring holds. Every second.
message RecordStatus {
  Header header = 1;             // header.stream: the publisher
  int64 boot_ns = 2;             // the publisher's boot clock at header.source_time_ns (a boot-to-UTC pair every second)
  string run_id = 3;             // the run on; "" for none
  repeated RecordTopic topics = 4;
  uint64 ring_bytes = 5;         // used, of ring_capacity; ring_seconds: how far back the oldest message is
  uint64 ring_capacity = 6;
  float ring_seconds = 7;
  uint64 replies = 8;            // catch-up replies sent since the start
}

// robot/<id>/rec/replay: a Zenoh query for messages missed, answered with one RecordReply. Each carries a Header,
// as every query on the bus does (Bus.request and Bus.serve stamp it).
message RecordRequest {
  Header header = 1;
  string topic = 2;              // the topic the messages were published on: "rec/events", "map/keyframe", ...
  uint64 stream = 3;             // their Header.stream
  uint64 from_seq = 4;           // the first wanted
  uint64 to_seq = 5;             // the last wanted, inclusive; 0 = up to the newest
  string requester = 6;          // for the robot's log: "mira logger 12345"
}
message RecordReply {
  Header header = 1;
  string topic = 2;
  uint64 stream = 3;
  bool known_stream = 4;         // false: the publisher has restarted since; nothing of that stream is held
  uint64 oldest_seq = 5;         // what the ring holds of the topic now
  uint64 newest_seq = 6;
  repeated bytes messages = 7;   // each wanted message the ring holds, exactly as published (its own Header), seq rising
  bool more = 8;                 // cut at the reply's size limit: ask again from the seq after the last one sent
}

// session/hole: a gap in a session's record the logger could not fill.
message RecordHole {
  Header header = 1;
  string session_id = 2;
  string key = 3;                // the full key, or the camera's: "robo/robot/rover/camera/mast"
  uint64 stream = 4;
  uint64 from_seq = 5;           // the missing messages (or frames), inclusive
  uint64 to_seq = 6;
  uint64 from_ns = 7;            // the span, UTC, between the messages had on either side
  uint64 to_ns = 8;
  string reason = 9;             // "out of the ring", "publisher restarted", "no answer"
}
```

**`RecordEvents`** carries the robot's records unparsed, as `FlightRecord` (§13) does: the robot's own tools decode
them, and the lab writes them back as the robot's file byte for byte. The order is the robot's recorder's, which is the
order its replay takes them in. That is why the IMU travels inside it and not in a message of its own: a separate stream
merged by time could reorder samples against the `State`s around them, and the replay would then differ from the run.
`format` names the layout; a robot that changes it changes the name.

**`FrameIndex`** joins the camera stream to the fusion: a reader takes each frame's JPEG from the video the recorder
wrote, by `camera_stream` and `seq`, and checks `size` and `crc32`. The pan at exposure is the fusion's own (the
rover's `pan_mount`, the value `CameraView.pan_rad` carries).

**`RecordRows`**: a table travels as its header line and its rows, so a column the robot adds reaches the tools that
read the columns by name with no schema change. This is the rule of `LayerSpec` (§9) applied to tables.

**`RunRecord`** bounds a run in a session (recording.md, "Runs in a session"). It is also the exact run id and UTC
start the map archive estimates today from `MapStatus`.

**The ring.** The publisher keeps every message it publishes on a ringed topic, serialised as sent, for 180 s, in a
buffer allocated once at start (the rover: 16 MiB; about 6 MB used at its rates). The oldest message goes first, when
it is older than 180 s or when the buffer is full. `rec/status` says what is held. A ring covers a robot's whole
process: its existing pre-roll (the last 4 s held for a run's recording) is the head of this ring.

**`rec/replay`.** A Zenoh query (`Bus.request`) with a `RecordRequest`, answered with one `RecordReply` holding the
wanted messages the ring still has, from `max(from_seq, oldest_seq)`. A reply holds at most 256 KiB of messages
(`more` then says to ask again). The robot answers on a thread of its own, one query at a time and at most 2 MB/s,
so a catch-up never delays its live messages or its control loop. Answering only reads the ring: a request changes
nothing on the robot, and anyone on the bus may ask. A subscriber puts each message of `messages` through the same
path as one that arrived live. A message it already has (the same `stream` and `seq`) is dropped.

**Delivery.** Every `rec/` key except `rec/replay` is reliable but dropped on congestion (`bus.drop_on_congestion()`,
which adds `rec/table/<name>` to `bus.DROP_ON_CONGESTION`; C++ `drop_on_congestion()`), like `map/`: the robot never waits for a subscriber, and what is dropped is in the ring.
`session/hole` is the logger's, reliable.

**Also added** with these messages: `SessionState.recovering` (holes being asked for now) and `SessionState.holes`
(the session's holes that could not be filled); `VideoRecording.holes` (frames of the file the camera's ring could no
longer give, as `SeqRange` pairs of `from_seq` and `to_seq`) and `VideoRecording.camera_stream`.

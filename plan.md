# robo-control: plan

*2026-11-27. How to meet [requirements.md](requirements.md). Based on the biped repo at 014e1385 and
`origin/console/v2` b42e0795, the rover repo at bc807a5, and Tom's responses of 2026-11-27 to the
[review](requirements-review.md) and to the first draft of this plan (both in git at 0b9f77c).*

## 1. Build or adopt

| Need                                      | Decision                                                                                                              | Why                                                                                                                                                                                                                               | Main risk                                                                                                     |
| ----------------------------------------- | --------------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------- |
| Pub/sub bus                               | **Adopt Zenoh** (accepted)                                                                                            | Homebrew install on the Mac, apt on Linux/Pi; Python, C, C++ bindings; peer-to-peer or routed; a C client that lists ESP-IDF over UDP/Wi-Fi if a firmware ever joins                                                              | Lab server ↔ rover Pi over Wi-Fi measured (S2): no loss, p99 ≈ 10 ms, longest gap 97 ms; the Mac legs are not yet run                                             |
| Log container                             | **Adopt MCAP** for bus messages                                                                                       | MIT; no ROS needed; stores any serialisation with its schema; each message keeps a source and a receipt time                                                                                                                      | —                                                                                                             |
| Video                                     | **Recorded at the camera, off the bus**, as a video file plus per-frame capture times, listed in the session manifest | Video need not be on the bus if it can be correlated later; the bench cameras already record this way (mp4 + `.pts`)                                                                                                              | Live viewing needs its own stream per camera                                                                  |
| Message schemas                           | **Protobuf**, using Foxglove's published schemas where one exists                                                     | Rerun and Lichtblick decode them without custom code; unknown Protobuf messages are still plottable by reflection                                                                                                                 | None found                                                                                                    |
| History view                              | **Rerun**, pinned, in its own window (accepted, at least at first)                                                             | Native viewer; time series, message table, video, 3-D; reads MCAP; imports MuJoCo models (0.44, 2026-11-25); serves live data and files                                                                                           | Breaking releases every few weeks; a second window; native video playback had problems in 0.24, not rechecked |
| Teleop, live state, safety bar, authority | **Build new in robo-control**, rover first                                                                            | No tool surveyed can command a robot safely (stop on loss of commands, control hand-over). Console v2 seemed very buggy on a brief try, so it is a source of parts and tests, not the base                                                                             | Python's run-time errors: covered by tests and crash reporting (§3)                                                                                    |
| Agent interface                           | **Build** a small MCP server over the bus                                                                             | Every existing robot MCP server wraps ROS. MCP is model-agnostic, so local and hosted models both work                                                                                                                            | —                                                                                                             |
| Framework                                 | **Not ROS 2, not ArduPilot/MAVLink, not LeRobot**                                                                     | ROS 2: macOS is Tier 3 (source build) and micro-ROS for ESP-IDF says "not ready for production use". MAVLink: no biped support. LeRobot: assumes the host drives the servo bus at ~30 Hz, and derives timestamps from frame index | Revisit ROS 2 only if the rover reaches lidar SLAM (its design's stage 4)                                     |

Not evaluated: Redis, MQTT. The lab's ansible repo has an `mqtt-broker` role; what uses it was not
checked.

## 2. Architecture

```
 command console        agent interface        lab-server functions
 (one window/robot)     (MCP server)           (logger, simulators, external cameras)
        │                     │                        │
 ───────┴─────────────────────┴───────────┬────────────┴───────────  Zenoh bus
                                          │
                                   ┌──────┴──────┐  firmware's own protocol  ┌──────────┐
                                   │   adapter   │ ◄───────────────────────► │ firmware │
                                   │ (on the Pi) │  (serial / UDP)           │ or twin  │
                                   └─────────────┘                           └──────────┘
```

Console, agent interface and lab-server functions are functions, not machines: any of them can share a
machine, and none depends on the console being present.

**The adapter.** One per robot, on the robot's Pi. It speaks the firmware's existing protocol on one
side and the bus on the other, and it is the only thing that does.

- Firmware protocols do not change to adopt the bus.
- The simulator replaces the firmware below the adapter, so the adapter under test is the adapter that
  runs on the robot.
- The adapter never originates motion. It relays each command it receives, one for one, and stops when
  they stop, so the firmware's own command timeout is what stops the robot.
- The adapter holds the robot's control lease, so authority works with no console running.
- The biped's adapter is `bipedd`, C++ on `core/` like `roverd`, in the biped's repo (`pi/bipedd`). It
  runs on the biped's Pi and is the only commander of its control board; in simulation it runs beside
  the link twin, on the machine that runs the stack.

**Topics** (per robot, `robot/<id>/…`):

| Topic        | Direction               | Content                                                                                                           |
| ------------ | ----------------------- | ----------------------------------------------------------------------------------------------------------------- |
| `info`       | adapter → all, retained | Robot id, firmware version and commit, the git commit of its description, calibration id, camera stream addresses |
| `state/…`    | adapter → all           | Joint or wheel state (measured and commanded), IMU, range, power, link/arm state, health; source-stamped          |
| `event`      | adapter → all, reliable | Arm/home edges, limit and guard trips, faults                                                                     |
| `cmd/intent` | controller → adapter    | The robot's high-level command (biped: vx, vy, wz, crouch…; rover: v, ω, pan) with sequence number                |
| `cmd/stop`   | anyone → adapter        | Stop; never needs control                                                                                         |
| `control`    | adapter → all           | Who holds control, their role (human, agent), since when                                                          |
| `cli`        | controller ↔ adapter    | Biped only, for now: the ESP32's text command line, relayed and logged                                                        |

`session` carries the logger's state (recording, idle, absent). `lab/…` carries external-camera
announcements and tag poses.

**Robot description.** A file in the robot's repo, generated from its CAD and committed once: joints or
wheels with limits, sensors, cameras, command channels and ranges, state names, and the display model.
The console loads it from the robot's checkout; the adapter publishes only which commit it was built
from. Where the model is itself a build product (the biped's plant, generated from CAD into `build/`), the
description names it and `make console ROBOT=<id>` builds it (§4).

**Authority.** One commander per robot, held as a lease that expires without renewal. Anyone may take a
free lease; a human console takes it from an agent at any time. Stop is honoured from anyone. Limits
stay in firmware. Network membership is the only access control.

**Time.** One source for every machine on the LAN and the Tailnet: the lab server (mira). Its chrony
follows public servers (System76's NTS servers and the Ubuntu pools) and serves the LAN and the Tailnet;
the Mac, the rover's Pi (systemd-timesyncd, set by the rover's `make deploy`) and, through the router's
DHCP option 42, the biped's ESP32 take time from it. The router is not a source: its NTP service runs
13.5 ms behind UTC (S3 below). Each process judges its own host's sync state without root and reports
it in every message's header and on `host/<host>/clock` (docs/interfaces.md §1); the session manifest
records each host's state. Every message has a source time; the logger adds receipt time.

The rover's microcontroller: each state line carries the ATmega's `millis()`, and `roverd` maps that
onto the Pi's clock, which is better than stamping at receipt. The aLaMode's battery-backed RTC is a
DS3231 on the Pi's I2C bus (0x68, through the board's level translator; checked on the rover
2026-12-04, where an earlier note here had it as an SPI part that the rover's wiring ruled out). Its
job is to give the Pi the right time from boot, before NTP answers or with no network: the rover's
`make deploy` enables it, the kernel sets the system clock from it when its driver loads and writes
NTP time back to it while the Pi is synchronised. It is not a source of millisecond timestamps.

**Recording.** The logger subscribes to everything and writes one session directory: an MCAP of bus
messages and a manifest (label, notes, robots, firmware/schema/description commits, clock states, and
each camera's video file with its frame times). Each camera's stream is recorded beside the logger,
at the capture times the camera stamps, while the logger records. Recording is activity-gated: it stops after 3 min with no command and no motion, and starts again
on the next command, with a few seconds of pre-roll kept in memory so the start of a motion is not
lost. A stop-then-start within one sitting is one session with gaps. The logger runs as a service on the lab server
([docs/lab-server.md](docs/lab-server.md)); a launcher starts its own only when that service is not on its bus. When no logger is present the
safety bar says so and the agent interface reports it in its tool results; nothing is blocked.

**Playback.** (a) History shows the robot model at the selected time. (b) A session's commands can be
re-sent to the robot's twin at their recorded times. (c) A comparison report sets the twin's response
beside the recording (the biped's #259).

## 3. Language

Decided: **Python for the console, C++ for everything that runs on a robot.**

|                    | For                                                                                                                                                                                                       | Against                                                                                                                                                |
| ------------------ | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------ |
| **Python (PyQt6)** | MuJoCo's official bindings (3-D view, twins); Rerun's layouts are scriptable only from Python; pyqtgraph; zenoh and MCAP libraries; console v2's working parts and tests can be reused; fastest to change | Errors surface at run time, so it depends on tests; needs a venv on each machine                                                                       |
| **C++ (Qt)**       | One language with `roverd` and both firmwares, so bus, lease and stop code is written once; MuJoCo is a C library; zenoh-cpp and MCAP C++ exist; the biped repo's sanitizer and lint gates carry over | Slowest UI iteration; Rerun has no C++ layout API; nothing reusable from v2's Python; plotting needs another library                                   |
| **Rust**           | Zenoh and Rerun are both Rust, and embedding the Rerun viewer in our own window (History as a tab, not a second window) is only possible here; strict compiler suits agent-written code                   | No Qt: a different UI toolkit (egui); MuJoCo bindings are community-maintained (not checked); a third language with no existing code in either project |
| **Swift**          | Best native macOS feel                                                                                                                                                                                    | macOS only, and the console is a function that may run on the Linux server; no Zenoh Swift binding is listed                                           |

Why Python: the console is mostly views over MuJoCo, plots and Rerun, where Python has the first-class
libraries, and UI work is where iteration speed matters.

To keep the safety rules in one place: the lease and stop logic is a small C++ library, which
`roverd` needs in C++ anyway, and the Python console loads it (as v2 loads `libbimo_console`).

**Crash reporting.** Python's weakness is that errors surface at run time, so every one is caught and
reported:

- One handler covers the main thread, worker threads and Qt callbacks (`sys.excepthook`,
  `threading.excepthook`; PyQt6 aborts the process on an unhandled exception in a slot unless a hook is
  installed), with `faulthandler` for crashes in native code.
- The handler's first act is to send stop and release control. Then it writes the trace, console
  commit, robot and session id to `crashes/` (untracked) and shows the operator a notice. The console
  keeps running where it can.
- A trace is fingerprinted by exception type and call path (files and functions, no line numbers or
  values). A fingerprint not seen before is filed as a GitHub issue through `gh`, with home-directory
  paths removed; a known one adds a count to its issue. Filing happens in the background and never
  blocks the window.
- Until the repo has a GitHub remote, traces stay in `crashes/` and are filed when one exists.
- Issues are filed under whichever account `gh` is logged into on that machine.

## 4. Repository layout

```
robo-control/
  requirements.md  plan.md  AGENTS.md
  schemas/         Protobuf messages
  core/            C++: topics, control lease, stop
  robo/logger/     MCAP writer, session manifest, importers
  robo/console/    window shell, safety bar, tabs, gamepad, keymap
  robo/agent/      MCP server
  robo/playback/   replay to a twin, comparison report
  tests/
```

Robot-specific code lives in the robot's repo: its adapter, its description, its twin, and a console
plugin (pre-drive checks, any robot-specific tab).

**Finding the robots.** The console expects the robot repos in adjacent directories (`../robot`,
`../rover-cam`), and the robot repos find `schemas` and `core` in `../robo-control` the same way. One
variable overrides the location.

**Running.** `make console ROBOT=rover` (or `biped`; the twin by default, `SIM=0` for the robot) first runs one agreed
target in the robot's repo, which builds whatever the console needs there (adapter, twin, model) if it
is stale, then opens the window. robo-control knows that target's name and nothing else about the
robot's build.

**The main checkout always launches.** `main` in `~/code/robo-control` is what Tom runs, against the
main checkouts beside it. Development happens in worktrees and reaches `main` only by fast-forward
after `make prepush`, which includes a launch test: the console starts against each robot's twin,
drives it for a few seconds and exits cleanly. A worktree run uses its own bus namespace, so a console
under development cannot command a robot that the main checkout is driving.

## 5. Phases

Each phase ends with something that runs and a check that proves it.

### Phase 0: repo and spikes

- Local git repo (done, 0b9f77c); `AGENTS.md` (native windows only, gates, recorded data out of git).
- **S1, history on real data.** Convert one existing biped session (`.frec`, console JSONL, mp4 +
  `.pts`) to MCAP and open it in Rerun with the biped's model. *Check:* scrubbing moves plots, pose and
  video together; list what Rerun cannot do from the History tab's requirements. Records what a later in-console History tab would have to add.
- **S2, bus on the real network.** Zenoh between laptop, lab server and the rover's Pi: 20 Hz commands
  and 50 Hz state for 30 min over Wi-Fi. *Check:* latency distribution and loss, written down.
  The tool is `robo/bus_spike.py` (standalone: the standard library and `eclipse-zenoh`): 96-byte
  messages at 20 Hz and 384-byte ones at 50 Hz on `spike/<run>/…`, best effort with DROP as the bus
  sends `cmd/intent` and `state`, echoed by the other host; it reports round trip, one-way times with
  the hosts' clock offset taken out (and that offset), loss each way and the longest gaps.
  - Loopback on the lab server (2026-11-29, 5 min, a smoke test and the tool's own floor; Python and a
    busy machine, not the network): no loss of 21 000; round trip p50 0.2–0.3 ms, p99 3.5 ms, p99.9 12–17 ms, max 71 ms;
    longest gap between arrivals 96 ms.
  - Lab server (wired) to the rover's Pi (Wi-Fi), 2026-11-29, 30 min, best effort/DROP, scouting off:
    no loss of 36 000 commands or 90 000 states either way, nothing reordered or duplicated. Commands:
    round trip p50 3.8 / p90 6.0 / p99 9.3 / p99.9 16.2 / max 59 ms; one way out p50 2.1, p99 7.6, max
    31 ms. State: round trip p50 3.9 / p99 9.8 / max 66 ms. Longest gap between arrivals 97 ms (none over
    100 ms, against the rover's 300 ms command timeout). Pi clock minus lab server −4.3 ms.
  - Mac–lab server and Mac–Pi over Wi-Fi: not yet run; the Mac's wired adapter takes the route (#43).
- **S3, clocks.** Point laptop, lab server, Pi and ESP32 at the lab server's NTP; measure each offset
  and the ESP32's (`t_us`). *Check:* a number for each, and the Mac reporting its sync state.
  - From the lab server, 2026-11-29, `python -m robo.clock --server …` (SNTP, the fastest of 6 exchanges
    per round, 10 rounds over 5 min; lab server minus server, median and range):

    | Server | Offset | Round trip |
    |---|---|---|
    | router (192.168.2.1, stratum 2) | +13.47 ms (+13.32 to +13.68) | 1.1 ms |
    | time.nist.gov (stratum 1) | +0.35 ms (−0.77 to +2.13) | 13 ms |
    | time.apple.com (stratum 1) | +0.33 ms (−2.19 to +1.44) | 47 ms |
    | time.cloudflare.com | +0.65 ms (−1.57 to +3.14) | 30 ms |
    | 1.pool.ntp.org | −0.70 ms (−9.4 to +4.8) | 45 ms |
    | 2.pool.ntp.org | +0.06 ms (−45 to +2.0) | 42 ms |

    The lab server's chrony puts it 0.7 ms ahead of its selected source. The router is steady but
    13.5 ms behind every public server, so the lab server is the source.
  - Before the change (#9): the Mac about 125 ms slow, the Pi within 4 ms.
  - Each host against the lab server once it serves, and the ESP32: not yet measured (#44).

### Phase 1: core

- `schemas`, `core` (lease, stop, source stamping), and the logger.
- *Check:* a scripted fake robot publishes for 10 min; the session opens in Rerun; a test reads the MCAP
  back complete and in order with both timestamps; lease tests cover take, pre-empt, expiry and stop.

### Phase 2: drive the rover in the simulator (first milestone)

- Rover twin: a MuJoCo rover in a room with walls, speaking the firmware's serial lines over a pty and
  rendering the mast camera.
- `roverd` in C++, built for macOS and the Pi, running against the twin.
- Console shell: safety bar, Current-state tab (schematic with commanded and measured wheel speeds and
  pan angle, pack voltage, range), camera pane, game controller, keyboard.
- *Check:* **Tom drives the simulated rover around the room with the controller.** Releasing the
  sticks, killing the console, and driving at a wall each stop it, the last by the firmware rule in
  the twin. Automated tests assert the same on the serial line.

### Phase 3: record, history, playback

- Activity-gated recording with pre-roll; recording state on the safety bar.
- History on live data and on a file, per the outcome of S1.
- Playback (b) and (c) against the rover twin.
- *Check:* a driven session reopens in History; replaying it into the twin reproduces the path; the
  comparison report runs. Leaving the console idle for 3 min stops recording; the next command resumes
  it with the pre-roll.

### Phase 4: rover on hardware

Work in `rover-cam` (§7). *Check:* wheels off the ground first, then the floor, driven from the same
console with no code difference from Phase 2 except the serial device; camera video correlates with
telemetry in History; taking the Pi off Wi-Fi stops the wheels within the firmware timeout.

### Phase 5: biped

Work in `robot` (§6). *Check:* the console drives `sil_twin` through the biped adapter with the biped's
existing wire invariants passing (observer sends only stops, release or focus loss stops on the next
frame, quit disarms, HOME held 8 frames); commands, beacons and 50 Hz flight records land in one
session. Then hardware, filmed. Two windows drive both robots at once, one by keyboard, one by pad.

### Phase 6: agent control

- MCP server: list robots, read state, get a camera frame, send intent for a bounded time, stop, query
  a session. Works with no console running. Tool calls are logged on the bus.
- *Check:* an agent drives the rover twin to a described target, once with a hosted model and once with
  a local one; the session shows each tool call beside the telemetry; taking control from a console
  pre-empts it within one command period.

### Phase 7: lab-server functions

- Logger as a service; external cameras (`camd`, `cam_relay`) started and stopped with the session;
  simulators launchable from the console; tag-relative poses of each robot on the bus; the lab's sessions
  listed and opened from a console on another machine.
- *Check:* one session holds both robots, the rover's camera and two bench cameras on one timeline.

### Phase 8: retire what it replaces

`bimo_gui`, console v2, the console JSONL recorder, the `--watch` and `--forward` relays, the standalone
flight collector, and the rover's SSH CLI, each only after its replacement has been used on hardware.

## 6. Changes to the biped project (`robot`)

1. **Console v2 is not the base.** PR #206 stays as the biped's own console until the shared one drives
   the biped (Phase 5), then both it and `bimo_gui` retire. What transfers: its gamepad and keymap
   handling, the safety-bar design, the wire-level test approach, and `libbimo_console`'s rules.
2. **Biped adapter.** Owns the link (UDP 4210/4211 now; the same framing over UART0 once on the Pi),
   ingests flight records (4220) in place of `flight_collector.py`, carries the Wi-Fi CLI as the `cli`
   topic, and maps `Home` to the link's existing HOME flag (the biped's home pose). It becomes the beacon's single recipient, which removes the reason for the three ad-hoc
   relays. It is `bipedd`, in C++ on this repo's `core/` and `schemas/` like `roverd`, speaking the link
   with the firmware's own codec (`firmware/components/linkproto`), in the biped's repo (`pi/bipedd`),
   run on the biped's Pi; arming is its held `arm` channel (docs/interfaces.md §5a).
3. **The Pi (#87, #109).** It is to be connected soon. The adapter on the Pi over UART0, which the
   firmware already demuxes, answers #87's open Pi↔ESP32 link question without a new protocol, and the
   beacon's power block gives the Pi battery state (#109). Fitting the Pi is a prerequisite of the
   hardware half of Phase 5, not of the twin half.
4. **No firmware or wire change.** Noted for later: all eight command flag bits are used, the beacon
   carries no robot id (the adapter supplies it), and commands carry no timestamp (the adapter stamps).
5. **Robot description** committed, generated from CAD: 17 joints with limits, the command envelope of
   the deployed policy, state names, and the name of the plant its build generates.
6. **Scripted motion.** Hardware walking today is host-planned tracks over the Wi-Fi CLI (#297), outside
   the link protocol and the twin. The `cli` topic makes those sessions visible and logged; a track
   command on the bus waits for #297's firmware track player.
7. **Twin gaps.** `sil_twin` lacks the CLI/track path, the flail, battery and rail guards, the takeover
   ramp and the home slew, and emits flight records only on v2. Close the ones the console exercises,
   flight records first.
8. **Recording.** Importers make existing `hw_sessions` open in History. `.frec` stays the raw record
   until a full bench session has been run on the new logger.
9. **Cameras.** `camd.py` and `cam_record.sh` already write video plus frame times; they gain
   start/stop from the session and an entry in its manifest. Sony and GoPro are recorded with their
   timing error stated.
10. **Agent scripts** (`arm_script.py`, `osc_probe.py`, `replay_session.py`, `tools/estop.py`) keep
    working directly against the robot and move to the bus one at a time. The repo's rule that
    agent-driven servo motion is filmed stays that repo's rule: the bus reports recording state so an
    agent can check it, and does not enforce it.
11. **Gates and docs.** The link tests stay and keep pinning the wire; add a gate running the shared
    console against `link_twin`. Update AGENTS.md and the console docs; one GitHub issue per item.

## 7. Changes to the rover project (`rover-cam`)

The rover has not run on hardware yet and the SSH CLI is not a constraint, so it is bus-native from the
start. It is also the first robot the console drives.

1. **Firmware (`rover.ino`), still a single-loop Arduino sketch.** Keep every limit (PWM cap, 80 cm
   stand-off, low-pack refusal). Change motion from a timed move to a streamed velocity command that
   must be refreshed, with a timeout of a few hundred ms and the 2 s cap as backstop. Add a periodic
   state line (`millis()`, pack mV, range, commanded PWM, pan angle, limit flags, measured loop time), a
   hello line (version, limits) and a checksum per line. Read the ultrasonic echo without blocking
   (`pulseIn` holds the loop up to 25 ms today). Keep `S`.
2. **`roverd` on the Pi, in C++, replaces `rover`.** A service that owns the serial port and the camera
   and is the rover's adapter: holds the control lease, publishes info, state, health and events, relays
   intent and stop, maps the firmware's `millis()` onto the Pi's clock.
3. **Camera.** A live MJPEG stream (`rovercam`) for the console's camera pane, each frame stamped with its
   capture time on the Pi's clock; the session records that stream beside the logger at those times
   (docs/recording.md, Real robots' cameras). Recording on the Pi would survive Wi-Fi gaps but gains
   nothing on the clock; the stream is the simpler path.
4. **Rover twin** (Phase 2): MuJoCo model, the firmware's serial protocol and limits, rendered mast
   camera. The limits are the same C++ source the sketch compiles, so the twin cannot drift from it.
5. **Robot description** committed: two wheels, pan servo, range sensor, camera, limits, model. The
   chassis is a kit with no CAD; the model is built from measured dimensions.
6. **Clock and provisioning.** `make deploy` installs `roverd` and its service on the Pi (`rover.local`)
   and points its systemd-timesyncd at the lab server.
7. **Hardware switch.** The main switch is the rover's hardware off, which meets the SHOULD.
8. **Later, unchanged from its design:** wheel encoders on D2/D3 publish odometry; tag follow runs on the
   Pi and publishes its target; a lidar arrives as another publisher.
9. **Docs.** `docs/design.md` and the README updated to the service design; build-order steps 6 and 7
   become "roverd and the console" and "an agent through the MCP server".

## 8. Order

```
Phase 0 (S1–S3)
   └─ Phase 1 (core)
        └─ Phase 2 (drive the rover twin)
             ├─ Phase 3 (record, history, playback)
             ├─ Phase 4 (rover hardware) ── needs the rover's build-order steps 1–5
             └─ Phase 5 (biped) ── hardware half needs the Pi fitted
                  ├─ Phase 6 (agent)
                  └─ Phase 7 (lab server) ── Phase 8 (retire)
```

S1 needs only existing recordings. Phases 3, 4 and 5 can overlap.

## 9. Planned restructure: `robo-core`

Decided in outline (Tom, 2026-11-28); to be done at a time when nothing else is in flight in any of
the three repos, as one change.

**Why.** A robot's code must not depend on the console's repo: the console and lab backend are a
separate concern. Today the rover's adapter builds against two things that live here (the message
schemas and the control core), and the biped's adapter would do the same. Shared perception and sensor
processing (mostly optimized C++ on libraries such as OpenCV), used by the robots and by the lab
machine, needs a home as well.

**Layout.**

| Repo | Holds | Depends on |
|---|---|---|
| `robo-core` (new) | the bus contract (`schemas/`, the control lease and bus helpers in `core/`); shared C++ perception and sensor processing | nothing of ours |
| each robot repo | firmware, adapter, simulated twin, description | `robo-core` |
| `robo-control` | console, logger, lab-side tools, agent interface | `robo-core`; robots only through their descriptions |

**How it is consumed.** A git submodule in each robot repo and in this one, so every build is against a
pinned commit and a fresh clone is complete. `make generated` checks the submodule out, including in a
worktree.

**Rules that go with pinning.** The schemas are a wire contract, and two repos can pin different
commits. Schema changes are additive only (new fields; none renumbered or repurposed). Each adapter
reports the `robo-core` commit it was built with in `Info`, and the console warns when it differs from
its own.

**Order of work.**

1. A quiet moment: no open branches or running sessions in the three repos; the nightly pipeline held.
2. Create `robo-core`; move `schemas/` and `core/` into it with their history and tests; give it the
   standard make targets and gates.
3. Add the submodule to the rover and to this repo; point the rover's adapter build and this repo's
   build at it; remove `schemas/` and `core/` here.
4. All gates in all three repos; then merge the three together.
5. The biped adapter (§6) is built after this, on `robo-core` only. When the console drives the biped,
   the biped's own GUI console and its fetched GUI library go away.

## 10. Decisions

Decided (Tom, 2026-11-26 and -27):

- Zenoh, not Redis.
- The rover stays a single-loop Arduino sketch; the RTOS requirement is reworded.
- `roverd` is C++.
- Console v2 seemed very buggy; the console is tested first by driving the rover twin with the
  controller.
- The biped's Pi will be connected soon.
- Server and console are functions, not machines; the console need not be present.
- No enforced recording checks; tell the operator when recording is unavailable.
- Recording stops after about 3 min of inactivity.
- Human pre-emption is enough for agent control; robots SHOULD have a hardware off switch.
- Agent control must allow local models.
- Network membership is sufficient access control for now.
- Robot descriptions come from CAD, live in git, and are set up once; schemas reference git.
- Video need not be on the bus.
- All three kinds of playback are wanted.
- The History view serves live data and files alike.
- Recorded data stays out of git except documentation examples.
- A local repo now; GitHub later.
- The console is Python. Every unhandled exception is logged, and new stack traces are filed as GitHub
  issues.
- The console always launches from the main checkout.
- History in a separate Rerun window is fine, especially at first.
- The console expects robot codebases in adjacent directories; `make console ROBOT=<id>` triggers a dependent
  build when needed.
- The biped's firmware command line is relayed through the console for now (biped only, Phase 5,
  holder of control only, logged in the session; calibration and register writes stay in the biped's
  own tools). It is a stopgap: the intended end state is structured commands on the bus for what the
  relay carries today, starting with tracks once the firmware has a track player (#297).

No questions are open.

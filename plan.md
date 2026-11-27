# robo-control: plan

*2026-11-26. How to meet [requirements.md](requirements.md), with the additions proposed in
[requirements-review.md](requirements-review.md). Based on the biped repo at 014e1385 and
`origin/console/v2` b42e0795, and the rover repo at bc807a5.*

## 1. Build or adopt

| Need                                      | Decision                                                          | Why                                                                                                                                                                                                                               | Main risk                                                                                                                                |
| ----------------------------------------- | ----------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------- |
| Pub/sub bus                               | **Adopt Zenoh**                                                   | Homebrew install on the Mac, apt on Linux/Pi; Python, C, C++ bindings; peer-to-peer or routed; a C client that lists ESP-IDF over UDP/Wi-Fi if a firmware ever joins                                                              | Behaviour over the lab Wi-Fi at 20–50 Hz is unmeasured (spike S2)                                                                        |
| Log container                             | **Adopt MCAP**                                                    | MIT; no ROS needed; stores any serialisation with its schema; per-frame-timestamped video (`foxglove.CompressedVideo`); each message keeps both a source and a receipt time                                                       | H.264 must be Annex B with no B-frames                                                                                                   |
| Message schemas                           | **Protobuf**, using Foxglove's published schemas where one exists | Rerun and Lichtblick decode them without custom code; unknown Protobuf messages are still plottable by reflection                                                                                                                 | None found                                                                                                                               |
| History view                              | **Adopt Rerun**, pinned, as the first implementation              | Native viewer; time series, message table, video, 3-D; reads MCAP; imports MuJoCo models (0.44, 2026-11-25); layouts scriptable from Python                                                                                       | Breaking releases every few weeks; it is a second window (question Q2); native video playback had problems in 0.24 and was not rechecked |
| Teleop, live state, safety bar, authority | **Build**, starting from the biped's console v2 (PyQt6)           | No tool surveyed can command a robot with a dead-man; v2 already has the safety bar, roles, gamepad and 3-D view, with tests                                                                                                      | v2 is an unmerged draft (robot PR #206) awaiting a hardware session                                                                      |
| Agent interface                           | **Build** a small MCP server over the bus                         | Every existing robot MCP server wraps ROS                                                                                                                                                                                         | —                                                                                                                                        |
| Framework                                 | **Not ROS 2, not ArduPilot/MAVLink, not LeRobot**                 | ROS 2: macOS is Tier 3 (source build) and micro-ROS for ESP-IDF says "not ready for production use". MAVLink: no biped support. LeRobot: assumes the host drives the servo bus at ~30 Hz, and derives timestamps from frame index | Revisit ROS 2 only if the rover reaches lidar SLAM (its design's stage 4); a Zenoh↔ROS 2 bridge exists for that day                      |

Not evaluated: Redis, MQTT. Zenoh was chosen on verified properties, not on a comparison with them.

## 2. Architecture

```
 laptop (macOS)                 lab server (Linux)              robot
 ┌──────────────────┐           ┌───────────────────┐
 │ console window   │           │ logger → MCAP     │
 │  (one per robot) │           │ external cameras  │
 │ agent MCP server │           │ simulators        │
 └────────┬─────────┘           └─────────┬─────────┘
          │            Zenoh bus          │
 ─────────┴───────────────┬───────────────┴──────────────────────
                          │
                   ┌──────┴──────┐   firmware's own protocol   ┌──────────┐
                   │   adapter   │ ◄─────────────────────────► │ firmware │
                   └─────────────┘   (UDP / serial)            │ or twin  │
                                                               └──────────┘
```

**The adapter is the one new idea.** One per robot. It speaks the firmware's existing protocol on one
side and the bus on the other, and it is the only thing that does. Consequences:

- Firmware protocols do not change to adopt the bus. The biped's byte-pinned link protocol and the
  rover's serial line stay as they are.
- The simulator replaces the firmware below the adapter. The biped's `sil_twin` already answers on the
  link protocol's ports, so it works unchanged. The rover needs a twin (§6).
- Where the adapter runs is a deployment choice: on the rover's Pi; for the biped, beside the console on
  the laptop today and on its Pi when that exists.
- The adapter never originates motion. It relays each command frame it receives, one for one, and stops
  when they stop, so the firmware's own watchdog remains the dead-man. For the biped on the laptop the
  adapter runs in the console's process and sends frames straight to the robot as v2 does now, publishing
  a copy to the bus, so the command path gains no hop.

**Topics** (per robot, `robot/<id>/…`):

| Topic           | Direction                  | Content                                                                                                                     |
| --------------- | -------------------------- | --------------------------------------------------------------------------------------------------------------------------- |
| `descriptor`    | adapter → all, retained    | Joints, actuators, sensors, cameras, command channels and ranges, model file, state names, firmware version, calibration id |
| `state/…`       | adapter → all              | Joint state (measured and goal), IMU, power, link/arm state, health; source-stamped                                         |
| `event`         | adapter → all, reliable    | Arm/home edges, guard trips, faults, firmware CLI text                                                                      |
| `cmd/intent`    | controller → adapter       | The robot's high-level command (biped: vx, vy, wz, crouch…; rover: v, ω, pan) with sequence number                          |
| `cmd/stop`      | anyone → adapter           | Stop; never needs control                                                                                                   |
| `control`       | adapter → all              | Who holds control, their role (human, agent), since when                                                                    |
| `camera/<name>` | camera → all, low priority | H.264 frames with capture timestamps                                                                                        |
| `cli`           | controller ↔ adapter       | Firmware text CLI passthrough, logged                                                                                       |

External cameras publish under `lab/camera/<name>`. Sessions are announced on `session`.

**Authority.** One commander per robot, held as a lease on `control` that expires without renewal. A
human console takes control from an agent at any time; an agent gets control only when a human enables
it in that robot's window. Stop is honoured from anyone. Limits stay in firmware.

**Time.** chrony (or SNTP on the ESP32) on every participant, sync state published. Every message has a
source time; the logger adds receipt time. The rover's ATmega has no clock, so its readings are stamped
by the Pi at receipt and marked as such.

TW: What is the battery on the AlaMode for then? I thought it had an RTC, perhaps via SPI?

**Logging.** A logger subscribes to everything and writes one session directory: MCAP for messages and
video, plus a manifest (label, notes, robots, firmware commits, clock states). It runs on the lab server
normally and on the laptop when the server is absent.

**Languages.** Python for the console, adapters, logger and agent server (PyQt6, pyqtgraph, zenoh-python,
mcap). Each robot's safety-critical console rules stay in that robot's compiled core where one exists
(the biped's `libbimo_console`, loaded by ctypes).

## 3. Repository layout

```
robo-control/
  requirements.md  plan.md  AGENTS.md
  schemas/         Protobuf messages
  robo/bus/        Zenoh wrapper: topics, lease, clocks
  robo/logger/     MCAP writer, session manifest, importers
  robo/console/    window shell, safety bar, tabs, gamepad, keymap
  robo/agent/      MCP server
  robo/sim/        twin harness (spawn, supervise)
  tests/
```

Robot-specific code lives in the robot's repo as a plugin package that robo-control loads by name
(`robo_biped` in `robot`, `robo_rover` in `rover-cam`): the adapter, the descriptor, the pre-arm checks
and any robot-specific tab. robo-control imports nothing from a robot repo by path; each robot repo
depends on robo-control's `schemas` and `bus` at a pinned commit.

## 4. Phases

Each phase ends with something that runs and a check that proves it. Phases 2 and 3 are independent of
each other and can run in parallel.

### Phase 0: decisions and three spikes

- Answer the questions in §8; fold the accepted review items into `requirements.md`.
- `git init`, GitHub repo, `AGENTS.md` (native windows only, gates, recordings out of git).
- **S1, history on real data.** Convert one existing biped session (a `.frec`, its console JSONL and
  its mp4 + `.pts`) to MCAP and open it in Rerun with the biped's MuJoCo model. *Check:* scrubbing the
  timeline moves the plots, the model's pose and the video together; write down what Rerun cannot do
  from the History tab's list. This decides Q2 before any console work.
- **S2, bus on the real network.** Zenoh between laptop, lab server and the rover's Pi: 20 Hz commands
  and 50 Hz state for 30 min over Wi-Fi. *Check:* measured latency distribution and loss, written down;
  a go/no-go against the teleop latency budget.
- **S3, clocks.** Measure the offset between laptop, lab server, Pi and ESP32 (`t_us`). *Check:* a
  number for each, and a way for the Mac to report its sync state (it reports "unknown" today).

### Phase 1: core

- `schemas`: descriptor, joint state, IMU, power, health, event, intent, stop, control lease, session.
- `robo/bus`: topic naming, the control lease, source stamping, sync-state publication.
- `robo/logger`: bus → MCAP session directory with manifest; importers for `.frec`, console JSONL and
  mp4+pts.
- *Check:* a scripted fake robot publishes for 10 min; the session opens in Rerun; a test replays the
  MCAP and gets every message back in order with both timestamps. Tests run in a pre-push gate.

### Phase 2: biped on the bus

Work is in the `robot` repo (§5). *Check:* with `sil_twin` as the robot, the generalised console drives
it; the logger records commands, beacons and 50 Hz flight records into one MCAP; the biped's existing
end-to-end invariants (observer sends only stops, release or focus loss stops on the next frame, quit
disarms, HOME held 8 frames) pass on the wire. Then the same on hardware, in a filmed session.

### Phase 3: rover on the bus

Work is in the `rover-cam` repo (§6). *Check:* with the rover twin, then with wheels off the ground, the
console drives it; the camera stream appears in the console and in the MCAP with per-frame capture
times; killing the console, or taking the Pi off Wi-Fi, stops the wheels within the firmware timeout.

### Phase 4: the console proper

- Window shell from console v2 made robot-agnostic: safety bar, roles and take-control, Current-state
  tab drawn from the descriptor (3-D model with measured pose and commanded ghost; actuator table;
  battery and health), perception pane (camera with whatever labels are published).
- One window per robot, each a separate process; explicit gamepad binding per window with a held
  dead-man; keyboard follows focus and focus loss stops.
- History: live and from a file. First implementation launches the pinned Rerun viewer with a blueprint
  generated from the descriptor; if S1 shows it falls short, build the tab in pyqtgraph on the same MCAP
  reader.
- Optional external-camera window.
- *Check:* both robots driven at once from one laptop, one by keyboard and one by pad; a recorded
  session of each opens in History; window tests assert frames on the wire, not widget state.

### Phase 5: agent control

- MCP server over the bus. Tools: list robots, read state, get a camera frame, send intent for a bounded
  time, stop, query a recorded session. No tool can arm or take control by itself.
- Console: an "agent control" enable per robot; recording forced on while an agent holds control; the
  agent's tool calls logged on the bus.
- *Check:* an agent drives the rover twin to a described target and the session shows every tool call
  beside the telemetry; taking control from the console pre-empts it within one command period.

### Phase 6: lab server

- Logger as a service; external cameras (`camd`, `cam_relay`) publishing to the bus with their capture
  stamps; simulators launchable on the server from the console.
- Tag-relative poses of each robot from the external and rover cameras on the bus (the rover's stage 2).
- *Check:* one session holds both robots, the rover's camera and two bench cameras on one timeline.

### Phase 7: retire what it replaces

`bimo_gui`, the console JSONL recorder, the `--watch` and `--forward` relays, the standalone flight
collector, and the rover's SSH CLI, each only after its replacement has been used in a hardware session.

## 5. Changes to the biped project (`robot`)

1. **Settle console v2 first** (PR #206, issue #186). It is the starting code for the shared console and
   has been waiting for a try on hardware. Either merge it and then extract, or extract from the branch.
   Recommended: try it, merge it, then move the generic parts; otherwise two consoles diverge.
2. **Split v2 along the generic line.** To robo-control: window shell, safety bar, roles and adopt,
   gamepad and keymap, MJPEG reader, history buffers, sim child supervision, the pad latency tool. Stays
   as the `robo_biped` plugin: `libbimo_console` and its C API, `link/protocol.py`, the generated command
   envelope, the Checks tab's first-policy-stand list, `pose3d`/`view3d`'s plant handling, the Bench tab.
3. **Write the biped adapter** (`robo_biped/adapter.py`): owns the link sockets (4210/4211), ingests
   flight records (4220) in place of `flight_collector.py`, carries the Wi-Fi CLI (4213) as the `cli`
   topic, publishes the descriptor from the plant and the deployed policy's config. It becomes the
   beacon's single recipient, which removes the reason for the three ad-hoc relays.
4. **No firmware or wire change in this plan.** Noted for later, not needed now: all eight command flag
   bits are used, the beacon carries no robot id (the adapter supplies it), and commands carry no
   timestamp (the adapter stamps them).
5. **Scripted motion over the bus.** Hardware walking today is host-planned tracks over the Wi-Fi CLI
   (#297), outside the link protocol and outside the twin. The `cli` topic makes those sessions visible
   and logged; a proper track command on the bus waits for #297's firmware track player.
6. **Twin gaps become visible.** `sil_twin` does not model the CLI/track path, the flail, battery and
   rail guards, the takeover ramp or the home slew, and emits flight records only on v2. List these
   against the "simulator can function as the firmware" requirement and close the ones the console
   exercises (flight records first).
7. **Recording.** Importers make existing `hw_sessions` open in History. `.frec` stays the raw record
   until MCAP sessions have been used for a full bench session; `tools/flight_reader.py align` is
   replaced by the shared timeline.
8. **Cameras.** `tools/cam_record.sh`, `camd.py` and `cam_relay.py` gain a bus publisher (phase 6); the
   Sony and GoPro paths are recorded with their timing error stated. `tools/vision` tag tracking
   publishes poses.
9. **The Pi and head (#87, #109).** When the Pi is fitted the adapter moves onto it and speaks the same
   link framing over UART0, which the firmware already demuxes. That answers #87's open Pi↔ESP32 link
   question without a new protocol, and battery state reaches the Pi (#109) as the beacon's power block.
10. **Agent scripts.** `arm_script.py`, `osc_probe.py`, `replay_session.py` and `tools/estop.py` keep
    working against the robot directly during the transition; they move to the bus one at a time, each
    keeping its HOME/disarm ending.
11. **Gates and docs.** The link and console tests stay in `robot` and keep pinning the wire. Add a
    gate that runs the shared console against `link_twin` with the plugin. Update AGENTS.md, the
    console docs and `docs/control-channel.md` to the new state; one GitHub issue per item above.

## 6. Changes to the rover project (`rover-cam`)

The rover has not run on hardware yet and the SSH CLI is not a constraint, so it becomes bus-native
from the start.

1. **Firmware (`rover.ino`).** Keep every limit where it is (PWM cap, 80 cm stand-off, low-pack refusal).
   Change the motion command from a timed move to a streamed one: a velocity command that must be
   refreshed, with a firmware timeout of a few hundred ms and the existing 2 s cap as the backstop. Add
   a periodic state line (pack mV, range, commanded PWM, pan angle, limit flags, loop time), a hello
   line (version, limits), and a checksum per line. Keep `S`.
2. **`roverd` on the Pi replaces `rover`.** A service that owns the serial port and the camera, and is
   the rover's adapter: publishes descriptor, state, health and events; relays `cmd/intent` and
   `cmd/stop`; stamps the ATmega's readings at receipt. Recommended in Python (picamera2 exposes the
   sensor capture timestamp; same schema package as the console). The design chose C++ for the Pi two
   days earlier for the sake of a later SLAM stack; that is question Q5.
3. **Camera.** H.264 from the Pi camera with per-frame capture time, published at low priority; local
   recording on the Pi so a fall is captured at full rate even if Wi-Fi drops (the design's `rover
   record`, done as part of the stream).
4. **Rover twin.** A small simulator that speaks the firmware's serial lines over a pty, so `roverd`
   runs unchanged against it: differential-drive kinematics, the range sensor against a wall, pack
   voltage. A MuJoCo model with a rendered camera can follow.
5. **Descriptor and model.** Two wheels, pan servo, range sensor, camera, limits; a simple model for the
   console's schematic.
6. **Clock.** chrony on the Pi against the lab server.
7. **No RTOS (decided 2026-11-26).** The sketch stays a single loop; the requirement's wording changes
   to bounded, measured loops (review item 2). Two small firmware changes follow: publish the measured
   loop time, and read the ultrasonic echo without blocking (`pulseIn` holds the loop up to 25 ms
   today). The ATmega has no clock, so the Pi stamps its readings (review item 11).
8. **Later, unchanged from its design:** wheel encoders on D2/D3 publish odometry; tag follow runs on the
   Pi and publishes its target; a lidar would arrive as another publisher.
9. **Docs.** `docs/design.md` and the README updated to the service design; build order steps 6 and 7
   become "roverd and the console" and "agent through the MCP server".

## 7. Order and dependencies

```
Phase 0 (decisions, S1–S3)
   └─ Phase 1 (core)
        ├─ Phase 2 (biped)  ── needs console v2 settled
        ├─ Phase 3 (rover)  ── needs the rover's build order steps 1–5 done on hardware
        └─ Phase 4 (console) ── needs 2 or 3
             ├─ Phase 5 (agent)
             └─ Phase 6 (lab server)
                  └─ Phase 7 (retire)
```

S1 needs nothing but existing recordings and can start immediately.

## 8. Questions

- **Q1. Console v2 as the base.** Have you tried it (`make qtconsole`)? Is generalising it, rather than
  starting a new console, what you want?
  TW: I tried briefly but it seemed very buggy. Whatever we do we should test the console by setting up so I can drive the rover via the controller in the simulator.
- **Q2. History in a second window.** Rerun would be a separate viewer window launched from the console.
  The biped repo's rule is one window per tool. Acceptable for History, or must it be a tab (then it is
  built in pyqtgraph, more work, fewer features at first)?
- **Q3. Lab server required?** Must a laptop-and-robot session work, and record, with the server off? TW: Don't enforce extra checks, but give feedback to operator if recording isn't available.
- **Q4. Low-level work.** Is passing the firmware CLI through (logged) enough for v1, with calibration
  and servo-register writes staying in each robot's tools?
- **Q5. Rover's Pi code:** Python for `roverd`, or keep C++ as settled on 2026-11-22? TW: C++
- **Q6. The RTOS rule and the aLaMode.** *Answered 2026-11-26:* stay with the Arduino sketch; reword
  the requirement (review item 2).
- **Q7. Agent autonomy.** While an agent drives, must a human hold a dead-man, or is "enabled in the
  console, recording on, human can pre-empt" enough? Does that differ between rover and biped? Human can pre-empt is enough. Robots SHOULD have a hardware off (or estop) switch.
- **Q8. "Playback in simulation":** which of the three meanings in review item 20 are required? TW: all
- **Q9. Redis:** was it a suggestion or a preference? TW: suggestion. Your recommendation of Zenoh is fine.
- **Q10. Repo:** create `tomwhipple/robo-control` on GitHub now, public or private? TW: Just create the repo locally. We'll deal with GH later.

# Requirements review

*2026-11-26. Review of [requirements.md](requirements.md) against the two robots as they are today
(biped: `robot` repo at 014e1385 and `origin/console/v2`; rover: `rover-cam` at bc807a5) and a survey of
open-source tools. The plan that follows from it is [plan.md](plan.md).*

*Status 2026-11-27: Tom's responses are inline as "TW:". They are folded into
[requirements.md](requirements.md) and recorded in [plan.md](plan.md) §10; this file is kept as the
record of the review.*

Each item says what is missing or in conflict, why it matters for these robots, and a suggested wording
or decision. Items marked **(better way)** propose changing something the document assumes.

## 1. Conflicts between the requirements and the robots as built

1. **"Each robot has an onboard Pi."** The rover has one. The biped does not: its Pi 4B and head camera
   are planned, not fitted, and the Pi↔ESP32 link is undecided (robot #87). Today the biped is an ESP32
   on Wi-Fi and nothing else.
   *Suggest:* the per-robot bus endpoint (the "adapter", plan §2) MUST be able to run off the robot
   (laptop or lab server) for a robot with no onboard computer, and move onboard later without the rest
   of the system noticing.
   
   TW: We'll connect the Pi soon. 

2. **"Firmware loops MUST use RTOS hard deadlines."** The rover's controller is an ATmega328P (aLaMode)
   running an Arduino sketch: no RTOS. The biped's ESP32 runs FreeRTOS with a 50 Hz `esp_timer` control
   task and reports its own lateness (`loop_late_pct`), which is deadline monitoring, not a hard
   guarantee.
   *Suggest:* "Reflex loops MUST run on the robot's own microcontroller with a bounded loop time, MUST
   NOT depend on the bus or any off-board process, and MUST measure and publish deadline misses. An RTOS
   is REQUIRED where more than one periodic loop shares a processor." That admits the rover's
   single-loop sketch and keeps the intent.
   **Decided 2026-11-26:** the rover stays a single-loop Arduino sketch. FreeRTOS can run on the
   ATmega328P, but at this size (2 KB RAM, one loop) it adds cost without enforcing any deadline;
   problems are dealt with if they arise. The rover gains a loop-time measurement in its state line
   and a non-blocking ultrasonic read (`pulseIn` blocks up to 25 ms today, `rover.ino:30`).

3. **"Firmware exposes high-level commands" only.** The biped has three command levels in use today, and
   only the first is high level: velocity intent to the on-board policy (the link protocol); scripted
   poses and keyframe tracks over the Wi-Fi CLI, which is how it currently walks on hardware
   (robot #297); and bench work (calibration, servo registers, homing). A console that carries only
   "move forward" cannot replace the tools used daily.
   *Suggest:* name the levels (intent / scripted motion / maintenance) and say which the console must
   cover. My recommendation: v1 covers intent and passes the firmware's text CLI through as a logged
   channel; maintenance writes stay in each robot's own tools.

4. **"Firmware publishes sensor events."** Neither firmware should speak the pub/sub protocol itself
   **(better way)**. The biped's link protocol is byte-pinned by golden vectors and guarded by tests,
   and the ATmega cannot host a bus client. Put a bus adapter beside each firmware instead; the
   firmware keeps its own wire protocol and its own safety rules. The simulator then stands in below
   the adapter, speaking the firmware's protocol, which is exactly how `sil_twin` already works.

5. **"In memory pub/sub (perhaps Redis)."** **(better way)** Redis was not part of the tool survey, so
   this is a comparison of one verified option against an unevaluated one: Zenoh installs on the Mac by
   Homebrew, has Python/C/C++ bindings, works peer-to-peer or through a router, and has a C client
   (zenoh-pico) that lists ESP-IDF over UDP/Wi-Fi if a firmware ever does join the bus. Redis pub/sub
   needs a central server and has no path onto a microcontroller. If Redis is wanted for another reason
   (familiarity, an existing instance), say so and it gets a spike alongside Zenoh.

## 2. Missing: safety and command authority

The document has no safety section. Every rule below already exists in one robot and would be lost or
duplicated without a requirement.

6. **Stop and dead-man.** The biped's rules: the 20 Hz command stream is the heartbeat (250 ms to
   stand, 5 s to relax); a released key is a zero command on the next frame; losing window focus
   releases everything; an out-of-band STOP is accepted from any console in any role. The rover's:
   every move ends by itself within 2 s.
   *Suggest:* "A robot MUST stop safely when commands stop arriving, with the timeout enforced in
   firmware. No bus component may generate or sustain a command stream on a controller's behalf. STOP
   MUST be accepted from any participant at any time, and MUST NOT depend on holding control."

7. **Who is in command.** With a human console, an agent, a second console and scripts all able to
   publish commands, the bus needs one commander per robot, observer and driver roles, and an explicit
   hand-over (console v2 already has TAKE CONTROL / adopt).
   *Suggest:* "At most one controller commands a robot at a time. Control is taken explicitly and its
   holder is published. A human always pre-empts an agent."

8. **Limits live in firmware.** Both robots already do this (the biped's envelope clamp and guards; the
   rover's PWM cap, stand-off and low-pack refusal). Make it a rule so the bus can never be a way
   around them.

9. **Agent control needs its own rules.** "AI agent control at a high level" does not say what the
   agent may do unattended. The biped repo's rule is that any agent-driven servo motion is filmed, and
   dynamic tests need a human "go" per attempt.
   *Suggest:* an agent commands only while a human has enabled agent control for that robot in the
   console; recording (telemetry and every camera) starts automatically and cannot be turned off while
   an agent holds control; the agent's requests and tool calls are logged on the bus like any other
   command. Also state the privacy fact from the rover design: any frame the agent looks at leaves the
   network. TW: Allow for local models running on the server/desktop/laptop.

10. **Access control.** Anything on the LAN (or Tailscale) that can reach the bus can command a robot.
    The biped's Wi-Fi CLI already authenticates (HMAC sessions). State whether the bus needs
    authentication or whether network membership is enough. 
    TW: Network membership is sufficent for now.

## 3. Missing: time

11. **Clock synchronisation.** "Each message MUST have a timestamp" needs a clock to mean something
    across machines. Today everything is joined by NTP UTC: the ESP32 by SNTP (`t_us`, 0 if unsynced),
    the lab server by chrony, and the Mac reports its clock state as unknown. The ATmega has no clock;
    its readings can only be stamped by the Pi on receipt.
    *Suggest:* "Every participant MUST synchronise to one time source and publish its sync state. Each
    message carries the time at the source (when the measurement was taken) and the logger adds the
    time of receipt. A message from an unsynchronised source is recorded and marked." State a target
    (for example: sources within 5 ms of each other on the lab network) so it can be tested. TW: Check ansible config for NTP... should be provided by the router or server.
    *Checked 2026-11-27:* the ansible repo's `router-ntp.yml` makes the router the LAN's NTP server and
    advertises it over DHCP. The lab server's chrony follows public pools instead, and nothing there
    configures the server or the Pi. Whether the router play has been applied was not confirmed.
    Correction to the above: the ATmega does have a clock of sorts (`millis()`), and the aLaMode has
    a DS3234 RTC; see plan.md §2, Time.

12. **Video timestamps: SHOULD is too weak for the stated use.** Showing a bus event beside the nearest
    frame needs a capture time per frame. The bench webcams have it (per-frame `.pts`, kernel stamps);
    the Sony live view is stamped at read (tens of ms late, unmeasured) and the GoPro not at all.
    *Suggest:* "Each frame MUST carry a capture timestamp from the same clock as telemetry. A camera
    that cannot provide one is recorded with its timing error class stated."

13. **Simulation time.** A simulator can run faster or slower than real time. Say whether simulated
    sessions are logged in sim time, wall time or both (recommend both).

## 4. Missing: identity, schema and description of a robot

14. **Robot identity and namespacing.** Two robots on one bus need names in every topic, and the
    biped's telemetry carries no robot id. Include how a console finds the robots present.

15. **A machine-readable robot description.** A console that draws "a robot schematic with servo
    angles" for both a 17-joint biped and a two-wheel rover needs each robot to describe itself: joints
    and actuators with limits, sensors, cameras, command channels and their ranges (the biped's
    generated command envelope), a kinematic model for the 3-D view (MJCF), and its state machine's
    states. Without this the console is two consoles in one binary.
    TW: robot schematics should be derived from CAD and present in git. This is a one-time configuration.

16. **Message schemas and versions.** State a schema language, units, and what happens when a robot and
    a console disagree on version. Logs must carry their schemas so a recording stays readable after
    the messages change. Current schema should reference git. 

17. **Rates, latency and loss.** No numbers are given. The existing ones: commands at 20 Hz, biped
    beacon 10 Hz, flight records 50 Hz, IMU 250 Hz internally. State a teleop latency budget, which
    streams may drop messages (commands: latest wins) and which may not (events, faults), and what the
    robot buffers when the link drops (the biped's flight recorder counts drops but does not resend).

## 5. Missing: recording and playback detail

18. **What a session is.** Start and stop, a label, free-text notes, and metadata that makes a recording
    interpretable later: firmware version and git commit, calibration, the policy run, the robot
    description, clock states. The biped's `HELLO` record already carries some of this. 
    TW: Sessions should end after 3 min (?) of inactivity... (or just stop recording? we want to avoid filling up the server disk with idle commands and video)

19. **Where logging runs.** The document puts all logging on the lab server. Then a laptop-and-robot
    session away from the server records nothing.
    *Suggest:* the logger is a component that can run on any machine; the lab server is its normal
    home; a session is recordable with only the laptop present.
    TW: "server" and "command console" are functions, not hardware. They can run on the same machine or separate. However, we should not require the command console to be present, e.g. if an agent is driving.

20. **"Playback in simulation" has three meanings.** (a) Show the recorded motion on the robot model at
    the selected time (kinematic playback). (b) Re-send the recorded commands to the simulator and
    watch what the simulated robot does. (c) Compare (b) against the recording to judge the simulator
    (robot #259). The History tab needs (a); the biped's `replay_session.py` does (b) for commands
    only; (c) is the valuable one. State which are required.
    TW: all are desiarable

21. **Existing recordings.** There is a body of `.frec`, console JSONL and mp4+pts sessions on the lab
    server. Say whether they must open in the new History view (recommend yes: an importer is cheap and
    gives the History view real data before any robot changes).

22. **Storage and retention.** Video dominates. State where sessions live, whether video is kept at
    full rate, and that recordings stay out of git (already the rule for movies in the biped repo).
    TW: All recorded data stays out of git unless as examples for documentation.

23. **Video transport.** Not stated whether video travels on the same bus as commands. It should not
    compete with them: carry it on the bus at lower priority or beside it, and record encoded frames
    (H.264) rather than re-encoding.
    TW: Video need not be on the bus, so long as the two can be correlated later. 

## 6. Console UI

24. **Native windows only.** The biped repo's rule ("no web UI for a local tool, ever"; one window per
    tool) is not in this document. It rules out Grafana itself, Foxglove's web app, Viser and Webviz,
    so it belongs here as a requirement.

25. **Always-visible safety bar.** Console v2 keeps state badge, ARM, STOP, HOLD, link age, battery,
    faults, who has control, and the recording light on every tab. The Tabs list should not be the only
    structure.

26. **Game controller with several windows.** A keyboard goes to the focused window (and the biped's
    rule is that focus loss stops the robot). A game controller keeps working without focus. So each
    window needs an explicit controller binding, a visible "this pad drives this robot" indicator, and a
    held dead-man button. The biped's pad path is also gated on a latency measurement that has not been
    made (`tools/pad_latency.py`).

27. **Tabs the document does not list but the biped console already needs:** pre-arm checks; simulator
    control (start, reset, twin-in-the-loop); session and event log; setup (keymap, hosts). Rover
    equivalents are short but exist (pack voltage above cutoff, range sensor alive).

28. **History works on live data and on a file.** Console v2's plots are rolling 30–60 s buffers only;
    opening a recording is not built. State that the same view serves both, and add bookmarks/notes on
    the timeline (a fall, an operator remark).
    TW: same view serves both.

29. **Faults and health as first-class messages.** Battery, temperatures, servo error bits, link
    quality, deadline misses, dropped records: one common health message per robot so the console can
    alarm without knowing the robot.

## 7. Scope statements worth adding

30. **Coordination between robots** is one line under the lab server. The rover's purpose is to watch
    the biped (AprilTag follow, stage 2). That needs a shared frame of reference between robots and
    external cameras. Either scope it (tag-relative poses published on the bus) or defer it explicitly.

31. **Out of scope, stated:** firmware flashing and calibration writes (stay in each robot's tools);
    training and the night harness; fleet management.

32. **Platforms.** Laptop: macOS (first-class; this is what rules out ROS 2, whose macOS support is
    Tier 3, source build only). Lab server: Linux. Onboard: Raspberry Pi OS.

33. **Operation without the lab server or internet,** and what degrades.

34. **Testing.** The biped's console and protocol are pinned by golden vectors and end-to-end tests
    against a protocol twin. Require the same of the shared console: every robot ships a twin, and the
    console's safety rules are tested against it on the wire.

## 8. The prerequisite research, done

Full findings are summarised in [plan.md](plan.md) §1. In one paragraph: nothing existing covers the
whole console. Three pieces can be adopted instead of built: Zenoh (bus), MCAP (log container, usable
without ROS, with a per-frame-timestamped video schema), and Rerun (a native viewer that reads MCAP and,
since 0.44 of 2026-11-25, MuJoCo models: it covers most of the History tab). Teleop, the live state
view, command authority and the agent interface are custom under every option. ROS 2 and ArduPilot, the
two frameworks in the references, do not fit: ROS 2 treats macOS as a source-build platform and its
ESP-IDF client calls itself not production-ready; ArduPilot/MAVLink has no biped support.

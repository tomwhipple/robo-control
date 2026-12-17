# Recording

The logger (`python -m robo.logger`, `make logger`) subscribes to `<ns>/**` and writes one directory per
session under `--dir`, else `$ROBO_SESSIONS_DIR`, else `~/robo-sessions`:

```
<YYYYMMDD-HHMMSSZ>-<robots>/
  bus.mcap        every recorded message, Protobuf schemas embedded
  manifest.json   what the session is, rewritten every 2 s and finalised on exit
  video/          camera files and their frame times (below), when a camera recorded
```

## The lab logger service

The lab server runs one logger all the time, `python -m robo.logger --service`, which writes on the lab server
([lab-server.md](lab-server.md) has the unit, the directory and how to run it). `--service` marks its
`SessionState` (`service = true`); every logger's `SessionState` also carries `host`, `pid` and `sessions_dir`, so
`path` and `sessions_dir` are paths on `host`.

**The launcher's rule.** Before starting a logger, a launch for a robot on the network
(`make console ROBOT=<id> SIM=0`, `python -m robo.launch --robot <id>`) looks for the service on its own bus:
`python -m robo.logger.service`, in the environment the logger would run in, waits up to `--service-wait`
(4 s) for a `SessionState` with `service` set. If one answers, the launcher starts no logger and prints where the
session is written (`recording: the logger service on mira (sessions in mira:/home/claw/lab-sessions/robo)`);
otherwise it starts its own, as before, and beside it a recorder for the robots' cameras (Real robots' cameras).
Only the service counts: another console's logger stops when that console
closes. A simulated run (`--sim`) always starts its own, without looking: its bus is private (loopback, scouting
off), so the service cannot be on it. A window the New Connection dialog opens on a robot on the network starts no
logger at all; the service records it.

One logger records everything in its namespace, so with the service running one session holds every robot that is
active at the time (the directory name lists them). The History tab shows `Recording <id> on <host>` when the
logger is on another machine. A console on another machine reaches the service's sessions through the lab's session
service, which lists them and copies one into a local cache when it is opened, its video only when asked: the
console's History tab lists them beside that machine's own ([console.md](console.md#history)), and so does
`python -m robo.labsessions list|fetch|open` ([interfaces.md §8](interfaces.md#8-lab-sessions),
[lab-server.md](lab-server.md#session-service)).

## MCAP

Channel topic = the full bus key. `log_time` = receipt time on the logger host (ns); `publish_time` =
`Header.source_time_ns` when the message has one, else the receipt time; `sequence` = `Header.seq`.
Keys with no known message type are recorded as schema-less `raw` channels. The file is chunked and
flushed every second, so a crashed logger leaves a file that reads up to the last flush
(`robo.logger.reader` copes; a clean exit writes the index).

## Manifest

| Field | Content |
|---|---|
| `session_id`, `start_utc`/`start_ns`, `end_utc`/`end_ns` | identity and span |
| `finalized` | false after a crash or while recording |
| `label` | `--label` / `$ROBO_SESSION_LABEL` |
| `namespace` | the bus namespace recorded |
| `logger` | `{host, pid, service}`: which logger wrote the session |
| `notes` | `[{time_utc, author, text}]` from `<ns>/session/note` (the logger's own failure notes excluded) |
| `robots` | per robot id: `kind`, `firmware_version`, `adapter_version`, `description_commit`, `simulated`, `cameras`, `limits` from its latest `Info` |
| `schema` | `git_commit` of the checkout the logger runs from, `schemas_dirty`, `proto_sha256` of `robo_v1.proto` |
| `clock` | `logger_host_synced_at_start`/`_now`; `logger_host` (`host`, and its full clock state `at_start` and `now`); `hosts`: per host, its latest `HostClock` (`synced`, `method`, `server`, `stratum`, `offset_ms`, `error_ms`, `detail`, `checked_ns`) from 30 s before the start to the end; `robots_synced`: each robot's last `Header.synced` |
| `segments` | `[{start_utc, end_utc, start_ns, end_ns}]` recorded intervals |
| `messages`, `bytes`, `topics`, `dropped_messages` | counts (drops = logger queue overflow) |
| `video` | cameras record themselves; one entry per file `{robot, camera, path, start_ns, frames_path, end_ns, frames, format, timestamp_source, drops, active, camera_stream, holes}` (empty until a camera reports; see Video; `robot` is `lab` for a bench camera; `camera_stream` and `holes`, `[{from_seq, to_seq}]`, for a camera that numbers its frames) |
| `runs` | a robot's runs in the session, from `rec/run`: `[{robot, run_id, kind, map_id, start_ns, pre_ns, end_ns, tail_ns, end_reason, end_text, open}]` (`open` until its `RUN_END`; see Runs in a session) |
| `holes` | the gaps in a robot's record the logger could not fill, each also a `RecordHole` on `session/hole`: `[{key, stream, from_seq, to_seq, from_ns, to_ns, reason}]` (The logger with a gap) |
| `record` | `{recovered: {robot: messages written from rec/replay replies}, recovering: holes still being asked for}` |
| `error` | set when writing failed |

## Gating

Activity: an `Intent` whose channel values changed (a held setpoint is not activity); a `State` whose mode is not
a resting one (`IDLE`, `NO_LINK`, `LOW_PACK`), or in which an actuator's commanded or applied value changed
since that robot's previous `State` (an actuator's `active` flag alone is not motion: roverd sets it on the pan servo
whenever the link is up); any `Stop`, `ControlRequest`, `Event` or `Note` (not the
logger's own), or `DirectorAnswer` (a question someone asked the director about the robot, [director.md](director.md#questions)), or
`RunRecord` (`rec/run`: a run's start or end, [interfaces.md](interfaces.md) §15). A robot's flight records (`FlightRecord`, [interfaces.md](interfaces.md) §13) are recorded like any
message but are not activity: a benched robot's recorder sends idle samples for hours. While idle nothing is written, but the last `--preroll-s` (5 s) of all messages are held
in memory and written ahead of the first activity. `--idle-s` (180 s) without activity closes the
segment and flushes; the next activity opens a new segment in the same session. While paused, `Info`
and `ControlState` are still written at most every 10 s. After `--session-gap-s` (1800 s) idle the
session is finalised and the next activity starts a new one.

`<ns>/session/state` (`SessionState`: recording, session id and path, idle time, counts, and the logger's
`service`, `host`, `pid`, `sessions_dir`) is published every second. A write error (disk full) stops
recording, is printed to stderr, written to the manifest, and announced as a `Note` by author
`logger`; the process keeps running and retries at the next activity after 10 s.

## Video

Video does not travel on the bus. The camera records itself and the logger only lists the files.

**Who starts and stops it.** `python -m robo.logger.video` (`robo/logger/video.py`) stands beside the cameras. It is
opt-in, because the twin renders every camera on the CPU while a client is connected (about 1.2 MB/s of JPEG at
15 fps): a simulated launch starts it next to the logger only with `--video`
(`make console ROBOT=rover SIM=1 VIDEO=1`, `python -m robo.launch --robot rover --sim --video`). It follows
`<ns>/session/state`: while the logger is recording (and the state is fresh, under 3 s old) it opens every camera in
the `Info.cameras` of the robots it has seen and writes into the session directory; when recording pauses
(idle), the session ends or the logger disappears it closes the files. The next segment of the session starts
new files (`-2`, ...). Recording starts about a second after a segment begins (the recorder learns of it from the
1 Hz `session/state`), so the preroll has no video. The files and the entry are created at a camera's first frame,
so a camera that sends nothing leaves neither. A connection that fails is retried with a growing delay (1 s up to
10 s), and the first error of each kind is printed to stderr. A stream that drops after delivering into the open
file (a relay restart, a network drop) is reconnected into the same file: the drop is printed (and its recovery),
and counted in `VideoRecording.drops`, so the frames file shows the gap and the manifest how many there were. The
recorder prints each file it opens and closes, and why it starts or stops following a session.

**More than one logger.** Every logger publishes `session/state`, so a bus can carry several (the lab's service
logger and a console's own). The recorder follows one: among the loggers recording into a directory that exists on
its machine, a service logger first, else the one it already follows. It keeps that one while it records; the other
loggers' states never close its files (each is printed once per session as not followed). Loggers are told apart by
`host`, `pid` and `sessions_dir`, or, for one too old to send them, by its session's directory. Only robots whose `Info.simulated` is set are recorded, unless `--include-real`
(both) or `--real-only` (only robots that are not simulated: see Real robots' cameras).

**Cost limits.** At most `--max-fps` (default 5) frames per second are kept per camera (by capture time). Recording
stops, with a message on stderr, when the disk holding the session has under `--min-free-gb` (default 2) free. The
History conversion sends the viewer at most 5 frames per second per camera, so the `.rrd` stays a fraction of the
video.

**Files**, per camera and segment, in `video/`:

- `<robot>-<camera>-<n>.mjpg`: the camera's JPEGs exactly as received, back to back (no new dependency; any
  tool that splits on JPEG start/end markers reads it, or use the offsets below).
- `<robot>-<camera>-<n>.frames.csv`: `index,capture_ns,rx_ns,offset,length,seq,sensor_boot_ns`, one row per frame.
  `capture_ns` is the camera's `X-Timestamp-Ns` (UTC ns, the telemetry clock; a bare `X-Timestamp`, such as rovercam's
  time of the frame's arrival there, is not a capture time and counts as none), `rx_ns` when the
  recorder received it, `offset`/`length` locate the JPEG in the `.mjpg`, `seq` and `sensor_boot_ns` are the camera's
  `X-Frame-Seq` and `X-Sensor-Boot-Ns` (empty when it sends none). Rows are flushed per frame, so a crash
  loses at most the last one. Capture times strictly increase (a repeated or reordered frame is dropped).

**Reporting.** For each file the recorder publishes `VideoRecording` on `<ns>/robot/<id>/camera/<name>/video` (on
start, every 2 s, and with `active = false` on close). The logger lists it under `video` in the manifest (matched
to its session by `session_id`; paths are relative to the session directory), widens the session's `end_ns` to cover
the last frame, and also records the message in the MCAP. When the session is finalised the logger marks every entry inactive and takes `frames` and `end_ns` from the
tail of the frames file, so a closing report lost at shutdown costs nothing (a launch also stops the recorder
first). `timestamp_source` is `camera`, or `receipt` for a camera
that sends no capture time: its frames are stamped on receipt and the timing error is the stream's latency.

**Reading.** `reader.list_videos(session, robot=None, camera=None)` returns `Video` objects (paths made absolute;
`frames()`, `nearest(t_ns)`, `jpeg(frame)`); A frames row cut off by a crash, or pointing past the end of the video file, ends the list; a manifest path that is
absolute or leaves the session directory, or an entry missing a key, raises `ValueError`.
`reader.nearest_frame(session, t_ns, robot, camera)` finds the closest
frame over all of a camera's files. The History conversion logs each frame as a Rerun `EncodedImage` at
`/robots/<id>/camera/<name>` on `source_time` = capture time, and the robot's tab gets a camera view, so the
viewer shows the frame at the cursor beside the plots.

## Real robots' cameras

A real robot's camera is recorded from its live stream by this same recorder, beside the logger, at the capture
times the camera sends; nothing records on the robot. The rover's `rovercam` (rover-bot `pi/rovercam.cpp`) stamps
each frame with `X-Timestamp-Ns`: the start of its exposure, the sensor's timestamp from `rpicam-vid`'s per-frame
metadata mapped onto the Pi's wall clock, which is the clock `roverd` stamps `Header.source_time_ns` with and which
follows the lab server (each host's clock state is in the manifest's `clock`). So the frames and the telemetry share one clock
however late a frame arrives over Wi-Fi, and the entry's `timestamp_source` is `camera`. A frame `rovercam` could not
stamp arrives without the header and is recorded at receipt like any unstamped frame (the file's
`timestamp_source` then says `receipt`).

| Where the session is written | What records the real robots' cameras |
|---|---|
| the lab logger service | `robo-robot-video@<ns>.service` on the lab server (`@robo` on the lab bus), installed by `make lab-services`: `python -m robo.logger.video --real-only` |
| a launch for a robot on the network that starts its own logger (no service on its bus) | the launcher starts `python -m robo.logger.video --real-only` beside that logger |

The camera URL is the one in the robot's `Info.cameras` (`mast=http://<pi>.local:8080/mast.mjpg` for the rover), so
the recorder's machine must reach it. A camera that numbers its frames (`X-Frame-Seq`, `X-Stream-Id`: rovercam) is
read with `?from=` and every frame is kept, whatever `--max-fps` says; a Wi-Fi gap is filled from the camera's ring,
and what the ring no longer holds is a hole in the entry's `holes` (The camera's video with a gap, below). A camera
that numbers no frames is read newest-only, at most `--max-fps` (5) frames a second: what Wi-Fi loses there is lost,
and a broken connection is reconnected into the same file and counted in `drops`. Recording on the robot and copying
the files into the session afterwards would survive a Wi-Fi gap, but needs a recorder and disk space on the Pi, a copy
step at session end and manifest paths on another host, and gains nothing on the clock
([A run's record from the robot](#a-runs-record-from-the-robot) below).

Not yet run against the real rover (rover-bot#6).

## A run's record from the robot

*Designed for robo-control#137 and rover-bot#163 and being built in the order at the end of this section. The messages
are [interfaces.md §15](interfaces.md#15-a-runs-record-the-robots-streams-its-ring-catching-up) and the camera's side
is [§6](interfaces.md#6-cameras).*

The lab's session is the record of a run: the run report, a replay and the truth tables read it, and nothing is copied
off the robot. Today the rover's `roverslam` writes each run into `/var/lib/rover/recordings/<stamp>/` on the Pi, and
`make slam-fetch` (rover-bot) copies it to `~/rover-data/recordings/` before any tool can read it; `make pull-maps` does
the same for saved maps. In this design every byte of that directory travels on a stream the lab records. A ring on the
rover covers a subscriber that joins late or loses the Wi-Fi: it asks for what it missed, and a gap is filled, not
accepted.

### What a replay needs, and the stream that carries it

| Today's file in the run directory | What it holds | Carried by |
|---|---|---|
| `frames.bin`, `frames.idx` | every frame the fusion took, 15 a second (19 to 21 KB on average, 31 KB at most), with its exposure and arrival times on the Pi's boot clock | the JPEGs: the camera stream, every frame, written by the video recorder (below); the index, with the pan at exposure: `rec/frames` (`FrameIndex`) |
| `events.bin` | the IMU at full rate (324 reports a second); the `State`, `Intent`, `Event` and `ControlState` the fusion took, at the times they reached it; IMU restarts and camera-stream notes; time-of-flight frames once the sensor is fitted | `rec/events` (`RecordEvents`), the records unchanged and in the same order |
| `odom.csv` | the filter's row per frame | `rec/table/odom` (`RecordRows`) |
| `explore-trace.csv` | the explorer's row every 100 ms | `rec/table/explore-trace` |
| `explore-decisions.csv` | each choice of frontier: who chose, why, how long the rover waited | `rec/table/explore-decisions`; the offers and choices are on the bus already (`map/candidates`, `map/choice`, `map/director`) |
| `home.csv`, `home-fixes.csv` | the home marker's finds and the fixes made from them | `rec/table/home`, `rec/table/home-fixes` |
| `corrections.csv` | the corrector's matches between stations | `rec/table/corrections` |
| `run.txt`, `meta.txt` | the run's limits, map and start; how it ended, with its counters; the recorder's settings | `rec/run` (`RunRecord`): the lines of both files, at the start and at the end |
| a saved map (`pull-maps`) | tiles, stations, keyframes with their pictures | `map/tiles`, `map/stations`, `map/keyframe`, `map/objects`, `map/trail`; the keyframe mirror and the map archive keep them (below) |

Decisions, with the reason for each:

- **`roverslam` is the robot's one recorder.** It already takes every input its fusion uses and writes every row. It
  publishes them, and the files it writes today go. The record is published always, not only during a run (about
  24 KB/s), so the logger's 5 s pre-roll holds the 4 s before a run, as the rover's own pre-roll does today.
- **The fusion's own copies of `State`, `Intent`, `Event` and `ControlState` are in the record**, though `roverd`
  publishes them too. A replay needs the times they reached the fusion on the Pi, not the times they reached the lab.
  Also, `state` and `cmd/intent` are best effort, so a Wi-Fi gap loses them for good. They cost 5 KB/s.
- **The IMU travels in `rec/events`, not in a message of its own.** The replay takes events in the recorder's order.
  A separate stream merged by time could put samples on the other side of a `State`, and the replay would then differ
  from the run. Sent unparsed, the records also rebuild `events.bin` byte for byte.
- **The tables travel as CSV text with their header.** The tools read them by column name, and the rover added
  columns this month (`gap_src`, the `cam_*` and `stop_*` columns). With the header on the wire, a new column needs no
  schema change in this repository.
- **Frames stay off the bus, on the camera's MJPEG stream** ([Video](#video)). The ring for frames is in `rovercam`,
  which serves every reader (the lab's recorder, a console). It is not in `roverslam`, which restarts for a new map
  and would lose its frames.

### Bandwidth on the rover's Wi-Fi

| | Rate | Bytes/s |
|---|---|---|
| the camera stream, per reader (the lab's recorder; each console showing the camera) | 15 frames a second, 19 to 21 KB on average | 286 to 310 KB/s measured (2.3 to 2.5 Mbit/s) |
| the bus today: `pose`, `state`, `map/camera_view`, the map | [interfaces.md §9](interfaces.md#9-a-robots-own-pose-and-map), §14 | about 12 KB/s |
| the record, `rec/` (interfaces.md §15) | `rec/events` 17, the tables 6, `rec/frames` 0.5, `rec/status` 0.4 | about 24 KB/s (30 with an 8x8 time-of-flight sensor at 15 Hz) |

The rates are measured from the rover's own recordings of three runs on 2026-12-12 (80 to 285 s; frame index, event
records and file sizes): 15.0 frames a second; 324 IMU reports a second; `State` 20 a second, 147 B with its record
header; `Intent` 19, 113 B; `odom.csv` 15 rows a second, 226 B a row; `explore-trace.csv` 10 rows a second, 168 B a
row. A run with the lab's recorder and one console showing the camera puts about 640 KB/s (5.1 Mbit/s) on the Wi-Fi,
and the record is 4 % of it. Catching up after a 10 s gap moves about 3.3 MB on top of the live load: 150 frames
(3.0 MB), the record (0.24 MB) and the other topics the ring keeps (0.06 MB).

The video recorder takes every frame of a real robot's camera that numbers its frames (`robo-robot-video`, whatever
`--max-fps` says), because the
replay runs the fusion on every frame. The Wi-Fi carries all 15 frames a second to it already: the recorder reads
every frame and today keeps 5. On the lab server that is 300 KB/s while a session records, about 1.1 GB an hour.

### The ring on the robot

| Ring | Holds | Size |
|---|---|---|
| `rovercam` | the last 180 s of frames | about 2700 frames, 54 MB at the average frame; capped at 96 MiB (2700 of the largest, 31 KB, is 84 MB) |
| `roverslam` | the last 180 s of every message it publishes: the record, `pose`, `map/*`, `map/camera_view` | about 31 KB/s, so 6 MB; capped at 16 MiB (room for the time-of-flight frames and full maps) |

The Pi is a Raspberry Pi 4 Model B with 8 GB (rover-bot `docs/2026-12-04-slam-measurements.md`). The rings get at most
128 MiB of it (1.6 %). Each ring is allocated once, when its program starts, as the 6 MiB pre-roll is today, so neither
grows while the rover runs. rover-bot#163 measures what they cost on the Pi.

**Why 180 s.** "A few minutes" was decided on 2026-12-12. The ring has to cover the Done-when's 10 s gap, Zenoh's link
lease (10 s) and the time to find the peer again, and a restart of the lab's logger service (it rebuilds its message
classes before it starts: tens of seconds). It also has to cover the catch-up itself. 180 s fits all of these with
room, and a longer ring would cost only memory. A 10 s gap uses 6 % of it.

### The logger with a gap

Every topic a ring keeps has `Header.stream` set ([interfaces.md §15](interfaces.md#15-a-runs-record-the-robots-streams-its-ring-catching-up)),
which is how the logger tells it from the rest. For each key and stream it keeps the highest sequence number it has
without a gap, and the holes above it.

1. **Seeing a gap.** A message whose `seq` is past the next one expected opens a hole for the ones between. So does a
   `rec/status` whose `newest_seq` for a topic is past what has arrived, with nothing new for 1 s: that is a gap at
   the tail, which the next message would only show later.
2. **Asking.** The logger sends `rec/replay` for each hole, oldest first, with one query in flight per robot. A reply
   cut short (`more`) is asked again from where it stopped. A query with no answer in 3 s is asked again 1, 2, 4 and
   then every 10 s.
3. **Recording what comes back.** Each message of a reply is written as if it had arrived live: on its topic's channel,
   with `log_time` the time it came and `publish_time` its own `Header` time, so readers that order by publish time put
   it in place. A message the logger already has is dropped. The manifest counts the recovered messages per robot
   (`record.recovered`).
4. **Marking what cannot be had.** A part of a hole below the ring's `oldest_seq` is "out of the ring". A hole in a
   stream the robot no longer knows (`known_stream` false: the publisher restarted) is "publisher restarted". A hole
   still unanswered after 180 s is "no answer". Each one is published as a `RecordHole` on `<ns>/session/hole`,
   recorded with the session, and listed in the manifest's `holes` (`key`, `stream`, `from_seq`, `to_seq`, `from_ns`,
   `to_ns`, `reason`). An unfilled hole is always written down this way; nothing is left silently missing.
5. **Joining late.** For the first message of a key and stream in a segment, the logger looks at `rec/status`. If a run
   is on and its `run_first_seq` for the topic is earlier, it asks from there, so a logger that starts (or restarts)
   inside a run gets the run from its pre-roll, when that is still in the ring. Otherwise the logger starts where its
   pre-roll starts.
6. **Gating.** Holes are holes only while the logger records. What a paused logger did not record is the activity
   gate, not a gap. A hole found before a segment closes is still chased for up to 180 s, and the session is
   finalised only after that, or with the hole marked.

`SessionState` gains `recovering` (holes being asked for) and `holes` (unrecoverable, this session), so the console's
safety bar can say "recording, 2 holes" as it says "not recording".

The bookkeeping is `robo/logger/catchup.py`; the recorder feeds it what it writes, each robot's `rec/status` and the
replies, and sends its queries from a thread per query. A logger stopped with holes still open marks them "no answer".
`tests/test_logger_catchup.py` tests it against the fake robot's ring, and through `robo/testing/gap_proxy.py`, which
cuts the link and holds every packet of a new connection for 10 s.

### A link that routes nothing

Zenoh 1.10.2 has a reconnect race (robo-control#192): when a reconnect handshake completes just as Zenoh's 10 s open
timeout fires, both peers can keep a transport that delivers nothing. Both still list each other as peers, and every
later reconnect is turned away. After a Wi-Fi gap the lab logger could hear nothing more from the rover until it was
restarted. The logger has a watchdog for this (`robo/logger/watchdog.py`).

- **The rule.** A robot with a ring sends `rec/status` every second. If nothing of its record (`rec/*`) has arrived for
  30 s, but every peer the logger's session listed while the robot was being heard is still listed, the link is deaf.
  The robot's peers are the ones listed at every second the robot was heard in its last 20 s. Zenoh does not say
  which peer sent a message, so this is how the watchdog tells.
- **The cure.** The logger logs a line (`rover is still a Zenoh peer (…) but nothing of its record has arrived for
  30 s: the link routes nothing …; reopening the bus session`) and reopens its Zenoh session (`Bus.reopen`). The new
  session has a new Zenoh id, so the robot's side takes it as a new peer and links at once. The listening port is bound
  again, and every subscriber and queryable is declared again. The recording session and its file are not touched;
  only the bus session changes. The next `rec/` message or `rec/status` shows the hole, and the catch-up fills it from
  the ring. 30 s plus a few seconds to link again is a sixth of the 180 s ring. When the robot is heard again, the log
  says how long after the reset it was.
- **A robot that is gone is not deaf.** A robot that is switched off, or out of Wi-Fi, leaves the peer list when its
  link closes or its 10 s lease runs out. That is well inside the 30 s, so the robot is absent and nothing is reset. A
  robot heard only through a router (no peer in common) is never reset for.
- **Back-off.** If a reset does not bring the robot back (its program is hung but its Zenoh session is alive), the
  next one waits twice as long: 30, 60, 120, 240 s, then every 300 s. Hearing the robot again starts over. A reset
  briefly interrupts the other robots too; each one's silence is counted from the reset, and their rings fill the
  second or so they lose.

`GapProxy.deafen()` makes such a link on purpose, every time. Each open Zenoh connection keeps its TCP connection, but
the proxy passes nothing more on except a KeepAlive batch each second, so both leases hold. Through it,
`tests/test_logger_catchup.py` shows the logger finding the deaf link, reopening, and recording the run with no hole.
Without the watchdog it stays deaf, with the same signature #200 saw: every topic stops at the cut, and none of the
announced statuses arrives.

### The camera's video with a gap

The recorder reads a camera that numbers its frames (`X-Frame-Seq`, `X-Stream-Id`: rovercam) with
`?from=<seq>&stream=<id>` ([interfaces.md §6](interfaces.md#6-cameras)). It gets every frame in order and never the
newest-only stream a console reads.

- The first connection of a segment asks from the frame taken `--preroll-s` (5 s) before the segment began; the camera's
  ring still has it. So the video has the pre-roll the bus has, which it lacks today.
- A connection that drops, or that sends nothing for `READ_TIMEOUT_S` (3 s), is reopened with `from` = the last frame
  held + 1, with the same growing delay as now (1 s up to 10 s).
- A jump in `X-Frame-Seq`, or a new `X-Stream-Id`, is a hole in the video. It goes into `VideoRecording.holes` and the
  manifest entry's `holes`, and is published as a `RecordHole` with the camera's key.
- `frames.csv` gains `seq` and `sensor_boot_ns` (the camera's `X-Frame-Seq` and `X-Sensor-Boot-Ns`) after its present
  columns, and the manifest entry gains `camera_stream`. Rows stay in capture order, since `from` delivers frames in
  order.

In `robo/logger/video.py`, for the cameras of robots that are not simulated (a simulated robot's camera is read as in
Video): the first read of a segment is the newest-only stream, whose first frame gives the camera's seq and stream; the
recorder then asks from `--preroll-s` × 30 frames before it and skips the frames captured before the pre-roll, which
are not a hole. A new `X-Stream-Id` closes the file and goes on in the next one (`-2`, ...) with that stream's
`camera_stream`; frames missing at the start of the new stream are a hole of it, and the old stream's frames after the
last one held cannot be named, so the restart is printed. `tests/test_video_from.py` tests it against
`robo/testing/ring_camera.py` (a camera with rovercam's ring and `?from=`), directly and through the 10 s gap proxy.

### A 10 s Wi-Fi gap

The case in robo-control#137's Done-when: the rover is exploring, and its Wi-Fi is gone from t = 0 to t = 10 s.

- **On the rover**, nothing waits. `roverslam`'s publications that cannot go out are dropped (reliable, dropped on
  congestion) and stay in its ring. `rovercam`'s sender to the lab's recorder blocks on its own thread. That reader's
  place in the ring stops moving, and the camera and the other readers go on.
- **In the lab**, the logger hears nothing from the rover. If the gap outlasts Zenoh's lease, the link is closed and
  found again when the Wi-Fi returns. The video recorder's read times out at 3 s and it retries, with growing delays,
  from the last frame it holds + 1.
- **When the Wi-Fi returns**, the first `rec/` message or `rec/status` shows the holes, about 10 s of each topic. The
  logger asks `rec/replay` for them (about 0.3 MB in all, in a few 256 KiB replies). The recorder's connection
  continues, or reconnects, from its last frame, and `rovercam` sends the 150 frames it missed (3.0 MB) and then goes
  on live. At 2 MB/s of spare Wi-Fi the record is whole again about 2 s after the link is back; at 0.5 MB/s, 7 s.
  rover-bot#163 measures the rover's throughput: S2 (plan.md) measured latency and loss, not throughput.
- **Result**: no `RecordHole`, and a manifest with `record.recovered` about 10 s worth. The `state` and `pose` the lab
  heard live have a 10 s gap, as any best-effort stream does. The record has no gap: `rec/events` holds the `State`s,
  and the ring refilled `pose`.

The test is the same in simulation: a proxy between the simulated rover's processes and the logger holds every
packet for 10 s. A session recorded through it must equal one recorded without it, apart from receipt times. The real
check is one floor session with the rover's Wi-Fi interface taken down for 10 s (the owner's session, under the
hardware rules).

### Runs in a session

A run is the span between `rec/run`'s `RUN_START` and `RUN_END` for the same `run_id`, widened by `pre_ns` before and
`tail_ns` after (4 s each, the rover's pre-roll and tail today). The `run_id` is the run's UTC start, the same name its
directory has today (`20261212-212816`), so the rover's tools keep their `REC=` names. `RUN_START` is activity, so a
run opens a segment, with the logger's pre-roll. A `RUN_START` with no `RUN_END` in the session (the rover lost power,
or the session ended) is an open run, cut at the last message from the robot. A session holds any number of runs,
and a run that spans two sessions (a logger restart) is read from both.

The map archive takes the run's id, its exact start and its `run.txt` counters from `RunRecord`. These are the run id
and UTC start its list of "things the mapper could publish" asks for, and they replace its estimate from `MapStatus`.

### The reader: a run from a lab session

`python -m robo.logger.runs` (`robo/logger/runs.py`) gives the rover's tools a run in the shape they read today:

- `list SESSION...`: the runs in the sessions, each with its id, kind, map, start, length, end reason, span and holes.
- `extract SESSION... --run ID|last --out DIR` (or `extract SESSION ID --out DIR`; `last` is the default) writes DIR,
  new or empty, as the rover's run directory. The span is `RUN_START - pre_ns` to `RUN_END + tail_ns` on the rover's
  boot clock; an open run ends at its last event record. `frames.bin` and `frames.idx` (32 bytes a frame: exposure,
  arrival, offset, size, flags 0) come from the `rec/frames` rows whose exposure is in the span, each JPEG taken from
  the session's video by `camera_stream` and `seq` and checked by size and CRC; `events.bin` is the `rec/events`
  records in the span, in the recorder's order, unchanged; `run.txt` is the `RUN_END`'s run lines (the start's for an
  open run); `meta.txt` is `format=1`, the start's meta lines and the end's (so the writer's own `started_*`,
  `stopped_boot_ns`, `duration_s` and counts are not in it); and one `<table>.csv` per `rec/table/<name>`, its header
  and the rows tagged with the run's id. It also writes `lab-record.txt` (the sessions, the stream, the span, the
  counts, the holes in the span, the recovered counts).
- **Holes.** A hole is what the span lacks: one the logger or the video recorder marked (the manifest's `holes`, a
  video entry's `holes`), a gap in a topic's `seq` between messages around the span, a frame missing from the video or
  not the one the fusion took (size or CRC). `list` prints each, and `extract` refuses a run with any: it prints them
  (topic, seq range, time span, reason), writes nothing and exits 2. `--allow-holes` writes what there is and lists
  them in `lab-record.txt`.
- It reads a session on the lab server (`~/lab-sessions/robo/`) or one fetched to another machine with
  `labsessions fetch ID --video` ([interfaces.md §8](interfaces.md#8-lab-sessions)). That copy comes from the lab, not
  the robot, so the Mac reads runs the same way with the rover off.
- `tests/test_logger_runs.py` records a session from the fake robot's record (`robo/testing/record_fake.py`, whose
  `write_run_dir` writes the run directory the robot itself would) and the fake camera's numbered frames, and checks
  that `extract` gives back `events.bin`, `frames.bin` and `frames.idx` byte for byte and the text files line for line,
  for a closed run and an open one, and that holes are refused by name.

rover-bot's `make slam-run REC=<id|last>` finds the session holding the run (the map archive's `sessions.jsonl` has the
`lab_session` per run) and extracts it into `~/rover-data/recordings/<id>/`, which is where `slam-fetch` puts a run.
`tools/run_report.py`, `slam-replay`, `slam-live`, `slam-home-fix`, the landmark truth tables and
`tools/camera_tilt.py` then read it unchanged; only the step that filled the directory is different. The run report
reads the lab first: `make slam-report REC=<id>|last` extracts the run from the lab's sessions into
`~/rover-data/lab-runs/<id>/` (again only when its sessions have changed) even when a `slam-fetch` copy is there, and
the report's second line names the sessions and the holes. It reads the `slam-fetch` copy only when the lab cannot give
the run (no session holds it, or holes without `ALLOW_HOLES=1`), and then says so on the terminal and in the report,
until `slam-fetch` is retired (rover-bot#163 step 10). The rover's frames at each camera stop come from the extracted
`frames.bin`, so from the session's video, and the lab camera's from the session as before; a run from the lab has
no `started_*` clock pair in `meta.txt` (those are the rover's recorder's own lines), so the report takes `run.txt`'s.
While the rover
still writes its own recordings, the two copies of a run are compared. A run with no holes must give the same
`frames.idx` and `frames.bin`, the same event records and the same table rows (`run.txt` and `meta.txt` key for key);
the events are compared within the run's span, because the pre-roll's first record is cut by age and can differ by
one.

**Saved maps** (robo-control#137). The lab keeps what `pull-maps` brings and any tool here reads: tiles,
stations, objects and the trail in the map archive; each map's `Keyframe` messages (the archive keeps them with the
map, `keyframes.jsonl`, [below](#map-archive)); and the keyframe pictures in the mirror. With `map/keyframe` in the
ring, an announcement lost in a gap is asked for again by the logger, so the lab's session holds it. The archive service
reads the logger's sessions and adds the keyframes it lacks, while a session records (a pass after the logger caught
something up) and again once it is finalised ([below](#map-archive), "Keyframes the bus lost"). The mirror keeps trying a
picture for the ring's 180 s, and every 20 s compares the archive with what it holds and fetches the pictures it lacks.
The rover serves the pictures of the map it is on only, under ids that every map reuses, so the mirror fetches a
keyframe only while the rover's status names its map: a picture missing when the rover leaves the map waits until it is
on that map again (or the map is pulled), and the mirror's health and log say so. A keyframe the rover answers 404 for
on its own map is gone for good, and the log says that too. The archive also writes a snapshot of kind `saved` at each
new `MapStatus.saved_revision`. `tools/labeller_replay.py --archive-map MAP` reads a map from the archive and the
mirror instead of the rover's `objects/kf-*.rvkf` files: the fields it uses are the ones `Keyframe` carries, and both
give the labeller the same keyframes (`tests/test_labeller_replay_sources.py`). The keyframes' features and sweeps stay
on the rover. Only the rover reads them, to continue a map, and no tool here compares them.

### Building it

The order of the work, and what lands on its own:

1. **Schema** (robo-control#137 Next 1, first): the messages of interfaces.md §15, `Header.stream`, the fields added
   to `SessionState` and `VideoRecording`, the keys and `bus.message_type`, `DROP_ON_CONGESTION` for `rec/`, and a fake publisher with a ring in `robo/testing` (beside
   `slam_fake.py`). It lands alone: nothing publishes the new messages yet.
2. **`rovercam`** (rover-bot#163 Next 2): `X-Frame-Seq`, `X-Stream-Id`, the 180 s ring and `?from=`. It lands alone,
   at any time: today's recorder ignores the headers and reads the newest-only stream as before.
3. **The logger and the video recorder** (robo-control#137 Next 2, after 1): holes, `rec/replay`, `session/hole`, the
   manifest's `holes` and `record`, `SessionState.recovering` and `holes`; and the recorder at every frame with
   `?from=` and the new columns (it falls back to the newest-only stream for a camera without `X-Frame-Seq`). Tested
   against the fake and through the 10 s proxy.
4. **`roverslam` publishes the record** (rover-bot#163 Next 1, after 1): `rec/events`, `rec/frames`, the tables and
   `rec/run`, still writing its files beside them, so the comparison of the reader step is possible. Measure the cost on
   the Pi and on the Wi-Fi.
5. **`roverslam`'s ring** (rover-bot#163 Next 3, after 4): `Header.stream` on everything it publishes, the 180 s ring
   (its pre-roll becomes the head of it), `rec/status` and `rec/replay`.
6. **The reader** (robo-control#137 Next 3, after 1; its acceptance after 4): `robo.logger.runs`, written and tested
   on the fake and the twin first, then compared with `slam-fetch`'s copy of real runs.
7. **The rover's tools read from the lab** (rover-bot#163 Next 4, after 6): `make slam-run`, with every `REC=` target
   on it.
8. **The map store** (robo-control#137): independent of 2 to 7 except for the keyframe ring, which follows 5.
9. **The console's and the agent's views** (robo-control#137 Next 5, after 6): the run report and the frames at a
   stop come from the lab's session over the bus or the lab's HTTP.
10. **Retiring the copies** (rover-bot#163 Next 5, robo-control#137 Next 6): `slam-fetch`, `slam-runs`, `pull-maps` and
   the rover's recording directory go once the lab's record has carried two floor sessions without a hole.

1 and 2 can start at once. 3, 4 and 6 can go side by side once 1 has landed.

### Open

- **The lab down for longer than the ring.** If the lab server, or its logger service, is away for more than 180 s
  during a run (a reboot, an update that rebuilds the venv), the run's record has a hole there, marked as one. The
  ring could spill to the Pi's disk (221 GB free) behind the same `rec/replay`, and cover hours. But the rover would
  then hold the record again for that case, which this issue removes. The recommendation is the memory ring alone,
  with the hole marked, and a disk tier added behind the same request only if such an outage ever costs a run. This
  is the owner's choice, because it weighs "holes are not accepted" against "nothing exists only on the robot".

## Bench cameras (lab server)

The lab's own cameras (the bench webcams; they belong to no robot) are recorded by the same recorder, on the lab
server, as `systemd --user` services that start at boot and need nobody to start them:

| Unit | Runs | Does |
|---|---|---|
| `robo-cam-relay.service` | the biped repo's `tools/cam_relay.py` (its presets) | serves each camera as MJPEG on mira's Tailscale address, port 8647: `http://100.105.166.4:8647/<name>` (`emeet`, `brio`, `sony`; `/` is a JSON status). A camera is opened only while something reads its URL ([bench-console.md](https://github.com/tomwhipple/biped-robot/blob/main/docs/bench-console.md)). |
| `robo-bench-video@<ns>.service` (`@robo` on the lab bus) | `python -m robo.logger.video --lab-cameras --no-robots --max-fps 10` | follows `<ns>/session/state` like any recorder, and records each camera in `cameras.json` (the settings directory, the external-cameras window's list) under the robot id `lab` |

So while a session records, the recorder reads the relay's URL, which opens the camera; when the session pauses
or ends it lets go and the relay closes the camera 10 s later. The files are the ones above,
`video/lab-<camera>-<n>.mjpg` and `.frames.csv`, reported on `<ns>/robot/lab/camera/<camera>/video` and listed in
the manifest with `robot: lab` (`robots` then lists `lab` with nothing about it, since nothing publishes its
`Info`). History shows them in a `lab` tab. The recorder writes into the session directory, so it runs on the
machine the logger writes on; a session the logger writes elsewhere gets no bench video.

**Robot poses** from these cameras (the robots' tags relative to the lab's reference tags) are published on
`<ns>/lab/pose/<robot>` by the tag service while the session records, and recorded like any message, at their
frames' times ([lab-tags.md](lab-tags.md)).

**Frame times** are the camera's: the relay passes the eMeet's JPEGs through with each frame's capture time
(`X-Timestamp-Ns`, the kernel's V4L2 buffer time, so the exposure to about a millisecond) and the recorder stamps
each frame with it (`timestamp_source: camera`). A stream that carries none (the Sony's, re-encoded) is stamped when
the recorder receives it (`receipt`, mira's NTP clock), late by the USB transfer, ffmpeg and the local HTTP hop:
40 ms median on the eMeet's path. The EMEET at 1920x1080 delivers about 10 frames a second on average (the relay
asks for 10; the camera's only interval is 30): a frame every 40-60 ms while it flows, with stalls of a tenth of a
second to a second (10.6 frames a second over 40 s, 2026-12-03). `--max-fps 10` keeps one frame per 100 ms: about
224 KB a frame, so 2.2 MB/s and 8 GB per hour of recording at 10 frames a second, less while the stream stalls.
A webcam serves one reader: while a session records it, `tools/vision/camd.py` and `cam_record.sh`
cannot open that camera, and while they hold it the recorder retries and records nothing from it. The Sony is not
in the list by default: reading it holds the camera for the whole session.

**Setting it up**, on the lab server, from the main checkout (the units run the main checkout and its venv, never a
worktree): `make lab-services ARGS="--camera emeet=http://100.105.166.4:8647/emeet"` writes the units
(`tools/lab_services.py`, templates in `lab/systemd/`) into `~/.config/systemd/user`, saves the camera into
`cameras.json`, enables and restarts them. Lingering must be on for the units to start at boot without a login
(`loginctl enable-linger`; it is on for `claw` on mira). `tools/lab_services.py status` and `uninstall` do what
they say. Bus settings other than the namespace (`ROBO_ZENOH_*`) go in `~/.config/robo-control/lab.env`. The list
in `cameras.json` is re-read at each new session; after a change to the code or the units, run `make lab-services`
again.

## Map archive

The lab server keeps every map a robot builds, automatically, so maps can be compared across sessions
(robo-control#137; the service is `robo-maps@robo`, [lab-server.md](lab-server.md#map-archive)). It follows the robot's own
messages ([interfaces.md §9 to §11](interfaces.md#9-a-robots-own-pose-and-map)) and asks the robot for nothing. The
session itself, with the video and the telemetry, stays in `~/lab-sessions/<ns>/`; the archive points into it.

```
~/rover-data/map-archive/                 (ROBO_MAPS_DIR)
  <robot>/sessions.jsonl                  the session index: one JSON line per run, appended
  <robot>/_state.json                     the run open when the service stopped (so a restart can resume it)
  <robot>/<map_id>/map.json               the map as a whole: name, began at home, first seen, imported
  <robot>/<map_id>/snap-0007.json         a snapshot: revision, time, kind, stats, stations, edges, objects, off-limits, home
  <robot>/<map_id>/snap-0007.npz          its cells: one numpy array per layer (occupancy, surface_gain, stuck, seen, off_limits)
  <robot>/<map_id>/snap-0007.png          its picture (not for interval and saved snapshots; drawn on request)
  <robot>/<map_id>/keyframes.jsonl        the map's Keyframe messages, one JSON line each, appended
```

**Keyframes.** Each `map/keyframe` the archive hears becomes a line of its map's `keyframes.jsonl`: `id`, `t_ns` (when it
was heard) and `keyframe`, the whole message in protobuf's JSON mapping (`robo.maps.archiver.keyframe_message` gives the
`Keyframe` back). An id is written once, the first announcement counting; a map's keyframes are written from the time
the map is worth archiving (it has a station or a snapshot). The pictures stay in the keyframe mirror, by the same robot,
map and keyframe id ([lab-server.md](lab-server.md#keyframe-mirror)).

**Keyframes the bus lost** (`robo/maps/sessions.py`). A keyframe is announced once, so one lost in a Wi-Fi gap never
reaches the service live; the logger asks the rover's ring for it and writes it into its session. The service therefore
watches the logger's sessions directory (`--sessions`, `$ROBO_MAPS_SESSIONS`, default `~/lab-sessions/<namespace>`)
every 15 s and merges a session's `Keyframe` messages into the archive, each id it lacks once, as if heard live:

- while the session records, when the manifest's `record.recovered` has risen, one pass after the rise was seen (the
  logger flushes its file every second and its manifest every 2 s, so what the count covered is on disk by then). The
  file has no footer yet and is read as a stream, as far as it is flushed;
- once the session is finalised, the whole of it, which also fills what the service missed for any other reason (it was
  not running, its queue overflowed).

Only keyframes are merged: the rest comes again on the bus by itself (the whole map every 60 s, the stations every 30 s,
the status every second), and runs and snapshots are `replay --merge`'s, by hand. A keyframe of a map the archive does not
keep is left out (counted as `sessions_unarchived` in `/health`). A session counts once its manifest changes after the
service first ran with this (`since_ns` in `<archive>/_sessions.json`, beside what was merged), so the first start does not
read back the lab's history; `replay --merge` does that for an older session. A session whose file cannot be read three
times running is given up with a line in the log.

**Snapshots.** The grid is assembled from `map/tiles` exactly as a console does (`robo.slam.MapMirror`), at the revision
the archive holds, cropped to the cells that are known (`x0`, `y0` and `shape` per layer in the `.json`; the array's `arr[j, i]` is cell
(x0+i, y0+j), which covers x in [x0+i, x0+i+1) * `cell_m`). Every file is written to a temporary name and renamed; a snapshot exists once its `.json` does. Kinds:

| kind | when | kept |
|---|---|---|
| `run_end` | 1.5 s after a run's end is announced (so the run's last tiles are in) | always |
| `saved` | the robot saved the map (`MapStatus.saved_revision` rose above the one `map.json` holds): at least 1.5 s after, once the grid has reached the saved revision (the rover's is its grid's revision when saved), or after 75 s with the grid as it is. The meta's `saved` says the revision, when it was heard, `save_heard` (false: the archive joined after the save, so the grid may be newer than what was saved) and `reached`; `map.json` gets `saved_revision`, `saved_name` and `saved_snapshot`. The rover saves a revision up to every 30 s while it moves and when it settles (rover-bot `docs/slam.md`, "Keeping the map"), so these come often during a run; no picture is drawn (on request, like `interval`) | the newest 5 per map (as the rover keeps its newest 5 revisions), of the older ones the first of each hour |
| `new_map`, `load` | the robot moved to another map (a new map, or `MAP_COMMAND_LOAD_MAP`): the map it left | always |
| `shutdown` | the service stops: every map it holds | always |
| `interval` | every 3 minutes while the map changes (new revision, station, object or off-limits), the first 30 s after a map is seen | the newest 8 per map, of the older ones the first of each hour |
| `imported` | `python -m robo.maps import` (`--revisions`: one per saved revision) | always |

A snapshot is written only when something changed since the last one of the map (except `run_end` and `saved`). A map that never had a
station, a run or 2 m2 of known floor (a restarted mapper's empty map) is not archived.

**The session index** (`<robot>/sessions.jsonl`), one line per run (a run is `MapStatus` going to `EXPLORE_EXPLORING` and
leaving it; a refused start is not a run):

| field | |
|---|---|
| `robot`, `namespace`, `map_id`, `map_name` | which robot, on which bus namespace; the name is the one the map had at the end |
| `run`, `kind` | the run's number within the map (1, 2, ...); `explore`, or `go_home` for a run that began as one |
| `start_ns`, `end_ns` (+ `_utc`), `duration_s` | the run, UTC; `start` is the time the archive heard it begin, or, when it joined late, taken back by the run's own `explore_time_s` |
| `end_reason`, `end_text`, `complete` | the mapper's `ExploreEnd` without `END_` (`DONE`, `TIME_LIMIT`, `BLOCKED`, `STOPPED_BY_REQUEST`, ...), or the archive's own: `MAPPER_RESTARTED` (the status went idle during a run), `MAP_CHANGED`, `SILENT` (no status for 5 minutes), `ARCHIVE_DOWN` (the run ended while the archive was down), `OPEN` (a replay ended in the run), `IMPORTED`; `complete` is false for `SILENT`, `ARCHIVE_DOWN`, `OPEN` and `IMPORTED` |
| `path_m`, `explore_time_s` | the run's own, from the mapper's final status |
| `stations`, `objects` | in the map at the end |
| `area` | `free_m2`, `occupied_m2`, `known_m2`, `unknown_border_m2` (free cells with an unknown 4-neighbour) of the run-end snapshot: occupancy below 0 is free, above 0 occupied, as the console draws it; null when the archive had no whole grid |
| `frontiers_left`, `frontier_cells` | the mapper's count at the end (null if it had not planned yet); the cells counted from the grid |
| `director` | `mode` (`onboard` or `external`), the director's name and model, the `goal` and its source, the `hints` in force at the start, and `changes` (goal or hints changed during the run, with times) |
| `limits`, `pose_end` | the limits in force; the last `PoseEstimate` (x, y, yaw, state, map revision) |
| `build` | the adapter's `Info`: `adapter_version`, `description_commit`, `firmware_version`, `simulated` |
| `lab_session` | `id` (the session the logger service was recording when the run began; `ids` when it rolled over during the run), its `path` on the lab server, and `from_ns`, `to_ns`: the span in it that holds the run's telemetry and video |
| `snapshot`, `revision` | the run-end snapshot's number in `<robot>/<map_id>/` and the map revision it holds |
| `began_at_home`, `home` | whether the map began on the home marker, and, for a go-home run, `home_seen` and `park_error_m` |
| `joined_late`, `archive_restarts` | the archive started in the middle of the run; how many times it restarted during it and resumed |

**Joining late, restarting, gaps.** The archive uses only what the mapper republishes: a full `MapTiles` every 60 s, the
stations and objects every 30 s, the status every second. A service that starts in the middle of a build therefore has no
grid until the next full map (at most 60 s): it writes nothing for that map meanwhile, and a run that ends in that time has
its line without `area`, `snapshot` or `revision`. It loses the snapshots it was not there for, the run's start (estimated
from `explore_time_s`, to within the status period) and the goal and hints at the start (it takes those in force when it
joined; `director.changes` is empty). A restart of the service in a run is resumed from `_state.json` when the mapper's
clock agrees (start within 20 s), keeping the original start, goal and session; otherwise the old run is closed as
`ARCHIVE_DOWN` at the last time it was seen. A restart of the mapper that keeps the map id continues the same map (same
directory, the next run number); one that makes a new id is a new map, and the map it left gets a `new_map` snapshot. A
Wi-Fi gap shorter than 5 minutes is the same run (the missing tiles are repaired by the next full map, and a snapshot taken
before it has repaired is marked `stale`). Two robots in a namespace are two directories.

**Commands** (`python -m robo.maps`, `--archive DIR` or `$ROBO_MAPS_DIR`; a map is its id, a unique prefix of it, or
`robot/id`, and `ID@N` is snapshot N):

| | |
|---|---|
| `list [--robot R] [--json]` | the index as a table: date (UTC), time, map, whether it came from the bus or an import, runs, path driven, area, objects, end reasons |
| `show MAP` | the map's snapshots (kind, time, revision, area, stations, objects) and runs (start, length, end, path, area, frontiers, director, goal, lab session) |
| `render MAP [--snapshot N] [--out F]` | a snapshot as a PNG (default the newest) |
| `compare A B [--align auto\|home\|search\|none] [--out F] [--json]` | a side-by-side PNG (A, B, and B's walls over A's after alignment) and a table |
| `import DIR [--robot R] [--force]` | the maps the rover saved, read only (below) |
| `replay SESSION... [--robot R]` | feed recorded lab sessions through the same code, in the order given; a run still going at the end is closed as `OPEN` |
| `replay --merge SESSION...` | the same into an archive that already holds runs, a running service included: a run the index has (same map, start within 30 s) is skipped, only run-end snapshots and a `saved` one of a save `map.json` does not have are written, keyframes the map's file lacks are added (so those the service missed, or the logger caught up after a gap, reach the archive), map metadata is kept (blanks are filled), no state file is touched, and at the end the index is put in time order with each map's runs renumbered 1..n (the snapshots' `run` follows). Repeating it changes nothing. The index is replaced atomically, and left alone if the service appended to it meanwhile (run it again) |
| `annotate MAP --began-at-home\|--not-at-home` | say whether the map began on the home marker, which the bus does not say |
| `serve [--sessions DIR \| --no-sessions]` | the service; it merges the keyframes of the logger's sessions in DIR (above) |

**The picture** follows the Map tab's default: +x down, +y right ("north up from home" for a map begun at the home marker
facing south), never mirrored; unknown cells grey, free white, occupied dark (weak cells paler), `stuck` cells red,
off-limits cells pink; the path through the stations in order (thin teal lines between stations the robot matched),
objects as their footprints with the label and confidence of the 40 most confident, the origin (a triangle when the
map began at home, else a cross), a scale bar and the axes.

**`compare`.** *Alignment* maps A's frame onto B's by a rigid turn and shift. When both maps began on the home marker
(`began_at_home`) their origins are the marker and nothing is searched (`home`). Otherwise it searches: A's wall cells
(occupancy of 1.0 log-odds or more) are turned in 2 degree steps and correlated against B's walls at 10 cm over every
overlap, the five best poses are refined at the cell size by minimising the mean distance from A's wall cells to B's
nearest wall cell, and the best is taken. Reported: the fit (mean distance in cells, capped at 6), an ambiguity (the best
fit over the best *different* pose; near 1 means a second pose is almost as good) and `confidence`, `low` when the fit is
poor or ambiguous. Limits: walls only, rigid only (no scale, no bending: a map that drifted agrees in part), a symmetric
room fits several ways, and maps of different places give a poor fit that `low` is there to say. The bus does not say
whether a map began at home: it is known for imported maps (the rover's manifest), for a map a go-home run parked on with
the marker in sight, and by `annotate`; for any other bus map, `compare` searches. *Agreement*: for each wall cell of
A the distance in cells to the nearest wall cell of B after alignment, and the share within 1, 2 and 5 cells, among the
cells where B knows the floor (those where it does not are counted apart, not as disagreement), and the same for B against
A. *Also*: the known area, free, occupied and free-next-to-unknown area of each and the known area in both; objects in
both (the same label, case apart, within 0.6 m after alignment), only in A, only in B; the runs and path driven (the
station-to-station length where there are no runs, as imported maps); stations; objects.

**Import.** `python -m robo.maps import ~/rover-data/maps` reads each map the rover saved (rover-bot
`docs/2026-12-06-stations-keyframes-saving.md`, `pi/slam/map_store.hpp`, `map_dir.hpp`), read only: the newest revision
whose manifest and tile CRCs check out. It takes the three layers (`occupancy`, `surface_gain`, `stuck`), the stations
(edges: `odometry` between consecutive stations, `match` from the manifest's accepted match lines), the home flag, the
off-limits rectangles, the save time and last pose, and writes a snapshot of kind `imported` with its picture and one
index line (`imported: true`, `end_reason: IMPORTED`, `station_path_m` the station-to-station length, `path_m` null).
It does not take what the saved map does not hold: the labelled objects, when it drove and why it stopped, the director,
the lab session (and none of the keyframe features and sweeps, which no comparison uses). A map imported twice is not
imported again without `--force`. A map the archive already holds from the bus is not imported at all (its runs, name
and objects are richer than the rover's saved copy, and importing used to overwrite its `map.json`). Imported and live
maps of the same id share a directory; "the newest snapshot" is by the time it shows, an imported one yielding to a bus one.
`import --revisions DIR` takes every saved revision (`rev-N`) of each map instead, each an `imported` snapshot of its own
with the rover's save time and `source.rover_revision_dir`, so a tool can ask for a particular revision
(`importer.revision_snapshots`: `rev-N` → snapshot). A map the archive lacks gets its newest revision as above first;
every other revision adds a snapshot marked `revision_only`: no index line, `map.json` untouched (also for a map the bus
gave), and never the map's newest snapshot while it has another, whatever its time, so the list, `latest` and compare
see the map as before (also when the bus's last snapshot is older than the rover's last save). A revision already there
is left alone (`--force` does not go with `--revisions`), and one that fails is reported and the rest go on. The `saved`
snapshots cannot stand in for these: they carry the grid's revision, not the rover's directory number, and are thinned.
The director's staging reads its revisions this way (director.md, "Evidence"). A snapshot's number is chosen and its
files written under a lock on the map's `.snap.lock` (flock), so an import and the running service never take the
same number.

**Things the mapper could publish that it does not** (follow-ups for rover-bot; the archive works without them):
`MapStatus` fields for whether the map began on the home marker (the manifest's `home` flag), for the mapper's own build
(the `roverslam` commit; `Info` has only roverd's), for a run id and its UTC start time (a late joiner then knows the run
exactly and a restart is no estimate) and for the map revision the status stands at (the archive waits 1.5 s for the last
tiles instead of for a revision).

## Opening a session

- `make history` opens the newest session; `python -m robo.logger.to_rerun --session DIR`
  converts one and opens the Rerun viewer; `--save out.rrd` writes the file only; `--live` streams the
  bus into a viewer (`--no-raw` drops the per-message text lines). Every plot and the state timeline show the same window
  on `source_time`, ending at the viewer's time cursor (`--window-s`, default 30 s), with their x axes linked to
  the global time. The time panel follows the newest data on that timeline, so the viewer opens at the newest
  data: a live view's plots scroll by themselves, and a recorded session opens at its end rather than playing
  from its start. Scrubbing or pausing in the viewer stops following. Each live
  view is a recording of its own (`live-<time>-<id>`) holding only what arrived after it opened. The viewer is
  the one installed with the SDK in the venv, before any other `rerun` on PATH.
- The console's History tab lists a robot's sessions, this machine's and the lab server's, and launches the same
  commands; a lab server's session is copied into the local cache first ([console.md](console.md#history)).
- In Python: `robo.logger.reader.iter_messages(dir)` yields `(key, log_time, publish_time, message)` in
  time order; `list_sessions(dir)` summarises a directory.

The Rerun recording has two timelines, `source_time` and `log_time`; per robot, one plot per actuator
(commanded, applied, measured), per sensor, per intent channel and for pack voltage, loop time and link
age; state timelines for mode, flags, control holder and actuator activity; a text pane for events,
stops, control changes and notes; a text pane for every bus message (filter by entity path, which is
the message type, or by level); and a "state at cursor" panel. A robot the lab tag service saw
([lab-tags.md](lab-tags.md)) also gets plots of its lab pose (`x_m` and `y_m`, and `yaw_deg` with a cross
where the pose is `ambiguous`), and the robot's text pane says when its poses become `calibrated: false` and
back. Beside the robots' tabs, the lab column shows the lab frame from above (x right, y up, a 0.1 m floor
grid): tag 20 as its 150 mm square with an arrow along +y, each robot's path so far as a line in its colour
(broken where no pose came for over a second, so a dropout shows as a gap, not a straight drive), its position and a 0.15 m heading arrow at the cursor, each lab camera where it was last located (on the
floor below it, its height in the label), and an orange note below tag 20 while the poses at the cursor are
uncalibrated (nominal intrinsics); then a state timeline of each camera's `located`, and per camera the tags
its frame at the cursor showed. The lab entities are under `/lab` and `/robots/<id>/lab`; a session without
lab messages has none of them and no lab column. The live view shows the same.
A robot that published its own pose or map ([interfaces.md §9](interfaces.md)) also gets plots of its `map_pose`
(`/robots/<id>/slam`), a state timeline of its pose state, and a view of its own map frame from above (a 0.5 m grid,
not the lab's frame): the occupancy grid as a textured quad redrawn per map revision (`stuck` cells red), its path so
far, the stations and edges as of the cursor, and the labelled objects' footprints. These are under `/map/<id>`.
`rerun bus.mcap` also loads the file directly, but only as raw decoded messages (no per-actuator plots).

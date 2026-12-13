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
| `video` | cameras record themselves; one entry per file `{robot, camera, path, start_ns, frames_path, end_ns, frames, format, timestamp_source, drops, active}` (empty until a camera reports; see Video; `robot` is `lab` for a bench camera) |
| `error` | set when writing failed |

## Gating

Activity: an `Intent` whose channel values changed (a held setpoint is not activity); a `State` whose mode is not
a resting one (`IDLE`, `NO_LINK`, `LOW_PACK`), or in which an actuator's commanded or applied value changed
since that robot's previous `State` (an actuator's `active` flag alone is not motion: roverd sets it on the pan servo
whenever the link is up); any `Stop`, `ControlRequest`, `Event` or `Note` (not the
logger's own), or `DirectorAnswer` (a question someone asked the director about the robot, [director.md](director.md#questions)). A robot's flight records (`FlightRecord`, [interfaces.md](interfaces.md) §13) are recorded like any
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
- `<robot>-<camera>-<n>.frames.csv`: `index,capture_ns,rx_ns,offset,length`, one row per frame. `capture_ns` is the
  camera's `X-Timestamp-Ns` (UTC ns, the telemetry clock; a bare `X-Timestamp`, such as rovercam's time of the frame's
  arrival there, is not a capture time and counts as none), `rx_ns` when the
  recorder received it, `offset`/`length` locate the JPEG in the `.mjpg`. Rows are flushed per frame, so a crash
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
the recorder's machine must reach it. Each recorder takes at most `--max-fps` (5) frames a second of the 15 the rover
sends. What Wi-Fi loses is lost: frames dropped on the way leave gaps in the frames file, and a broken connection is
reconnected into the same file and counted in `drops`. Recording on the robot and copying the files into the session
afterwards would survive a Wi-Fi gap, but needs a recorder and disk space on the Pi, a copy step at session end and
manifest paths on another host, and gains nothing on the clock.

Not yet run against the real rover (rover-bot#6).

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
  <robot>/<map_id>/snap-0007.png          its picture (not for interval snapshots; drawn on request)
```

**Snapshots.** The grid is assembled from `map/tiles` exactly as a console does (`robo.slam.MapMirror`), at the revision
the archive holds, cropped to the cells that are known (`x0`, `y0` and `shape` per layer in the `.json`; the array's `arr[j, i]` is cell
(x0+i, y0+j), which covers x in [x0+i, x0+i+1) * `cell_m`). Every file is written to a temporary name and renamed; a snapshot exists once its `.json` does. Kinds:

| kind | when | kept |
|---|---|---|
| `run_end` | 1.5 s after a run's end is announced (so the run's last tiles are in) | always |
| `new_map`, `load` | the robot moved to another map (a new map, or `MAP_COMMAND_LOAD_MAP`): the map it left | always |
| `shutdown` | the service stops: every map it holds | always |
| `interval` | every 3 minutes while the map changes (new revision, station, object or off-limits), the first 30 s after a map is seen | the newest 8 per map, of the older ones the first of each hour |
| `imported` | `python -m robo.maps import` | always |

A snapshot is written only when something changed since the last one of the map (except `run_end`). A map that never had a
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
| `replay --merge SESSION...` | the same into an archive that already holds runs, a running service included: a run the index has (same map, start within 30 s) is skipped, only run-end snapshots are written, map metadata is kept (blanks are filled), no state file is touched, and at the end the index is put in time order with each map's runs renumbered 1..n (the snapshots' `run` follows). Repeating it changes nothing. The index is replaced atomically, and left alone if the service appended to it meanwhile (run it again) |
| `annotate MAP --began-at-home\|--not-at-home` | say whether the map began on the home marker, which the bus does not say |
| `serve` | the service |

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

# Lab server

*The services the lab server runs for the lab (plan.md §2, Phase 7). The lab server is `mira` (LAN
`192.168.2.5`). Each service is a `systemd --user` unit of the `claw` user (lingering is on, so they run without a
login), templated in `lab/systemd/` and run from the main checkout `~/code/robo-control` and its venv, never from a
worktree.*

| Unit | Does | Docs |
|---|---|---|
| `robo-logger@robo.service` | records the lab bus into `~/lab-sessions/robo` | below |
| `robo-cam-relay.service`, `robo-bench-video@robo.service` | the bench cameras, recorded with the session | [recording.md](recording.md#bench-cameras-lab-server) |
| `robo-robot-video@robo.service` | the real robots' own cameras (the rover's mast camera), recorded with the session at their capture times | [recording.md](recording.md#real-robots-cameras) |
| `robo-labsim@robo.service` | simulated robots started on request, for consoles on other machines | [below](#simulator-service) |
| `robo-sessions@robo.service` | serves `~/lab-sessions/robo` to consoles on other machines, read-only, over the bus | [below](#session-service) |
| `robo-lab-tags@robo.service` | each robot's pose relative to the lab's reference tags, from the bench cameras, on `robo/lab/pose/<robot>` while the logger records | [lab-tags.md](lab-tags.md) |
| `robo-labeller@robo.service` | names what a robot's keyframes show with the lab server's own Ollama (`qwen3.5:ctx96k`) and publishes the objects on `robo/robot/<id>/map/objects`; listens on 7451 | [labeller.md](labeller.md) |
| `robo-director@robo.service` | the explore director: for a run with an external director, asks a local model (`qwen4:35b-a3b-nvfp4` on the Mac's Ollama by default) which frontier the rover drives to next and publishes `robo/robot/<id>/map/choice`; takes an operator's goal and hints from a console (`map/instruction`), publishes what it holds (`map/director`) and keeps them in `~/.local/state/robo-control/director-<ns>.json`; answers questions about what a robot and the lab cameras (`cameras.json`) see (`map/ask`, the answers on `map/answer`); listens on 7452 | [director.md](director.md) |
| `robo-keyframes@robo.service` | keeps a copy of each keyframe picture the rover announces and serves them, with the pulled maps' pictures, read-only on HTTP port 7453, for a console while the rover is off | [below](#keyframe-mirror) |
| `robo-maps@robo.service` | the map archive: keeps every map a robot builds (snapshots, stations, objects, its `Keyframe` messages, a session-index line per run, a picture of each run's end, a snapshot of each save) in `~/rover-data/map-archive` and serves it read-only on HTTP port 7454 | [below](#map-archive) |

**Install, or reinstall after a change to the code or the units**, as `claw` on the lab server:

```
cd ~/code/robo-control && git pull --ff-only && make lab-services
```

`make lab-services` (`tools/lab_services.py install`) fills in the paths, writes every unit into
`~/.config/systemd/user/`, enables them and restarts them. `tools/lab_services.py status` shows them;
`uninstall` stops, disables and removes them (recorded sessions stay). Each unit rebuilds the message classes
before it starts (`make proto`), so after a pull `systemctl --user restart <unit>` is enough.
Logs: `journalctl --user -u <unit>`.

**The lab server's Python environment is never installed by a pull.** `make lab-services` and the units do not
run `make venv`. When a pull changes `requirements.txt`, the change first gets a dependency review (a fresh Opus
subagent; the records and the gate's list of reviewed `requirements.txt` checksums are in `~/code/claude-runs`), and
anything the review says to install comes from its hash-pinned file (`uv pip install --no-deps --require-hashes
--only-binary :all: -r`, as [lab-tags.md](lab-tags.md) does for OpenCV). After such a pull, `touch .venv/.stamp`, so
that no other target (`make console`, `make generated`) takes the file's new date for a reason to install from it. The
generated message classes need a `protobuf` package no older than the `protoc` in `~/.local/bin`: `make proto` checks
it and, when it fails, keeps the classes it had. Move `protoc` up only after a reviewed `protobuf` that new is
installed.

**Native libraries off the default path.** The simulator service builds a robot's programs on a simulator's first
start (`make robo-control`). They link zenoh-c, zenoh-cpp, protobuf and OpenCV. Where those are not on the default
path, `~/.config/robo-control/lab.env` (read by every unit) must set `CMAKE_PREFIX_PATH` to the prefix that holds
them. On mira it is `CMAKE_PREFIX_PATH=/home/claw/.local/opt/robo-native`. Without it the build fails, and the
service's error says `make robo-control` failed, that `CMAKE_PREFIX_PATH` is not set (or which prefix it is), and
that `lab.env` is where it goes. Restart the unit after editing the file.

## Keyframe mirror

The rover serves a keyframe's JPEG from its own HTTP server, and the rover is on only during floor sessions. The
mirror keeps the pictures so the console's Map tab can show them when it is off ([console.md](console.md)).

| | |
|---|---|
| command | `.venv/bin/python -m robo.keyframes` (unit `lab/systemd/robo-keyframes@.service`, instance = the bus namespace) |
| follows | `<ns>/robot/*/map/keyframe`; each keyframe's `image_url` (only `http(s)://host/keyframes/<digits>.jpg`, no redirects) is fetched as it is announced. A failed fetch is tried again over the rover's ring of 180 s (1, 2, 4, 8, 15 s apart, then every 30 s, 11 tries), on a timetable that holds no worker, so a Wi-Fi gap shorter than the ring costs no picture; then it is given up and logged. Only a whole JPEG (markers and Pillow's read) is kept; a keyframe already held, here or in a pulled map, is not fetched again. Also `<ns>/robot/*/map/status`, for the map the robot is on: the rover serves only that map's pictures, under ids every map reuses, so no keyframe of another map is fetched (it would be the wrong picture) |
| catch-up | every 20 s it asks the map archive (`ROBO_KEYFRAME_ARCHIVE_URL`, default `http://127.0.0.1:7454`, `none` turns it off) for the keyframes of the maps it heard the robot on in the last 24 h (`/maps/<robot>/<map_id>/keyframes.json`), and fetches those it lacks while the robot's status, at most 10 s old, names that map: the announcements lost in a gap that the logger caught up, and any the mirror was not running for. It and the asking below queue at most 40 of one robot's pictures a pass of 20 s between them, less those still in flight (2 a second: a map of 600 takes 5 minutes, longer on a slow link); announced keyframes do not wait for that. A keyframe given up after its tries is asked again 5 minutes later. `/health`'s `catchup` gives, per map, the archive's count, the store's, the missing, the gone and a `state` (`complete`, `fetching`, or `waiting: ...` with the reason: the robot is on another map, or not heard); the log says how a catch-up goes (when its state changes, else at most once a minute) and when the robot leaves a map with pictures missing. A keyframe the rover answers 404 for twice while on its map is gone for good: logged as such and not asked again |
| asks the rover | a map the rover loaded or joined has keyframes nobody announced under its id, so the archive lacks them too. The follower reads `<ns>/robot/*/map/stations`: when the graph names keyframes it neither holds nor waits for, and the robot's status names that map, it queries `map/keyframe` for all of the map's ([interfaces.md](interfaces.md) §9), at most every 5 minutes, and fetches the missing pictures at the catch-up's pace (above). `/health`'s `catchup.asked_of_rover` gives, per map, the ids named, missing and still to fetch. A mapper from before the query answers nothing: logged once, and everything else goes on |
| store | `~/rover-data/keyframe-mirror/<robot>/<map_id>/<keyframe_id>.jpg` (`ROBO_KEYFRAME_STORE`), written to a temporary file and renamed, a good file never overwritten. Capped at 5 GB (`ROBO_KEYFRAME_CAP_GB`): over it, whole maps are dropped, the one whose newest picture is oldest first, never the one being written, each with a line in the log |
| also serves | the maps pulled by `make pull-maps` in rover-bot, `~/rover-data/maps/<map_id>/objects/kf-<id, 6 digits>.jpg` (`ROBO_KEYFRAME_MAPS`), read-only, as the second place to look: every map pulled so far works with no import. It is a copy of the rover's own files, the fallback until `pull-maps` goes (rover-bot#163 step 10), and a picture served from it says so: the response header `X-Keyframe-Source: pulled-map` (`mirror` for the store's), `/health`'s `pulled_maps` (served, per map), and a log line for the first of each map |
| HTTP | `0.0.0.0:7453` (`ROBO_KEYFRAME_PORT`): `GET`/`HEAD /keyframes/<robot>/<map_id>/<id>.jpg`, `/keyframes/<robot>/<map_id>/index.json` (`{robot, map_id, count, keyframes: [ids]}`), `/health` |
| bus | peer, multicast scouting like the other units; it subscribes, asks the one query above and publishes nothing |

The HTTP side is on the LAN and answers only those URL shapes. The path is matched whole as received: robot and map id
are 1 to 64 of letters, digits, `-` and `_` (a letter or digit first, so no `.`), the keyframe id 1 to 9 ASCII digits;
no query, no `%` escape (so no encoded slash), no directory listing. A file is opened without following a symlink at
any step below its root and only if it is a regular file of at most 8 MiB, so nothing outside the store and the maps
can be reached. Other methods get 405, a path over 200 characters 414, a client that stalls 10 s is cut off, and past 32
connections at once new ones are dropped. `tests/test_keyframes_mirror.py` has a test for each refusal. Not covered: a
keyframe whose picture was missing when the robot left its map, and whose map the robot never loads again nor is pulled,
has no copy (the health says `waiting` for it); a keyframe whose announcement fell in a hole the logger could not fill
(the session's `holes`) is not in the archive either, so the mirror never learns of it; a picture is kept only as the
rover gave it (nothing is re-encoded).

## Map archive

Every map a robot builds is kept on the lab server, with what is needed to compare maps across sessions (robo-control#137:
the lab keeps the record, nothing is copied off a robot). What it holds, the files and the commands are in
[recording.md](recording.md#map-archive).

| | |
|---|---|
| command | `.venv/bin/python -m robo.maps serve` (unit `lab/systemd/robo-maps@.service`, instance = the bus namespace) |
| follows | `<ns>/robot/*/{map/tiles, map/stations, map/objects, map/object_edits (the labeller's operator edits, kept in each snapshot's meta as `object_edits`), map/keyframe (each map's `keyframes.jsonl`), map/status, map/director, pose, info}` and `<ns>/session/state`, for every robot (`--robot ID`, repeatable, limits it). It publishes nothing and asks nothing of a robot: no query goes to the rover |
| sessions | reads the logger service's sessions, `~/lab-sessions/<ns>` (`ROBO_MAPS_SESSIONS`, `--no-sessions` turns it off), every 15 s, and adds the `map/keyframe` messages the archive lacks: those the logger caught up after a gap, a pass after it did, and the rest once the session is finalised ([recording.md](recording.md#map-archive), "Keyframes the bus lost"). It only reads them; `<archive>/_sessions.json` says what was merged |
| archive | `~/rover-data/map-archive/<robot>/<map_id>/` and `<robot>/sessions.jsonl` (`ROBO_MAPS_DIR`); written to a temporary file and renamed. Nothing is deleted but thinned interval and saved snapshots; the data is a few hundred KB per snapshot of a house-sized map |
| settings | `ROBO_MAPS_PORT` (7454), `ROBO_MAPS_INTERVAL_S` (180, an interval snapshot at most this often, and only if the map changed), `ROBO_MAPS_HOST` (0.0.0.0), `ROBO_MAPS_SESSIONS` (`~/lab-sessions/<ns>`); `~/.config/robo-control/maps-<ns>.env` |
| HTTP | `0.0.0.0:7454`, `GET`/`HEAD` only: `/health`, `/maps.json` (one summary per map), `/sessions.json` and `/sessions.jsonl` (every index line), `/maps/<robot>/<map_id>/index.json`, `/maps/<robot>/<map_id>/<n>.json`, `.png`, `.npz` (`<n>` = a snapshot's number or `latest`), `/maps/<robot>/<map_id>/keyframes.json` (`{robot, map_id, count, keyframes: [the Keyframe lines]}`) |
| bus | peer, multicast scouting like the other units; subscribes only |

Why a service of its own and not part of the keyframe mirror: the mirror is a store of pictures with a size cap that drops
the oldest maps; the archive is the record and is never capped or dropped. They fail and restart separately, and the
archive needs the session, director and adapter state the mirror has no use for. A map's keyframe pictures stay in the
mirror, by the same robot and map id (`http://mira:7453/keyframes/<robot>/<map_id>/<id>.jpg`); a snapshot's stations list
the keyframe ids each took.

The HTTP side has the keyframe mirror's discipline: the path is matched whole against the shapes above (names 1 to 64 of
letters, digits, `-`, `_`, a letter or digit first; no query, no `%`, no directory listing), other methods get 405,
a path over 200 characters 414, a client that stalls 10 s is cut off, and past 16 connections at once new ones are
dropped. `tests/test_maps_archive.py` has a test for the refusals.

## Logger service

One logger, always running, records the lab's bus namespace; a launcher that finds it on its bus starts no logger
of its own ([recording.md](recording.md#the-lab-logger-service)).

| | |
|---|---|
| command | `.venv/bin/python -m robo.logger --service --dir ~/lab-sessions/robo` |
| sessions | `~/lab-sessions/<namespace>/<session>/` on the lab server's root disk; nothing deletes them |
| bus | `ROBO_NS=robo`, peer mode, multicast scouting on, listening on `tcp/[::]:7448` |
| publishes | `robo/session/state` (1 Hz) and, when a write fails, a `session/note`; never a command |
| check | `python -m robo.logger.service` (from any machine on the bus): one JSON line and exit 0 when it answers, exit 3 when not |

A restart finalises the open session; the next activity starts a new one. Each manifest records the commit the
logger ran from (`schema.git_commit`) and which logger wrote it (`logger: {host, pid, service}`).

A Zenoh link to a robot that stays up but routes nothing (robo-control#192) needs no restart. The logger reopens its
own Zenoh session after 30 s of silence from a robot that is still its peer, and fills the hole from the robot's ring
([recording.md](recording.md#a-link-that-routes-nothing)). The journal says so:
`journalctl --user -u robo-logger@robo | grep -E 'routes nothing|reopened|heard again'`.

**Another namespace** (a development or test bus): `systemctl --user start robo-logger@<ns>` once
`~/.config/robo-control/logger-<ns>.env` holds `ROBO_ZENOH_LISTEN=tcp/[::]:0` (the lab instance owns 7448). It
writes `~/lab-sessions/<ns>`. Stop it with `systemctl --user stop robo-logger@<ns>`.

### Reaching it from another machine

A console on the lab network (the Mac) needs nothing configured. Its launcher and the service find each other by
Zenoh multicast scouting (UDP `224.0.0.224:7446`) and link directly over TCP; the service links to every robot's
adapter the same way. To check from that machine, in its main checkout:

```
PYTHONPATH=.:build/gen/py .venv/bin/python -m robo.logger.service     # {"host": "mira", ...}, exit 0
```

Where multicast does not get through (another subnet, a VPN), give the service's endpoint too:
`ROBO_ZENOH_CONNECT=tcp/192.168.2.5:7448 make console ROBOT=rover SIM=0`; Zenoh's gossip then links the console to
the robots the service knows.

**Firewall.** The lab server's host firewall is off (`ufw` disabled, no `nftables` service; Docker's rules only
cover forwarded traffic), so TCP 7448 and UDP 7446 need nothing opened. If a firewall is ever turned on, both must
be allowed from the lab LAN: `sudo ufw allow from 192.168.2.0/24 to any port 7448 proto tcp` and the same for
`port 7446 proto udp`.

## Simulator service

Starts a robot's simulated stack on the lab server when a console (or anyone on the lab bus) asks, and lists the
ones it runs; the contract is [interfaces.md §7](interfaces.md#7-lab-simulators).

| | |
|---|---|
| command | `.venv/bin/python -m robo.labsim.service --max 3` |
| bus | `ROBO_NS=robo`, peer mode, multicast scouting on, listening on `tcp/[::]:7449`; answers `robo/lab/simulators/request`, publishes `robo/lab/simulators` |
| simulators | each in namespace `robo_labsim<k>`, scouting off, its adapter and its twin's camera streams on free ports of every interface; at most 3; the whole robot (the rover's: twin in the lab room with the home triangle, `roverd`, `roverslam` with its keyframes), and the twin renders its cameras (see Cost) |
| labeller | `--labeller` (the unit has it): each simulator has a labeller of its own on its bus (`robo.launch --labeller`), which asks the lab server's Ollama, with the lab labeller's model, about the simulated mapper's keyframes and puts the objects on the simulated map ([labeller.md](labeller.md#simulators)); the lab labeller service follows the lab bus only |
| limits | the unit's `MemoryMax=8G`, `TasksMax=1024`, `CPUWeight=50`, `Nice=5` bound the service and all its simulators together |
| sessions | a simulator's own logger records into `~/lab-sessions/robo_labsim<k>` |
| check | `python -m robo.labsim list` (from any machine on the bus): exit 0 and the list when it answers, exit 3 when not |

From a machine on the lab network, in its main checkout:

```
PYTHONPATH=.:build/gen/py .venv/bin/python -m robo.labsim start rover    # rover-sim1: ... adapter at tcp/192.168.2.5:<port>
PYTHONPATH=.:build/gen/py .venv/bin/python -m robo.labsim list
env $(PYTHONPATH=.:build/gen/py .venv/bin/python -m robo.labsim env rover-sim1) \
    PYTHONPATH=.:build/gen/py .venv/bin/python -m robo.console --robot rover --description ../rover-cam/robo/robot.json
PYTHONPATH=.:build/gen/py .venv/bin/python -m robo.labsim stop rover-sim1
```

**Cost, and the limit.** A simulator is the robot's whole recipe: for the rover the twin (MuJoCo, rendering on the CPU with Mesa
llvmpipe: `MUJOCO_GL=egl`, which the twin picks on Linux), `roverd` and `roverslam`. The twin renders a camera only while
something reads its stream: the mast, which `roverslam` reads, always; the overview while a console watches it. Measured on the lab
server (32 cores) on 2026-12-11 with `tools/sim_cost.py`: each simulator with a console attached (both cameras read) and Explore running
for 90 s, other work (gates, other builders' simulators) running beside it:

| simulators | CPU, all of them (cores) | per simulator: twin / `roverslam` / `roverd` | frames per second, each camera | simulated time per wall time | machine load (1 min mean) |
|---|---|---|---|---|---|
| 1 | 0.17 | 0.12 / 0.04 / 0.00 | 14.9 | 1.00 (lowest second 0.99) | 22.5 |
| 2 | 0.33 | 0.12 / 0.04 / 0.00 | 14.9 | 1.00 (lowest second 0.97) | 8.8 |

The mapper's keyframes (robo-control#153) cost little: on 2026-12-14, one simulator exploring for 90 s (machine load 14 to 16)
had `roverslam` at 0.07 cores with keyframes and 0.06 without (`tools/sim_cost.py --sims 1 --seconds 90`, and
`--extra mapper=--no-keyframes`), the whole simulator at 0.21 and 0.17 cores (the twin's share varies by that much between
runs), and both cameras at 14.9 frames a second. A simulator's labeller is one more Python process that waits on the bus;
the model's work is on the lab server's Ollama, as for the lab labeller ([labeller.md](labeller.md#the-gpu)).

The memory of one is about 0.3 GB (twin 216 MB, `roverslam` 53 MB, `roverd` 15 MB, the launcher 30 MB, from `top`). So the cost
is linear and small, and every simulator ran in real time while the machine was busy with other work. The service stays at
`--max 3` (extrapolated, not measured: about 0.5 cores and 1 GB, far inside the unit's `MemoryMax=8G`; `Nice=5` and
`CPUWeight=50` keep the gates and the night's training first). Three were not run at once, and neither was a simulator with
`--video` (the logger recording both cameras: docs/recording.md). A simulator nobody is attached to still renders the mast, for the mapper,
(`top` on one idle simulator: twin 0.08 and `roverslam` 0.05 cores). A console on another machine reads the camera
streams at the lab server's address, which its window takes from the adapter endpoint it connected to (the twin's streams listen
on every interface, `--listen-all`). `tools/sim_cost.py` repeats the measurement (`--sims 1 2 3`) on a machine that is quiet enough to say what the
simulators alone cost.

Where multicast does not get through, add `--connect tcp/192.168.2.5:7449`; a console's New Connection dialog
reaches it there with `ROBO_LAB_SERVER=tcp/192.168.2.5:7449,tcp/192.168.2.5:7450` (the session service's port
too, for the History tab) or its Setup tab's **Lab server** field ([console.md](console.md#robot-connection)). The service builds the robot in its
repo beside the main checkout (`make robo-control`) before each start, so a start takes a few seconds more after
a pull. A restart of the unit stops every simulator. Its log (`journalctl --user -u robo-labsim@robo`) names who
started and stopped each one.

## Session service

Serves the logger service's sessions to consoles on other machines: the index, and each session's files in pieces,
which a console copies into a local cache when it opens a session; the contract is
[interfaces.md §8](interfaces.md#8-lab-sessions).

| | |
|---|---|
| command | `.venv/bin/python -m robo.labsessions.service --dir ~/lab-sessions/robo` |
| bus | `ROBO_NS=robo`, peer mode, multicast scouting on, listening on `tcp/[::]:7450`; answers `robo/lab/sessions/request`, publishes nothing |
| reads | `~/lab-sessions/robo` only; it never writes there |
| limits | `Nice=10`, the lowest best-effort I/O priority, `MemoryMax=1G`: copying a session out does not slow the logger |
| check | `python -m robo.labsessions list` (from any machine on the bus): the sessions, exit 0; exit 3 when no service answers |

From a machine on the lab network, in its main checkout:

```
PYTHONPATH=.:build/gen/py .venv/bin/python -m robo.labsessions list
PYTHONPATH=.:build/gen/py .venv/bin/python -m robo.labsessions fetch 20261129-224747Z-rover            # manifest + bus.mcap
PYTHONPATH=.:build/gen/py .venv/bin/python -m robo.labsessions fetch 20261129-224747Z-rover --video    # and the video
PYTHONPATH=.:build/gen/py .venv/bin/python -m robo.labsessions open 20261129-224747Z-rover             # fetch, then Rerun
```

Where multicast does not get through, add `--connect tcp/192.168.2.5:7450` (or the lab server's Tailscale address);
a console's History tab reaches it there through the same `ROBO_LAB_SERVER` or **Lab server** setting as New
Connection, with both ports ([console.md](console.md#history)).
Fetched sessions land in `~/robo-sessions/lab/robo/<session>/` (`--cache`, `$ROBO_LAB_SESSIONS_CACHE`); nothing
deletes them, and deleting one only means the next open copies it again.

**Why the bus, and copy on open.** A console already reaches the lab server over the bus (scouting, or one
`ROBO_ZENOH_CONNECT` endpoint over Tailscale), so serving sessions there needs no new credentials, account, port
rule, mount or dependency, works for any console on the lab bus whether or not its user has a login on the lab
server, and is tested on the wire in the gate like every other service. The other ways were weighed: a read-only
SMB/NFS mount needs root on both machines and stalls the console when the network drops; rsync over SSH needs each
console's user to have an account on the lab server and an SSH key the console process can use, and cannot be
tested in the gate's sandbox. Copying on open, not mirroring: an hour of bench video is about 5 GB, so a console
fetches a session's manifest and `bus.mcap` (a few MB) to open it and the video only when it is wanted. The
service is separate from the logger so that serving a large copy never competes with recording. Over the LAN a
fetch runs at the link's speed (4 pieces of 1 MiB in flight); over Tailscale, at what the tunnel gives.

A session can still be copied by hand by anyone with a login on the lab server (the session files are readable
by every user there): `rsync -a mira:/home/claw/lab-sessions/robo/<session> ~/robo-sessions/`.

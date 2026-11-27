# Recording

The logger (`python -m robo.logger`, `make logger`) subscribes to `<ns>/**` and writes one directory per
session under `--dir`, else `$ROBO_SESSIONS_DIR`, else `~/robo-sessions`:

```
<YYYYMMDD-HHMMSSZ>-<robots>/
  bus.mcap        every recorded message, Protobuf schemas embedded
  manifest.json   what the session is, rewritten every 2 s and finalised on exit
```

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
| `notes` | `[{time_utc, author, text}]` from `<ns>/session/note` (the logger's own failure notes excluded) |
| `robots` | per robot id: `kind`, `firmware_version`, `adapter_version`, `description_commit`, `simulated`, `cameras`, `limits` from its latest `Info` |
| `schema` | `git_commit` of the checkout the logger runs from, `schemas_dirty`, `proto_sha256` of `robo_v1.proto` |
| `clock` | logger host sync state at start and now; each robot's last `Header.synced` |
| `segments` | `[{start_utc, end_utc, start_ns, end_ns}]` recorded intervals |
| `messages`, `bytes`, `topics`, `dropped_messages` | counts (drops = logger queue overflow) |
| `video` | cameras record themselves; one entry per file `{robot, camera, path, start_ns, frames_path}` (empty until cameras report) |
| `error` | set when writing failed |

## Gating

Activity: an `Intent` whose channel values changed (a held setpoint is not activity); a `State` whose mode is not
`IDLE`/`NO_LINK` or with an active actuator; any `Stop`, `ControlRequest`, `Event` or `Note` (not the
logger's own). While idle nothing is written, but the last `--preroll-s` (5 s) of all messages are held
in memory and written ahead of the first activity. `--idle-s` (180 s) without activity closes the
segment and flushes; the next activity opens a new segment in the same session. While paused, `Info`
and `ControlState` are still written at most every 10 s. After `--session-gap-s` (1800 s) idle the
session is finalised and the next activity starts a new one.

`<ns>/session/state` (`SessionState`) is published every second. A write error (disk full) stops
recording, is printed to stderr, written to the manifest, and announced as a `Note` by author
`logger`; the process keeps running and retries at the next activity after 10 s.

## Opening a session

- `make history` opens the newest session; `python -m robo.logger.to_rerun --session DIR`
  converts one and opens the Rerun viewer; `--save out.rrd` writes the file only; `--live` streams the
  bus into a viewer (`--no-raw` drops the per-message text lines). Every plot and the state timeline show the same window
  relative to the viewer's time cursor on `source_time` (`--window-s`, default 30 s of history before the
  cursor; a recorded session also shows a sixth of that after it), with their x axes linked to the global
  time. In `--live` the time panel is set to follow the newest data, so the plots scroll by themselves.
- The console's History tab lists a robot's sessions and launches the same commands.
- In Python: `robo.logger.reader.iter_messages(dir)` yields `(key, log_time, publish_time, message)` in
  time order; `list_sessions(dir)` summarises a directory.

The Rerun recording has two timelines, `source_time` and `log_time`; per robot, one plot per actuator
(commanded, applied, measured), per sensor, per intent channel and for pack voltage, loop time and link
age; state timelines for mode, flags, control holder and actuator activity; a text pane for events,
stops, control changes and notes; a text pane for every bus message (filter by entity path, which is
the message type, or by level); and a "state at cursor" panel.
`rerun bus.mcap` also loads the file directly, but only as raw decoded messages (no per-actuator plots).

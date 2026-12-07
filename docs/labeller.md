# Labeller

*Objects the rover meets appear on its map with names, from a vision model that runs on the lab server (robo-control#99;
the design is rover-bot `docs/slam.md`, "Labels"). It runs on the lab server, never on the Pi, never in the cloud: the
labeller refuses a model whose name ends in `:cloud` or `-cloud` and an endpoint on ollama.com, and sends nothing
beyond the Ollama endpoint it is given.*

`python -m robo.labeller` (`make labeller`; the unit `robo-labeller@robo`, [lab-server.md](lab-server.md)) follows
`<ns>/robot/<id>/map/keyframe` and `map/tiles` of every robot (`--robot ID` limits it), and for each keyframe:

1. fetches the JPEG at `image_url` (HTTP or HTTPS only);
2. asks the model for the objects in it, with boxes (one request at a time);
3. keeps the objects worth keeping (reply handling, below);
4. places each box on the map (placement, below);
5. merges the sightings into objects with stable ids (merging, below);
6. publishes the whole list as `MapObjects` on `<ns>/robot/<id>/map/objects`, on change and every 30 s.

## Settings

| | default | |
|---|---|---|
| `--host`, `$OLLAMA_HOST` | `http://127.0.0.1:11434` | the Ollama endpoint (`mira`, `host:port` and URLs are read) |
| `--model`, `$ROBO_LABELLER_MODEL` | `qwen3.5:ctx96k` | chosen by the benchmark of 2026-12-06 |
| `--num-ctx`, `$ROBO_LABELLER_NUM_CTX` | 8192 | the context window asked of Ollama; see "The GPU" |
| `--keep-alive` | `2m` | how long Ollama keeps the model on the GPU after the last frame |
| `--queue` | 8 | keyframes kept waiting |
| `--robot` | every robot | |

The request is the benchmark's: full-size frame, thinking off, structured output (`reply.SCHEMA`), temperature 0, seed
42, at most 1500 tokens, boxes as `[x1, y1, x2, y2]` in 0..1000 of the width and height. The vocabulary is open. Nothing
else on the machine's network is needed.

## Reply handling

`robo/labeller/reply.py`. From each reply: complete objects are used even when the reply was cut off or looped (the
benchmark's `qwen3-vl:8b` replies ran into the token cap repeating one box 30 times); an exact duplicate box is dropped
whatever its label; a box over 70 % of the frame, a box outside the frame by more than 2 %, a box with an edge under
0.5 %, and a label whose last word is floor, wall, carpet, ceiling, ground, room, scene, background, baseboard or the
like are refused; at most 24 objects a frame. Each refusal is counted by reason in the status.

## Placement

`robo/labeller/placement.py`, pure functions; its docstring has the formulae. In short:

- **Bearing** of the box's centre column from the keyframe's camera model, scaled to the JPEG's own size, with the
  pan and the pose: `phi = yaw + pan - atan2(right, forward)`.
- **Distance** from where the box's bottom edge meets the floor: `s = camera height / down`, `r = s * hypot(forward,
  right)`, with the camera's height and pitch; used when the bottom edge is at least 5 % of the image height below the
  horizon and r is at most 6 m. Its error grows as `r^2 / (fy h)` per pixel: about 0.12 m (one sigma) at 1 m and 0.7 m at
  2.4 m for the rover's camera, most of it from the 1 degree allowed for the tilt being a ruler's measurement. The
  placement's real error was far inside that in the synthetic tests; the stated sigma is for a real, uncalibrated rover.
- **Checked against the map**: with occupancy tiles, the first occupied cell along the bearing within
  `max(2.5 sigma, 0.10 m)` of that distance replaces it (source `floor+map`, 0.06 m).
- **Objects that do not reach the floor** go to the first occupied cell along the bearing (source `map-ray`, 0.2 m plus
  5 % of the range); with no map, or no occupied cell, they are not placed and are counted (`unplaced`).
- The footprint is as deep as the box is wide (at most 0.6 m); the position is its centre, half the depth behind the front
  face; `size_x_m` is the depth along the bearing (`yaw_rad` is the bearing), `size_y_m` the width. `height_m` is the top
  edge's height when the floor distance was used, else 0.

Tested on synthetic geometry (`tests/test_labeller_placement.py`): a 0.3 m block at 0.6 to 2.2 m, pans of +-0.7 rad,
three poses, level and 6 degrees down, comes back within 0.08 m from the floor alone and within 0.05 m with the map.
The pose and the camera's height and tilt are taken as exact; the rover's are a ruler's measurement (rover-bot#39).
A keyframe's pose is the one it was taken at: a later correction of the station graph does not move objects already
placed.

## Merging

`robo/labeller/merge.py`. A sighting becomes part of the nearest compatible object within a gate (0.3 m, more where
the positions are uncertain, at most 1.2 m); otherwise it is a new object. Position and size are inverse-variance
averages.

**Names are reconciled without a model.** Labels vary between frames ("box", "cardboard box", "boxes", "carton"). Two are
compatible when, with each word singular and articles dropped, their last words are the same (carton and crate count as
box, tub, bucket, basket, tote and container as bin, table as desk, cupboard as cabinet) or the words of one are among
the words of the other. Compatible labels near each other are one object; the same words, or different ones, at
one place that are not compatible stay two objects. The object is called what it has most often been called (the
longer on a tie). The status counts how often the rule fired (`names_reconciled`: merged under a differently written
name) beside `names_exact`.

**Confidence** is `1 - 0.6^n`, with `n` the sightings less half a miss: 0.40, 0.64, 0.78 ... A miss is a keyframe that
should have shown the object (inside its field of view, within 6 m, not hidden behind an occupied cell nearer by more than
0.35 m, and the model's list complete: not cut off) and did not name it. Under 0.15 an object is not published; it keeps
its id and comes back with it if it is seen again. **Ids** rise from 1 within a map, are never reused and never change; a
new `map_id` starts a new set.

## Failures and the queue

One request is in flight. Keyframes that arrive meanwhile queue up to `--queue`; beyond it the oldest waiting one is
dropped and counted (`dropped_queue`). If the model or its endpoint fails (unreachable, a status other than 200, a reply
that is not Ollama's, a timeout), the service does not crash: the status says `failing` with the error, a `session/note`
from `labeller` says so once, the same keyframe is asked again after 2, 4, 8 ... 60 s, and a second note says when the
model answers again. A keyframe whose JPEG cannot be fetched is dropped after three tries (`dropped_image`); one that
has waited more than 15 minutes is dropped (`dropped_stale`); one without a usable camera or `image_url` is refused
(`bad_keyframes`).

The status (a JSON line in the journal every minute and on a change of state; `Labeller.status()`) has the state
(`idle`, `working`, `failing`), the queue length, the last error, the counts (`received`, `labelled`, `dropped_*`,
`model_failures`, `truncated_replies`, `malformed_replies`, `unplaced`, `placed_floor`, `placed_floor+map`,
`placed_map-ray`, `objects_seen`), the refusals by reason, the median seconds a request took, the number of objects and
the two name counts. There is no schema message for it: robo-control's schema has none for services, and this is not
worth one yet.

## The GPU

The card is shared (the camera watcher's `qwen2.5vl`, the night's training). `qwen3.5:ctx96k` bakes in a context of
98304 and holds 8.5 GB at it. The labeller's prompts are short (about 550 tokens with the image, and a reply is capped
at 1500), so it asks Ollama for a smaller context. Measured on the lab server on 2026-12-06 with the benchmark's 15
frames through the service (`tests/test_labeller_live.py`, nothing else on the GPU):

| `num_ctx` | GPU memory held by the model | seconds a frame (median, 14 after the first) | replies identical to the 98304 benchmark's |
|---|---|---|---|
| 8192 | 6.7 GB (6668 MiB) | 3.9 | 15 of 15 |
| 16384 | 6.8 GB (6820 MiB) | 4.3 | 15 of 15 |
| 98304 (baked in) | 8.5 GB (8481 MiB) | 3.9 | 15 of 15 (the same replies) |

The weights are most of it (5.6 GB) and the cache grows slowly (150 MiB from 8192 to 16384), so a smaller context buys
almost nothing and was not tried. The setting is **8192**: the smallest of those tried that leaves every answer
unchanged. If another client has loaded the model at its own context, Ollama reloads it at 8192 for the labeller's first
request, a few seconds. The camera watcher's `qwen2.5vl` (6.5 GB) is left alone, but the two do not fit the 12 GB card
together (6.7 + 6.5 GB), so Ollama unloads one to load the other whenever both are asked for: each then pays a reload
of about 3 s. The labeller's `keep_alive` of two minutes keeps its model off the card when no keyframe has come.

When the labeller stops, it unloads its own model (`keep_alive 0`) and nothing else. While it runs, the model leaves the
GPU two minutes after the last frame.

## What the labeller needs from a keyframe message

For the sender of `robot/<id>/map/keyframe` (rover-bot's `roverslam`, which publishes no keyframes yet). The message is
the schema's `Keyframe`; this is what each field must be.

| field | needed |
|---|---|
| `map_id` | non-empty, the frame the poses and tiles are in; constant while the map's frame is. A new id is a new map: the labeller drops its objects. The same id on `map/tiles`. |
| `id` | rising within the map, never reused: objects list the ids they were seen in (`keyframe_ids`). |
| `pose` | the robot's map-frame pose (x, y in m, yaw in rad, counter-clockwise) at the exposure, as it was then. |
| `pan_rad` | the head's pan relative to the body, counter-clockwise, 0 = straight ahead, at the exposure. |
| `capture_ns`, `capture_clock` | the exposure start, on UTC (or unspecified, read as UTC). `BOOT` is read as unusable and the labeller's own clock is used instead. |
| `camera.width`, `height` | the size the intrinsics are for (the rover: 648 x 486). The JPEG may be another size of the same shape: the intrinsics are scaled by its real size. |
| `camera.fx`, `fy`, `cx`, `cy` | pinhole, in pixels at that size; positive focal lengths. The rover: fx = fy = 632, cx = 324, cy = 243. Lens distortion (`distortion*`) is ignored: the image should be rectified or the distortion small. |
| `camera.mount_x_m` | the optical centre forward of the robot's origin, at pan 0; the head's pan axis is taken to pass through it. |
| `camera.mount_height_m` | the optical centre above the floor, positive. The rover: 0.165. |
| `camera.mount_pitch_rad` | the camera's pitch below the horizontal, positive down, at pan 0 and level body (a roll or pitch of the body is not corrected). The rover: 0. |
| `image_url` | an `http://` or `https://` URL a GET of which returns the **full-size** JPEG of that exposure (half size finds fewer objects, measured), at most 8 MiB, reachable from the lab server (a name that the lab server resolves; `rover.local` must), and kept for as long as a keyframe may wait: up to 15 minutes. Three tries about 5 s apart are made. |
| `map_revision` | the map revision the pose was in; used as `MapObjects.revision` when the labeller holds no tiles of that map. |
| `station_id`, `header` | not used. |

Rate and quality: a few keyframes a minute (the model takes about 4 s each; more than 8 waiting and the oldest is
dropped). A frame taken with the head still: a motion-blurred frame is named worse. A keyframe is worth sending when it
shows floor to the horizon, since the distance of an object comes from where it meets the floor.

The occupancy layer of `map/tiles` (as `MapMirror` reads it) lets the labeller check distances and place what does not
touch the floor; without tiles placement is from the floor alone.

## Installing the unit

On the lab server as `claw`, in the main checkout, once this has landed:

```
cd ~/code/robo-control && git pull --ff-only && make proto
tools/lab_services.py render /tmp/lab-units                 # the filled-in units; nothing is installed
cp /tmp/lab-units/robo-labeller@.service ~/.config/systemd/user/
systemctl --user daemon-reload && systemctl --user enable --now robo-labeller@robo
journalctl --user -u robo-labeller@robo -f                  # "labeller: following ..." then a status line a minute
```

`make lab-services` installs this one together with every other lab unit and restarts them all, the logger service
included, which ends the open session; the lines above add only the labeller. Needed: Ollama on `127.0.0.1:11434` with
`qwen3.5:ctx96k` (it is there); `~/.local/bin/protoc` (the unit runs `make proto`); in `~/.config/robo-control/lab.env`
`ROBO_ZENOH_CONNECT=tcp/<rover>:<port>` if multicast does not reach the rover from the lab server. A console that
reaches the lab server by `ROBO_LAB_SERVER` needs `tcp/<lab server>:7451` in it besides 7449 and 7450 to see the
objects. Another model or endpoint: `~/.config/robo-control/labeller-robo.env` with `ROBO_LABELLER_MODEL`, `OLLAMA_HOST`,
`ROBO_LABELLER_NUM_CTX`.

## Tests

`tests/test_labeller_placement.py`, `_reply.py`, `_merge.py`, `_service.py` run in the gate. The service tests replay the
benchmark's recorded replies (`~/rover-data/vision-bench/2026-12-06`, `$ROBO_LABELLER_BENCH`; skipped, saying so, where
it is absent) through a stub Ollama and the fake map publisher to the console's `MapModel`. `tests/test_labeller_live.py`
runs the benchmark's 15 frames through the service against the real Ollama and its GPU (`ROBO_LABELLER_LIVE=1`; never in
the gate).

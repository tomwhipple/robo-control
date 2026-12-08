# Lab tags: where each robot is, from the lab cameras

*Each robot's pose relative to fiducial tags fixed in the lab, seen by the bench cameras, published on the bus under
`lab/…` and recorded with the session (plan.md §2 and Phase 7). The service runs on the lab server
([lab-server.md](lab-server.md)); the code is `robo/lab/`.*

## Tags

AprilTag family **tag36h11**, the biped's (its `tools/vision/`, which measured what OpenCV's detector reads down to
16 px). Sizes are the black square's outer edge; every tag keeps a white border one module wide (an eighth of its
size). The layout is [`lab/tags.json`](../lab/tags.json); measurements of the real lab go in
`~/.config/robo-control/lab-tags.json` on the lab server, which replaces that file's entries tag by tag (same shape).

| ids | what | size | where |
|---|---|---|---|
| 0–5 | the biped's board tags (biped repo) | 80 mm | on the biped's board; not lab references unless measured and added to `reference.tags` |
| 10–14 | the biped's torso and foot tags (biped repo) | 60 / 40 / 25 mm | the biped's pose uses 11 (back) and 12 (top) at the biped's nominal mounts |
| **20** | **lab reference: the origin** | 150 mm | flat on the floor or the board, in the bench camera's view, never moved |
| 21–23 | more reference tags (optional) | 150 mm | flat, far from 20; each needs its centre measured from 20's |
| **30** | **rover** | 40 mm (50 mm with its border) | flat on top of the rover, face up, forward is the edge between the piece's two cut corners; 31 is a spare id |
| 100–116 | the camera calibration board (ChArUco) | 33 mm squares | never used as a tag |

**The lab frame** is tag 20's own frame: origin at its centre, z up out of its face, y along its printed arrow,
x to the arrow's right. **A robot's frame**: x forward, y left, z up, at its origin (the rover: on the floor midway
between its drive wheels; the biped: its torso reference point). A tag's pose is given in its parent frame (the lab
for reference tags, the robot for robot tags) as `center` (mm), `normal` (the way its face looks) and `up` (its
arrow). **Heading** (`yaw_deg`) is the robot's x axis on the floor, from lab x, counter-clockwise seen from above.

`make lab-tags-sheet` writes the print-ready sheet `build/lab-tags/lab-tags.pdf` (US Letter, at 100 %): the
placement guide, tags 20 and 21, tag 30, and the calibration board. Each page has a 50 mm bar to check the
printer's scale; if the printed square is not the size above, the measured size goes into `lab-tags.json`.

**The rover's piece** is the black 40 mm square plus the one-module (5 mm) white border the detector needs around
it: 50 mm square, inside the 2 in (50.8 mm) the rover's top deck allows. The page draws the cut line and the 2 in
limit; `robo.lab.sheet` refuses a rover tag whose size, times 10/8, is over 50.8 mm. The two corners on the arrow
side are cut off (2.5 mm legs, which keeps 5 mm of white from the black corner), so the cut-out itself says which
edge is forward; the arrow printed beside the piece on the page shows the same direction and is not part of it.
The piece carries no id label: the id is the tag's own code.

## Cameras

The lab cameras are the ones in `cameras.json` in the settings directory (the bench cameras of
[recording.md](recording.md#bench-cameras-lab-server)), read from the relay on mira. The bench camera for poses is
the **eMeet** (`emeet`, 1920×1080 through the relay), mounted above and behind the near end of the board, looking
down along it. The Brio is not connected at present; the Sony is context video only.

**Intrinsics.** A camera's focal length, principal point and lens distortion are in
`~/.config/robo-control/lab-cameras/<camera>.json`, written by `make lab-calibrate ARGS="--camera emeet"`
(`python -m robo.lab.calibrate`; a calibration made at another size of the same aspect is scaled). Until then the
service uses nominal intrinsics from the camera's datasheet field of view (`cameras.<name>.diagonal_fov_deg` in
`lab/tags.json`, 90° for the eMeet, no distortion), and every message says `calibrated: false`: positions then
carry a scale error of a few percent and more toward the picture's edges.

- **ChArUco (the method).** Print the board page, glue it flat to stiff card, run
  `make lab-calibrate ARGS="--camera emeet"` on the lab server and move the board slowly through the whole picture,
  near and far, tilted up to about 45° each way, into the corners. It keeps a view about every second when the
  board has moved, calibrates from 20 views (OpenCV `calibrateCamera`, k1 k2 p1 p2) and prints the RMS
  reprojection error: under 0.5 px is good. The printer's scale does not matter for intrinsics. Frames saved
  earlier work too (`--frames`, or `--mjpg` a recorded bench video).
- **From the reference tags (coarser, no board).** With 20 and 21 placed and 21's centre measured,
  `make lab-calibrate ARGS="--camera emeet --from-reference"` estimates the focal length alone from the reference
  plane (principal point at the centre, no distortion).

The 11-16 biped frames (eMeet at 1080p, board tags 2 and 3 at their unmeasured nominal places) give 1073–1342 px
by the second method: too spread to use, which is why the nominal value stands until the board is shown.

## The service

`python -m robo.lab.tags --lab-cameras` (unit `robo-lab-tags@<ns>.service`, installed by `make lab-services`).
Like the bench recorder it follows `<ns>/session/state`: while the logger records it reads each lab camera's
stream; when recording pauses or ends it lets go of it, so the relay can close the camera. Each frame (at most
`--max-fps`, 5 in the unit; frames that arrive while it is busy are skipped and counted) goes to a vision worker:

1. **Detection**: OpenCV's aruco module (tag36h11, the biped's detector settings) over the whole frame without
   corner refinement, then each tag's corners refined by the AprilTag method in a window around it. On the
   synthetic tests this is as accurate as refining over the whole frame (which costs about 170 ms per 1080p frame on
   mira whether or not a tag is in it) at about 15 ms. Tags with an edge under 12 px are ignored.
2. **The camera's pose** in the lab frame from the reference tags' corners averaged over the last 30 frames that
   showed them (the camera is fixed; the average starts again when they jump by more than 4 px, i.e. the camera
   moved). It is kept while a robot hides the references, for up to 60 s (`reference_age_s` says how long).
   Several reference tags are solved together.
3. **Each robot's pose** from its tags: one tag by planar PnP (IPPE), which has two solutions; the better fit wins,
   and when both fit alike, the one in which the robot stands upright. Several tags of one robot are solved
   together. A pose whose corners reproject worse than 4 px RMS is not published (a mount offset that is wrong, or
   a smeared frame).

| Key | Message | When |
|---|---|---|
| `<ns>/lab/pose/<robot>` | `LabPose`: position (m) and orientation (quaternion) of the robot's frame in the lab frame, `yaw_deg`, the tags used and their RMS, `ambiguous`, the reference tags and their age, `calibrated`, `timestamp_source` | each processed frame that showed the robot |
| `<ns>/lab/camera/<camera>/tags` | `LabTags`: every tag in the frame (id, role, centre, size in px), whether the camera is located and where (m), `calibrated`, frame size, processing time, skipped frames | each processed frame |

**Times.** A message's `header.source_time_ns` is its frame's: the camera's capture time when the stream carries
one (`X-Timestamp-Ns`; the relay stamps each of the eMeet's frames with the kernel's V4L2 buffer time, so the bench
poses carry their frames' times, as the bench video does), else its receipt at the lab server (`timestamp_source:
receipt`: the Sony's re-encoded stream, late by the USB, ffmpeg and HTTP latency). The logger records both keys (it
records everything; these are not activity), so a session holds the pose track with its frames' times;
`bus.mcap`'s `publish_time` is that time.
History draws them: the lab frame from above, the paths and the pose plots
([recording.md](recording.md#opening-a-session)).

**Accuracy** (synthetic, `tests/test_lab_tags.py`: the eMeet's present view, 1280×720, f = 700 px known, blur and
noise; 150 mm reference). The 40 mm rover tag along the test's arc (24 poses, about 2.2–2.5 m from the camera) has an
edge of 11–12.5 px at 1280×720, under the detector's 12 px floor: it is not found. At 1920×1080 (same field of
view, f = 1050 px) it is found in 23 of 24 poses at 15–19 px: position within 16 mm median, 122 mm worst; heading
0.35° median, 3.5° worst (the worst positions are along the line of sight). For comparison the same arc with a
100 mm tag at 1280×720 (28–31 px) gives 3 mm median, 10 mm worst, 0.2° median, 1° worst; an 80 mm tag gives 5 mm
and 16 mm. The 40 mm tag is seen down to a 12 px edge at f·40/12: about 2.4 m at 1280×720 (nominal f = 734 px),
about 3.7 m at 1920×1080 (f = 1101 px), which is what the relay delivers the eMeet at (its presets are the biped
repo's `tools/cam_relay.py`); its error grows toward that range, so the rover's pose from this tag wants the camera
kept at 1080p or better. With nominal intrinsics expect a few percent
of the distance from tag 20. On the real 11-16 biped frames (1080p) the pipeline reproduces the biped tool's
numbers: tags 11 and 12 together reproject at 7.7 px under the nominal torso mounts (rejected, as the biped's
`calibrate.py` warns), tag 11 alone gives the same torso position in two frames of the same scene to 2 mm.

**Where OpenCV comes from.** robo-control's venv has opencv-python-headless 5.1.0.95, installed after a dependency
review (2026-12-08, record on the lab server in `~/code/claude-runs/reviews/robo-control-69-opencv51.review.md`; it
also covers the biped venv's copy of the same wheel and Tom's Mac, which needs macOS 15 or later). Install only from
that review's hash-pinned file (`robo-control-69-opencv51.pins.txt`; on mira with `uv pip install --no-deps
--require-hashes --only-binary :all: -r`). Its FFmpeg 9.0.2 has open CVEs fixed only in FFmpeg 9.1, which is why
video I/O stays off OpenCV's FFmpeg below. The image work (`robo.lab.vision`, `calibrate`,
`sheet`, `synth`) imports only the standard library, numpy, OpenCV and each other, and runs as a subprocess under
the first interpreter that has `cv2.aruco`: `ROBO_VISION_PYTHON` if set, else robo-control's own Python, else the
biped repo's venv (`../robot/.venv`). The bus side talks to it over a pipe (frames in, JSON out). Review
conditions: video I/O never goes through OpenCV's bundled FFmpeg (`vision_env()` sets
`OPENCV_VIDEOIO_PRIORITY_FFMPEG=0`). The older rule that a process which has imported `cv2` must clean
`LD_LIBRARY_PATH` before starting child processes (#42, opencv-python#1268) no longer applies: 5.1.0.95 fixed that
bug, and both venvs on the lab server (robo-control's and the biped's) run it since 2026-12-08. The tests that need
OpenCV are skipped where it is missing.

## Checks

- One frame, by hand: `curl -so /tmp/f.jpg http://100.105.166.4:8647/emeet.jpg` then
  `PYTHONPATH=. .venv/bin/python -m robo.lab.vision /tmp/f.jpg --camera emeet --annotate /tmp/f-tags.jpg`: what it
  sees as JSON, and the frame with the tags outlined and the lab and robot axes drawn.
- On the bus: `LabTags.located` true and `tags` listing 20 means the camera has its fix; `camera_*_m` is where it
  is, which a tape measure can check (height above the floor).
- `journalctl --user -u robo-lab-tags@robo` on the lab server.

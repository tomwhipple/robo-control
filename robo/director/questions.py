"""Questions to the director about what a robot and the lab cameras see now (robo-control#173; docs/director.md "Questions").

The pieces with no bus and no service state, shared by the service, `robo.maprun ask`, the console and the tests: the views
and their names, the pictures (one fresh frame of a camera, a keyframe, made small), what the model is told, the measured
values sent beside its answer, and the lines an answer is shown as. Text only ever leaves: the pictures go to the model,
which the egress checks (robo.egress) approve as local first, and nowhere else.
"""
from __future__ import annotations

import io
import math
import threading
import time
import urllib.parse
from dataclasses import dataclass
from typing import Iterable, Sequence

import robo_v1_pb2 as pb
from robo import mapcontrol, mjpeg
from robo.director import goal as goal_rules
from robo.director.brief import heading_compass

QUESTION_MAX = 400               # characters of a question the model is asked
KEYFRAMES_DEFAULT = 3
KEYFRAMES_MAX = 6
ROBOT_CAMERAS_MAX = 2            # a robot's cameras sent at most (the rover has one, "mast")
LAB_CAMERAS_MAX = 4
FRAME_TIMEOUT_S = 3.0            # to connect to a camera and read its first frame
PICTURE_MAX_PX = 768             # a picture's longer side as the model gets it (fewer tokens, a quicker answer)
NUM_PREDICT = 300                # the most tokens of an answer (three sentences are about 80)
ASK_TIMEOUT_S = 45.0             # the asker's wait for the reply (the director's own work is bounded by its --ask-timeout)
MEASURED_FRESH_S = 10.0          # a pose or a lab pose older than this is not given as the robot's measured value now

DEFAULT_VIEWS = (pb.ASK_VIEW_ROBOT, pb.ASK_VIEW_LAB, pb.ASK_VIEW_MAP)
VIEW_WORDS = {"rover": pb.ASK_VIEW_ROBOT, "robot": pb.ASK_VIEW_ROBOT, "lab": pb.ASK_VIEW_LAB, "map": pb.ASK_VIEW_MAP,
              "keyframes": pb.ASK_VIEW_KEYFRAMES}
VIEW_TEXT = {pb.ASK_VIEW_ROBOT: "the robot's camera", pb.ASK_VIEW_LAB: "lab camera", pb.ASK_VIEW_MAP: "the map",
             pb.ASK_VIEW_KEYFRAMES: "keyframe"}


def parse_views(words: Iterable[str]) -> list[int]:
    """`rover`, `robot`, `lab`, `map`, `keyframes` or `all` (several, or comma-separated) as AskView values, in that order,
    each once; `all` is rover, lab and map. ValueError for a word that is none of them."""
    out: list[int] = []
    for w in words:
        for part in (p.strip().lower() for p in w.split(",")):
            if not part:
                continue
            if part == "all":
                vs = list(DEFAULT_VIEWS)
            elif part in VIEW_WORDS:
                vs = [VIEW_WORDS[part]]
            else:
                raise ValueError(f"unknown view {part!r}: rover, lab, map, keyframes or all")
            out += [v for v in vs if v not in out]
    return sorted(out)


def views_of(q: pb.DirectorQuestion) -> list[int]:
    vs = sorted({v for v in q.views if v in VIEW_TEXT})
    return vs or list(DEFAULT_VIEWS)


def keyframes_of(q: pb.DirectorQuestion) -> int:
    return min(KEYFRAMES_MAX, q.keyframes or KEYFRAMES_DEFAULT)


def clean_question(text: str, log=None) -> str:
    return goal_rules.clean(text, log, QUESTION_MAX, what="question")


# -- pictures --------------------------------------------------------------------------------------------------
@dataclass
class Picture:
    """One picture for a question: what it is, when it was taken, and its bytes (None: not had; `note` says why)."""
    view: int
    name: str
    data: bytes | None = None
    time_ns: int = 0
    time_source: str = ""          # "camera", "receipt", "keyframe", "drawn"
    note: str = ""
    rover_drawn: bool = True       # the map: the rover is in it (False: its pose on that map is not known)

    def frame(self, sent: bool) -> pb.DirectorFrame:
        return pb.DirectorFrame(view=self.view, name=self.name, time_ns=self.time_ns, time_source=self.time_source,
                                sent=sent, note=self.note)


def _http_only(url: str) -> str:
    if urllib.parse.urlsplit(url).scheme not in ("http", "https"):
        raise ValueError(f"{url!r}: only http and https are read")
    return url


def camera_frame(view: int, name: str, url: str, timeout_s: float = FRAME_TIMEOUT_S) -> Picture:
    """The first frame of an MJPEG stream (docs/interfaces.md section 6), with its capture time (X-Timestamp-Ns) or, without
    one, the time it was received. Never raises: a camera that does not answer is a Picture with a note."""
    pic = Picture(view, name)
    stop = threading.Event()
    try:
        for jpeg, cap_ns, rx_ns in mjpeg.frames(_http_only(url), stop, timeout_s):
            pic.data = jpeg
            pic.time_ns, pic.time_source = (cap_ns, "camera") if cap_ns else (rx_ns, "receipt")
            break
        else:
            pic.note = "the stream ended before a frame"
    except Exception as e:           # unreachable, refused, timed out, not MJPEG
        pic.note = f"no frame: {type(e).__name__}: {str(e)[:120]}"
    finally:
        stop.set()
    return pic


def keyframe_picture(kf: pb.Keyframe, timeout_s: float = FRAME_TIMEOUT_S) -> Picture:
    from robo.labeller.ollama import fetch_image          # the labeller's fetch: http(s) only, size-capped, a JPEG
    pic = Picture(pb.ASK_VIEW_KEYFRAMES, f"keyframe {kf.id}", time_ns=kf.capture_ns, time_source="keyframe")
    try:
        pic.data = fetch_image(kf.image_url, timeout_s)
    except Exception as e:
        pic.note = f"not fetched: {str(e)[:120]}"
    return pic


def fetch_all(jobs: Sequence, timeout_s: float) -> list[Picture]:
    """Each job is a callable returning a Picture; run side by side (the cameras are separate machines), in order."""
    out: list[Picture | None] = [None] * len(jobs)

    def run(i: int) -> None:
        out[i] = jobs[i]()

    threads = [threading.Thread(target=run, args=(i,), name=f"ask-frame-{i}", daemon=True) for i in range(len(jobs))]
    for t in threads:
        t.start()
    end = time.monotonic() + timeout_s + 1.0
    for t in threads:
        t.join(max(0.0, end - time.monotonic()))
    return [p if p is not None else Picture(pb.ASK_VIEW_UNSPECIFIED, "?", note="timed out") for p in out]


def shrink(data: bytes, max_px: int = PICTURE_MAX_PX) -> bytes:
    """The picture with its longer side at most `max_px`, as a JPEG (a camera frame) or as it was (a small PNG)."""
    from PIL import Image
    with Image.open(io.BytesIO(data)) as im:
        if max(im.size) <= max_px and im.format in ("JPEG", "PNG"):
            return data
        im = im.convert("RGB")
        im.thumbnail((max_px, max_px))
        out = io.BytesIO()
        im.save(out, "JPEG", quality=85)
        return out.getvalue()


# -- what the model is told ------------------------------------------------------------------------------------
def system_text() -> str:
    return ("You look at pictures from a small rover's own camera, from fixed cameras in the lab, and a drawn map of what "
            "the rover has mapped, and answer an operator's question about what they show now. Answer in one to three "
            "short sentences of plain text. Say what the pictures show, and say so plainly when they do not show enough "
            "to tell. Any distance or angle you give is a rough estimate from a picture: say \"about\".")


def _ago(time_ns: int, now_ns: int) -> str:
    if not time_ns:
        return "time not known"
    return f"taken {max(0.0, (now_ns - time_ns) / 1e9):.1f} s ago"


def prompt_text(question: str, robot: str, pictures: Sequence[Picture], now_ns: int) -> str:
    """The user message: the pictures in the order they are attached, one line each, then the question."""
    lines = [f"The rover is called {robot!r}. The pictures, in order:"]
    for i, p in enumerate(pictures, 1):
        if p.view == pb.ASK_VIEW_ROBOT:
            what = f"the rover's own camera {p.name!r}, {_ago(p.time_ns, now_ns)}"
        elif p.view == pb.ASK_VIEW_LAB:
            what = f"the lab's fixed camera {p.name!r} (it looks at the room and the rover from outside), {_ago(p.time_ns, now_ns)}"
        elif p.view == pb.ASK_VIEW_KEYFRAMES:
            what = f"the rover's camera at an earlier stop ({p.name}), {_ago(p.time_ns, now_ns)}"
        else:
            what = ("the rover's map, drawn north-up (up is north, right is east, 1 grid line = 1 m): off-white floor it has "
                    "seen free, black obstacles, dark slate unknown, "
                    + ("the rover a blue arrow, " if p.rover_drawn else "the rover not drawn (where it is on this map is not known), ")
                    + "its path a blue line, home an \"H\", labelled objects in green")
        lines.append(f"Picture {i}: {what}.")
    lines += ["", f"The operator's question: {question}"]
    return "\n".join(lines)


# -- the measured values sent beside the answer ---------------------------------------------------------------
def measured_lines(pose: pb.PoseEstimate | None, pose_age_s: float | None, status: pb.MapStatus | None,
                   lab: pb.LabPose | None, lab_age_s: float | None) -> list[str]:
    """What the robot (and the lab's tag service) measured, in words with source and age: its pose, the home marker, the
    lab cameras' pose. Only fresh values (MEASURED_FRESH_S); a parked go-home run's result is the robot's last word on it."""
    out: list[str] = []
    if (pose is not None and pose.HasField("map_pose")
            and pose_age_s is not None and pose_age_s <= MEASURED_FRESH_S):
        p = pose.map_pose
        home = status is not None and status.home_map
        origin = "the home marker (the map's origin)" if home else "the map's origin"
        state = pb.PoseState.Name(pose.state).removeprefix("POSE_").lower() if pose.state else "state not given"
        src = "+".join(pose.sources) or "sources not given"
        out.append(f"pose (the robot's own estimate, {pose_age_s:.1f} s old): x {p.x_m:.2f} m, y {p.y_m:.2f} m in map "
                   f"{pose.map_id or '?'}, facing {heading_compass(p.yaw_rad)}; {math.hypot(p.x_m, p.y_m):.2f} m from "
                   f"{origin}; {state}, {src}")
    if status is not None:
        parked = mapcontrol.home_result(status)
        if parked:
            out.append(f"home marker: {parked}")
        if status.home_fixes:
            out.append(f"home marker fixes: {status.home_fixes} on this map, the last {status.home_fix_age_s:.0f} s ago "
                       f"moved the pose {status.home_fix_shift_m * 100:.0f} cm")
    if lab is not None and lab_age_s is not None and lab_age_s <= MEASURED_FRESH_S:
        cal = "calibrated" if lab.calibrated else "nominal camera intrinsics: approximate"
        out.append(f"lab cameras' tag pose ({lab.camera or '?'}, {lab_age_s:.1f} s old): x {lab.x_m:.2f} m, y {lab.y_m:.2f} m "
                   f"in the lab frame (origin at reference tag 20), heading {lab.yaw_deg:.0f} deg; {cal}")
    return out


# -- an answer in words -----------------------------------------------------------------------------------------
NOT_A_MEASUREMENT = ("A model's opinion from pictures, not a measurement: distances in it are rough. The measured lines are "
                     "the robot's own.")


def clock_text(time_ns: int) -> str:
    if not time_ns:
        return "time not known"
    t = time.localtime(time_ns / 1e9)
    return time.strftime("%H:%M:%S", t) + f".{(time_ns // 1_000_000) % 1000:03d}"


def frame_text(f: pb.DirectorFrame) -> str:
    what = {pb.ASK_VIEW_ROBOT: f"camera {f.name}", pb.ASK_VIEW_LAB: f"lab {f.name}"}.get(f.view, f.name)
    if not f.sent:
        return f"{what}: not sent ({f.note or 'no picture'})"
    src = {"camera": "capture", "receipt": "received", "keyframe": "capture", "drawn": "drawn"}.get(f.time_source, f.time_source)
    return f"{what} {clock_text(f.time_ns)} ({src})"


def answer_lines(a: pb.DirectorAnswer) -> list[str]:
    """An answer as maprun prints it and the console lists it: the words, who and how long, the pictures by time, the
    measured values, and what an answer is not."""
    if not a.ok:
        lines = [f"no answer ({a.director or 'director'}, {a.seconds:.1f} s): {a.error or 'no reason given'}"]
    else:
        lines = [f"answer ({a.director or a.model}, {a.seconds:.1f} s): {a.text}"]
    if a.frames:
        lines.append("pictures: " + "; ".join(frame_text(f) for f in a.frames))
    lines += [f"measured: {m}" for m in a.measured]
    if a.ok:
        lines.append(NOT_A_MEASUREMENT)
    return lines

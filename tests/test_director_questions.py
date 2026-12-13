"""Questions to the director (robo-control#173, docs/director.md "Questions"): a question on the bus, the pictures asked
for (the robot's camera, a lab camera, the map, keyframes) put to a stand-in model, and an answer in words back, with the
pictures by time and the robot's measured values beside it, published on `map/answer` for the record. Pictures go only to
a model `robo.egress` approves as local; only text comes back. Every picture here is drawn by the test (simulated); no
real model is asked."""
from __future__ import annotations

import base64
import io
import os
import subprocess
import sys
import time
import uuid

import pytest
from PIL import Image

import robo_v1_pb2 as pb
from robo import bus as robo_bus
from robo import egress, maprun, mapcontrol
from robo.director import questions
from robo.director.service import Director, Settings
from robo.logger.recorder import Recorder
from robo.testing.director_stub import StubOllama, pick_last
from robo.testing.keyframe_server import KeyframeServer
from robo.testing.mjpeg_source import MjpegSource
from robo.testing.mjpeg_source import test_pattern as pattern       # not as test_*: pytest would collect it
from robo.testing.slam_fake import FakeMapper
from robo.testing.wire import Wire

pytestmark = pytest.mark.timeout(120)
ANSWER = "The rover stands on the yellow triangle, about 10 cm left of its centre."


def answer_or_choose(body: dict) -> str:
    """A question has no answer schema: words. A decision has one: the last offered id."""
    return pick_last(body) if "format" in body else ANSWER


def wait_until(cond, timeout: float, what: str):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        v = cond()
        if v:
            return v
        time.sleep(0.02)
    raise AssertionError(f"timed out waiting for {what}")


# -- the pure parts ----------------------------------------------------------------------------------------------
def test_views_parse_and_default():
    assert questions.parse_views(["all"]) == [pb.ASK_VIEW_ROBOT, pb.ASK_VIEW_LAB, pb.ASK_VIEW_MAP]
    assert questions.parse_views(["rover,map"]) == [pb.ASK_VIEW_ROBOT, pb.ASK_VIEW_MAP]
    assert questions.parse_views(["lab", "lab", "keyframes"]) == [pb.ASK_VIEW_LAB, pb.ASK_VIEW_KEYFRAMES]
    assert questions.parse_views([]) == []
    with pytest.raises(ValueError):
        questions.parse_views(["kitchen"])
    assert questions.views_of(pb.DirectorQuestion()) == list(questions.DEFAULT_VIEWS), "none asked: rover, lab and map"
    assert questions.keyframes_of(pb.DirectorQuestion()) == questions.KEYFRAMES_DEFAULT
    assert questions.keyframes_of(pb.DirectorQuestion(keyframes=50)) == questions.KEYFRAMES_MAX


def test_the_prompt_names_each_picture_in_order_and_the_question_last():
    now = time.time_ns()
    pics = [questions.Picture(pb.ASK_VIEW_ROBOT, "mast", b"x", now - 2_000_000_000, "camera"),
            questions.Picture(pb.ASK_VIEW_LAB, "lab-emeet-1", b"x", now - 500_000_000, "receipt"),
            questions.Picture(pb.ASK_VIEW_MAP, "map m revision 3", b"x", now, "drawn")]
    text = questions.prompt_text("Is the rover on the home triangle?", "rover", pics, now)
    lines = text.splitlines()
    assert lines[1].startswith("Picture 1: the rover's own camera 'mast', taken 2.0 s ago")
    assert lines[2].startswith("Picture 2: the lab's fixed camera 'lab-emeet-1'") and "taken 0.5 s ago" in lines[2]
    assert lines[3].startswith("Picture 3: the rover's map, drawn north-up")
    assert lines[-1] == "The operator's question: Is the rover on the home triangle?"
    assert "rough estimate" in questions.system_text() and "about" in questions.system_text()


def test_the_question_is_cleaned_and_cut():
    q = questions.clean_question("is it\non the\x00 triangle?  " + "x" * 500)
    assert q.startswith("is it on the triangle? ") and len(q) == questions.QUESTION_MAX


def test_measured_values_say_their_source_and_age_and_only_fresh_ones():
    pose = pb.PoseEstimate(map_id="m1", map_pose=pb.Pose2D(x_m=0.06, y_m=-0.08, yaw_rad=0.0), state=pb.POSE_TRACKING,
                           sources=["camera", "imu"])
    st = pb.MapStatus(map_id="m1", home_map=True, explore_state=pb.EXPLORE_ENDED, home_phase="parked", home_seen=True,
                      home_park_error_m=0.06, home_fixes=2, home_fix_age_s=12, home_fix_shift_m=0.03)
    lab = pb.LabPose(robot_id="rover", camera="lab-emeet-1", x_m=1.2, y_m=-0.4, yaw_deg=91, calibrated=False)
    lines = questions.measured_lines(pose, 0.2, st, lab, 0.5)
    assert lines[0] == ("pose (the robot's own estimate, 0.2 s old): x 0.06 m, y -0.08 m in map m1, facing S; 0.10 m from "
                        "the home marker (the map's origin); tracking, camera+imu")
    assert lines[1] == "home marker: " + mapcontrol.home_result(st) and "marker seen" in lines[1] and "6 cm" in lines[1]
    assert lines[2].startswith("home marker fixes: 2 on this map")
    assert lines[3].startswith("lab cameras' tag pose (lab-emeet-1, 0.5 s old): x 1.20 m, y -0.40 m in the lab frame")
    assert "approximate" in lines[3]
    stale = questions.measured_lines(pose, questions.MEASURED_FRESH_S + 1, None, lab, questions.MEASURED_FRESH_S + 1)
    assert stale == [], "an old pose is not today's measurement"
    assert "from the map's origin" in questions.measured_lines(pose, 0.1, pb.MapStatus(home_map=False), None, None)[0]


def test_an_answer_in_words_says_what_it_is_not():
    a = pb.DirectorAnswer(ok=True, text=ANSWER, director="m@h", seconds=6.1, measured=["pose ..."],
                          frames=[pb.DirectorFrame(view=pb.ASK_VIEW_ROBOT, name="mast", time_ns=1, time_source="camera",
                                                   sent=True),
                                  pb.DirectorFrame(view=pb.ASK_VIEW_LAB, name="cameras", note="no lab camera configured")])
    lines = questions.answer_lines(a)
    assert lines[0] == f"answer (m@h, 6.1 s): {ANSWER}"
    assert lines[1].startswith("pictures: camera mast ") and "lab cameras: not sent (no lab camera configured)" in lines[1]
    assert lines[2] == "measured: pose ..." and lines[-1] == questions.NOT_A_MEASUREMENT
    bad = questions.answer_lines(pb.DirectorAnswer(ok=False, error="refused", director="m@h", seconds=0.1))
    assert bad[0] == "no answer (m@h, 0.1 s): refused" and questions.NOT_A_MEASUREMENT not in bad


def test_a_big_frame_is_made_small_and_a_small_png_is_kept():
    big = io.BytesIO()
    Image.new("RGB", (1920, 1080), (90, 120, 30)).save(big, "JPEG")
    small = questions.shrink(big.getvalue())
    with Image.open(io.BytesIO(small)) as im:
        assert im.format == "JPEG" and max(im.size) == questions.PICTURE_MAX_PX
    png = io.BytesIO()
    Image.new("RGB", (300, 200)).save(png, "PNG")
    assert questions.shrink(png.getvalue()) == png.getvalue()


def test_a_camera_that_does_not_answer_is_a_note_not_an_error():
    p = questions.camera_frame(pb.ASK_VIEW_LAB, "gone", "http://127.0.0.1:9/stream", timeout_s=0.5)
    assert p.data is None and p.note.startswith("no frame:")
    p = questions.camera_frame(pb.ASK_VIEW_LAB, "file", "file:///etc/passwd", timeout_s=0.5)
    assert p.data is None and "only http and https" in p.note


def test_only_a_read_of_the_cameras_own_path_is_counted():
    """The rig's cameras count their readers; a request for another path (a client of an earlier server on the same port)
    is turned away and noted, not counted (robo-control#176)."""
    src = MjpegSource(pattern("lab (simulated)"), fps=10, stamps=False, path=f"/lab-{uuid.uuid4().hex}").start()
    try:
        stray = questions.camera_frame(pb.ASK_VIEW_LAB, "stale", f"http://127.0.0.1:{src.port}/stream", timeout_s=2.0)
        assert stray.data is None and "404" in stray.note
        assert src.connections == 0 and len(src.strays) == 1 and src.strays[0].startswith("GET /stream (")
        read = questions.camera_frame(pb.ASK_VIEW_LAB, "lab", src.url, timeout_s=2.0)
        assert read.data is not None and src.connections == 1
    finally:
        src.close()


def test_an_answer_is_activity_for_the_recorder(tmp_path):
    rec = Recorder.__new__(Recorder)
    rec._last_intent, rec._last_actuators = {}, {}
    assert rec._is_activity("robo/robot/rover/map/answer", pb.DirectorAnswer(ok=True, text="x"))
    assert not rec._is_activity("robo/robot/rover/map/director", pb.DirectorState())
    assert robo_bus.message_type("robo/robot/rover/map/answer") is pb.DirectorAnswer


# -- the service on a private bus ----------------------------------------------------------------------------------
class Rig:
    """A fake robot with a (simulated) camera, its fake mapper with keyframe pictures, a simulated lab camera, the director
    with a stand-in model, and an asker, on one private bus."""

    def __init__(self, monkeypatch, tmp_path, stub: StubOllama, **settings) -> None:
        monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path / "config"))           # no cameras.json of the machine's
        monkeypatch.setenv(egress.APPROVED_ENV, str(tmp_path / "approved"))     # no operator approvals
        egress.forget_verdicts()
        # Each camera serves (and counts) only a path of its own: its port is one the kernel handed out before, and a client
        # of that earlier server, still retrying, is not this director reading the camera (robo-control#176).
        self.cam = MjpegSource(pattern("mast (simulated)"), fps=10, path=f"/mast-{uuid.uuid4().hex}").start()
        self.lab = MjpegSource(pattern("lab (simulated)"), fps=10, stamps=False, path=f"/lab-{uuid.uuid4().hex}").start()
        self.keyframes = KeyframeServer().start()
        self.wire = Wire(monkeypatch, cameras={"mast": self.cam.url}).start()
        self.rid = self.wire.description.id
        self.stub = stub
        self.mapper = FakeMapper(self.wire.bus(), self.wire.description, speed=8.0, wait_s=1.5,
                                 image_base=self.keyframes.base).start()
        wait_until(lambda: self.mapper.controller.control_state is not None, 15, "the mapper's ControlState")
        settings.setdefault("margin_s", 0.1)
        settings.setdefault("min_budget_s", 0.5)
        settings.setdefault("lab_cameras", {"lab-sim": self.lab.url})
        settings.setdefault("lab_cameras_file", False)
        self.director = Director(self.wire.bus(), Settings(host=settings.pop("host", stub.url), **settings)).start()
        self.asker = self.wire.bus()
        self.answers: list[pb.DirectorAnswer] = []
        self.asker.subscribe(robo_bus.map_answer_key(self.rid), lambda _k, m: self.answers.append(m), pb.DirectorAnswer)
        self.control = mapcontrol.MapControl(lambda c: self.asker.publish(robo_bus.map_command_key(self.rid), c))
        time.sleep(0.5)

    def drive_a_while(self, director=pb.DIRECTOR_ONBOARD) -> None:
        """A run, so there is a map, a pose and keyframes."""
        self.control.explore(pb.ExploreLimits(director=director))
        wait_until(lambda: self.mapper.state == pb.EXPLORE_EXPLORING, 10, "the run to start")
        held = self.director._robot(self.rid)
        wait_until(lambda: len(held.keyframes) >= 3 and held.mirror.revision > 0 and held.pose is not None, 30,
                   "keyframes, a map and a pose at the director")
        wait_until(lambda: self.director._robot(self.rid).cameras, 10, "the robot's Info with its camera")

    def ask(self, text: str, views=(), keyframes: int = 0, timeout_s: float = 30.0) -> pb.DirectorAnswer | None:
        q = pb.DirectorQuestion(sender="test asker", question_id=time.time_ns() // 1000, text=text, views=list(views),
                                keyframes=keyframes)
        return self.asker.request(robo_bus.map_ask_key(self.rid), q, pb.DirectorAnswer, timeout_s)

    def close(self) -> None:
        if self.mapper.state == pb.EXPLORE_EXPLORING:
            self.control.stop_exploring()
            wait_until(lambda: self.mapper.state == pb.EXPLORE_ENDED, 15, "the run to end")
        self.director.stop()
        self.mapper.close()
        self.wire.close()
        self.stub.close()
        self.cam.close()
        self.lab.close()
        self.keyframes.close()


@pytest.fixture
def rig(monkeypatch, tmp_path):
    made: list[Rig] = []

    def make(stub, **kw):
        made.append(Rig(monkeypatch, tmp_path, stub, **kw))
        return made[-1]
    yield make
    for r in made:
        r.close()


def images_of(body: dict) -> list[bytes]:
    return [base64.b64decode(i) for i in body["messages"][1].get("images", [])]


def test_a_question_gets_words_back_with_the_pictures_by_time_and_the_measured_values(rig):
    r = rig(StubOllama(answer_or_choose, delay_s=0.05))
    r.drive_a_while()
    r.asker.publish(robo_bus.lab_pose_key(r.rid), pb.LabPose(robot_id=r.rid, camera="lab-sim", x_m=0.5, y_m=0.2, yaw_deg=10,
                                                              calibrated=True))
    wait_until(lambda: r.director._robot(r.rid).lab_pose is not None, 10, "the lab pose")
    before = time.time_ns()
    a = r.ask("Is the rover on the home triangle, and how far off?")
    assert a is not None and a.ok, a
    assert a.text == ANSWER and a.question == "Is the rover on the home triangle, and how far off?"
    assert a.director == "qwen4:35b-a3b-nvfp4@127.0.0.1" and a.model == "qwen4:35b-a3b-nvfp4" and a.sender == "test asker"
    assert 0 < a.model_s <= a.seconds < 10, "within about 10 s (a stand-in model: well within)"
    assert a.map_id == r.mapper.map_id
    # the pictures: the rover's camera, the lab camera, the map, each with a time; the keyframes were not asked for
    assert [(f.view, f.sent) for f in a.frames] == [(pb.ASK_VIEW_ROBOT, True), (pb.ASK_VIEW_LAB, True),
                                                    (pb.ASK_VIEW_MAP, True)]
    rob, lab, mp = a.frames
    assert rob.name == "mast" and rob.time_source == "camera" and before - 5e9 < rob.time_ns <= time.time_ns()
    assert lab.name == "lab-sim" and lab.time_source == "receipt", "the lab camera sends no capture time: its receipt"
    assert mp.name.startswith(f"map {r.mapper.map_id} revision ") and mp.time_source == "drawn"
    # what the model got: the three pictures in that order, as JPEG, JPEG, PNG, no schema, the same context window
    body = [b for b in r.stub.chats if "format" not in b][0]
    pics = images_of(body)
    assert [p[:2] for p in pics] == [b"\xff\xd8", b"\xff\xd8", b"\x89P"]
    assert body["options"]["num_ctx"] == 8192 and body["options"]["num_predict"] == questions.NUM_PREDICT
    assert body["think"] is False and body["keep_alive"] == "10m"
    assert "The operator's question: Is the rover on the home triangle" in body["messages"][1]["content"]
    assert r.stub.shows, "robo.egress asked the endpoint whether the model is local before any picture went"
    # the measured values beside the opinion
    assert any(m.startswith("pose (the robot's own estimate") for m in a.measured)
    assert any(m.startswith("lab cameras' tag pose (lab-sim") for m in a.measured)
    # only text came back: no picture bytes in the reply
    raw = a.SerializeToString()
    assert b"\xff\xd8\xff" not in raw and b"\x89PNG" not in raw and len(raw) < 4000
    # the same answer is on the bus for the record
    rec = wait_until(lambda: next((m for m in r.answers if m.question_id == a.question_id), None), 10, "the published answer")
    assert rec.text == a.text and [f.time_ns for f in rec.frames] == [f.time_ns for f in a.frames]
    assert r.director.status()["counts"]["answered"] == 1


def test_the_views_asked_for_are_the_pictures_sent(rig):
    r = rig(StubOllama(answer_or_choose))
    r.drive_a_while()
    a = r.ask("What is in front of the rover?", views=[pb.ASK_VIEW_MAP])
    assert a.ok and [f.view for f in a.frames] == [pb.ASK_VIEW_MAP]
    assert len(images_of(r.stub.chats[-1])) == 1
    assert r.lab.connections == 0, f"no lab camera was even read (other requests to its port: {r.lab.strays})"
    a = r.ask("What did the rover see at its last stops?", views=[pb.ASK_VIEW_KEYFRAMES], keyframes=2)
    assert a.ok and [f.view for f in a.frames] == [pb.ASK_VIEW_KEYFRAMES] * 2
    kfs = list(r.director._robot(r.rid).keyframes)
    assert [f.name for f in a.frames] == [f"keyframe {kfs[-1].id}", f"keyframe {kfs[-2].id}"], "the newest first"
    assert [f.time_ns for f in a.frames] == [kfs[-1].capture_ns, kfs[-2].capture_ns]
    assert len(images_of(r.stub.chats[-1])) == 2


def test_a_model_that_is_not_local_gets_no_picture_and_no_camera_is_read(rig):
    stub = StubOllama(answer_or_choose)
    stub.remote_host = "https://ollama.com:443"                     # the endpoint is local, the model a cloud forwarder
    r = rig(stub)
    r.drive_a_while()
    cam_before = r.cam.connections
    a = r.ask("Is the door open?")
    assert a is not None and not a.ok and "pictures not sent" in a.error and "cloud" in a.error
    assert [b for b in r.stub.chats if "format" not in b] == [], "the model was never asked"
    assert r.cam.connections == cam_before and r.lab.connections == 0, "no frame was fetched for it"
    assert not a.frames and not a.text


def test_an_endpoint_off_the_local_network_is_refused_before_any_request(rig):
    r = rig(StubOllama(answer_or_choose), host="http://203.0.113.7:11434", unload_on_stop=False)
    a = r.ask("Is the door open?", views=[pb.ASK_VIEW_LAB])
    assert a is not None and not a.ok and "not on the local network" in a.error
    assert r.lab.connections == 0 and r.stub.chats == [] and r.stub.shows == []


def test_no_picture_to_be_had_is_said_and_the_model_is_not_asked(rig):
    r = rig(StubOllama(answer_or_choose), lab_cameras={"gone": "http://127.0.0.1:9/stream"})
    a = r.ask("Where is the rover?", views=[pb.ASK_VIEW_LAB, pb.ASK_VIEW_MAP])
    assert a is not None and not a.ok and a.error.startswith("no picture could be had")
    assert [(f.view, f.sent) for f in a.frames] == [(pb.ASK_VIEW_LAB, False), (pb.ASK_VIEW_MAP, False)]
    assert "no map heard" in a.frames[1].note and a.frames[0].note.startswith("no frame:")
    assert [b for b in r.stub.chats if "format" not in b] == []


def test_a_failing_model_is_an_answer_that_says_so(rig):
    stub = StubOllama(answer_or_choose)
    stub.fail = 1
    r = rig(stub)
    a = r.ask("Where is the rover?", views=[pb.ASK_VIEW_LAB])
    assert a is not None and not a.ok and "HTTP 500" in a.error and a.frames[0].sent
    a = r.ask("Where is the rover?", views=[pb.ASK_VIEW_LAB])
    assert a.ok and a.text == ANSWER


def test_questions_wait_for_the_model_one_at_a_time_and_decisions_still_go_out(rig):
    r = rig(StubOllama(answer_or_choose, delay_s=0.3))
    r.drive_a_while(director=pb.DIRECTOR_EXTERNAL)
    import threading
    got: list = []
    ts = [threading.Thread(target=lambda i=i: got.append(r.ask(f"question {i}", views=[pb.ASK_VIEW_MAP])))
          for i in range(3)]
    for t in ts:
        t.start()
    for t in ts:
        t.join(60)
    assert len(got) == 3 and all(a is not None and a.ok for a in got)
    wait_until(lambda: sum(1 for _, _, s, _ in r.mapper.resolved if s == pb.CHOICE_DIRECTOR) >= 2, 30, "director choices")
    assert r.stub.max_in_flight == 1, "the Mac is never asked two things at once"


def test_the_exchange_is_in_the_sessions_recording_with_the_frames_times(rig, tmp_path):
    from robo.logger import reader
    r = rig(StubOllama(answer_or_choose))
    rec = Recorder(r.wire.bus(), tmp_path / "sessions", idle_s=60.0, preroll_s=1.0)
    rec.start()
    try:
        time.sleep(0.5)
        a = r.ask("Is the door open?", views=[pb.ASK_VIEW_LAB])
        assert a is not None and a.ok
        time.sleep(1.5)                                    # the recorder writes what it took in
    finally:
        rec.stop()
    sessions = reader.list_sessions(tmp_path / "sessions")
    assert sessions, "the answer is activity: it opened a session"
    key = robo_bus.map_answer_key(r.rid)
    got = [m.message for s in sessions for m in reader.iter_messages(s.path, {key})]
    assert len(got) == 1 and got[0].question == "Is the door open?" and got[0].text == ANSWER
    assert got[0].frames[0].name == "lab-sim" and got[0].frames[0].time_ns == a.frames[0].time_ns > 0


def test_a_director_for_another_robot_does_not_answer(rig):
    r = rig(StubOllama(answer_or_choose), robots=frozenset({"someone-else"}))
    assert r.ask("Where is the rover?", timeout_s=2.0) is None


# -- maprun ask ----------------------------------------------------------------------------------------------------
def tool(wire, *args: str, timeout: float = 90.0) -> tuple[int, str]:
    p = subprocess.run([sys.executable, "-m", "robo.maprun", "--robot", wire.description.id, *args],
                       env=dict(os.environ, **wire.env()), capture_output=True, text=True, timeout=timeout)
    return p.returncode, p.stdout + p.stderr


def test_maprun_ask_parses():
    ap = maprun._parser()
    a = ap.parse_args(["ask", "Is the door open?", "--view", "rover,lab", "--keyframes", "2"])
    assert a.cmd == "ask" and a.text == "Is the door open?" and a.view == ["rover,lab"] and a.keyframes == 2
    assert maprun.main(["ask", "x", "--view", "kitchen"]) == maprun.USAGE
    assert maprun.main(["ask", "x", "--keyframes", "9"]) == maprun.USAGE


def test_maprun_ask_prints_the_answer_in_words(rig):
    r = rig(StubOllama(answer_or_choose))
    r.drive_a_while()
    code, out = tool(r.wire, "ask", "Is the rover on the home triangle?", "--view", "rover,map")
    assert code == maprun.OK, out
    assert f"answer (qwen4:35b-a3b-nvfp4@127.0.0.1, " in out and ANSWER in out
    assert "pictures: camera mast " in out and "(capture)" in out and "map " in out
    assert "measured: pose (the robot's own estimate" in out and questions.NOT_A_MEASUREMENT in out


def test_maprun_ask_says_when_no_director_answers(monkeypatch):
    w = Wire(monkeypatch).start()
    try:
        code, out = tool(w, "ask", "Anyone there?", "--timeout", "2")
    finally:
        w.close()
    assert code == maprun.LOST and "no director answered" in out

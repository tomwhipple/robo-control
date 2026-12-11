"""The labeller service, whole path, against a stub Ollama that replays the benchmark's recorded replies and the fake map
publisher, ending in the console's MapModel (robo-control#99). Also the queue, the backoff and the refusals."""
import base64
import hashlib
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import pytest

import robo_v1_pb2 as pb
from robo import bus as robo_bus
from robo.console.mapmodel import MapModel
from robo.labeller import ollama, reply
from robo.labeller import __main__ as labeller_main
from robo.labeller.merge import compatible, normalise
from robo.labeller.service import Labeller, Settings
from robo.testing import labeller_bench as bench
from robo.testing.slam_fake import FakeSlam, MAP_ID
from robo.testing.wire import Wire

pytestmark = pytest.mark.timeout(120)


def wait_until(cond, timeout: float, what: str):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        v = cond()
        if v:
            return v
        time.sleep(0.02)
    raise AssertionError(f"timed out waiting for {what}")


class Stub:
    """A stand-in for Ollama (/api/chat, /api/generate, /api/ps) that also serves the keyframe JPEGs at /kf/<n>.jpg.

    `replies`: a function (jpeg bytes) -> a recorded raw reply dict (content, done_reason, ...). `fail`: how many
    /api/chat requests answer 500 before they answer properly. `gate`: when set, /api/chat waits for it."""

    def __init__(self, replies, images=None):
        self.replies, self.images = replies, images or {}
        self.chats: list[dict] = []
        self.shows: list[dict] = []
        self.remote_host = ""
        self.unloads: list[dict] = []
        self.fail = 0
        self.gate: threading.Event | None = None
        self.in_flight = 0
        self.max_in_flight = 0
        stub = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _send(self, code, body, ctype="application/json"):
                data = body if isinstance(body, bytes) else json.dumps(body).encode()
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)

            def do_GET(self):
                if self.path == "/api/ps":
                    return self._send(200, {"models": []})
                n = self.path.removeprefix("/kf/").removesuffix(".jpg")
                if n in stub.images:
                    return self._send(200, stub.images[n], "image/jpeg")
                self._send(404, b"no such image", "text/plain")

            def do_POST(self):
                body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
                if self.path == "/api/show":          # robo.egress asks before a picture is sent
                    stub.shows.append(body)
                    return self._send(200, {"details": {}, **({"remote_host": stub.remote_host} if stub.remote_host else {})})
                if self.path == "/api/generate":
                    stub.unloads.append(body)
                    return self._send(200, {"done": True})
                stub.in_flight += 1
                stub.max_in_flight = max(stub.max_in_flight, stub.in_flight)
                try:
                    stub.chats.append(body)
                    if stub.gate is not None:
                        stub.gate.wait(30)
                    if stub.fail > 0:
                        stub.fail -= 1
                        return self._send(500, {"error": "model runner has unexpectedly stopped"})
                    jpeg = base64.b64decode(body["messages"][0]["images"][0])
                    r = stub.replies(jpeg)
                    self._send(200, {"model": body["model"], "done_reason": r["done_reason"],
                                     "message": {"role": "assistant", "content": r["content"]},
                                     "total_duration": int(r["total_s"] * 1e9), "load_duration": 0,
                                     "prompt_eval_count": r["prompt_tokens"], "eval_count": r["out_tokens"]})
                finally:
                    stub.in_flight -= 1

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), H)
        self.url = f"http://127.0.0.1:{self.server.server_address[1]}"
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def close(self):
        if self.gate:
            self.gate.set()
        self.server.shutdown()
        self.server.server_close()


class FakeBus:
    """What a Labeller needs of a bus when no wire is wanted: it records what is published."""

    def __init__(self):
        self.published: list[tuple[str, object]] = []

    def publish(self, key, msg):
        self.published.append((key, msg))

    def subscribe(self, *a, **k):
        pass

    def of(self, topic):
        return [m for k, m in self.published if k.endswith(topic)]


def one_frame_stub():
    """A stub that serves frame 0 as /kf/1.jpg and answers every request with its recorded reply."""
    f = bench.frames()[0]
    jpeg = f.read_bytes()
    stub = Stub(lambda _j: bench.raw(bench.GOOD_MODEL, f), {"1": jpeg})
    return stub, f


def keyframe(stub, n=1, kf_id=1, **kw):
    cm = pb.CameraModel(name="mast", width=648, height=486, fx=632, fy=632, cx=324, cy=243, mount_x_m=0.08,
                        mount_height_m=0.165, mount_pitch_rad=0.0)
    return pb.Keyframe(map_id=kw.get("map_id", "m1"), id=kf_id, station_id=1, pose=pb.Pose2D(x_m=0.0, y_m=0.0),
                       pan_rad=kw.get("pan", 0.0), capture_ns=1_000_000_000 + kf_id, camera=cm,
                       image_url=kw.get("url", f"{stub.url}/kf/{n}.jpg"), map_revision=3)


def make(stub, bus=None, **settings):
    s = Settings(host=stub.url, backoff_min_s=0.05, backoff_max_s=0.2, snapshot_period_s=3600, **settings)
    return Labeller(bus or FakeBus(), s)


# --- the whole path, on the wire ---------------------------------------------------------------------------
@bench.needs_bench
def test_keyframes_of_the_fake_publisher_end_as_objects_in_the_consoles_map_model(monkeypatch):
    frames = bench.frames()
    by_hash = {hashlib.sha256(f.read_bytes()).hexdigest(): f for f in frames}
    stub = Stub(lambda jpeg: bench.raw(bench.GOOD_MODEL, by_hash[hashlib.sha256(jpeg).hexdigest()]),
                {str(i): f.read_bytes() for i, f in enumerate(frames)})
    wire = Wire(monkeypatch).start()
    notes = []
    try:
        lab = Labeller(wire.bus(), Settings(host=stub.url, snapshot_period_s=3600)).start()
        consoles_bus, rover_bus = wire.bus(), wire.bus()
        model = MapModel()
        history: dict[int, set[str]] = {}
        parts: list[pb.MapObjects] = []

        def on_objects(_k, m):
            parts.append(m)
            if model.apply_objects(m):
                for o in model.objects.values():
                    history.setdefault(o.id, set()).add(o.label)

        consoles_bus.subscribe(robo_bus.map_tiles_key("rover"), lambda _k, m: model.apply_tiles(m), pb.MapTiles)
        consoles_bus.subscribe(robo_bus.map_objects_key("rover"), on_objects, pb.MapObjects)
        consoles_bus.subscribe(robo_bus.session_key("note"), lambda _k, m: notes.append(m), pb.Note)
        time.sleep(0.5)                                   # subscriptions reach the publisher's side

        msgs = FakeSlam("rover").messages(40.0, time.time_ns())
        keyframes = [m for k, m, _ in msgs if k == robo_bus.map_keyframe_key("rover")]
        assert len(keyframes) >= 8
        sent = 0
        for key, msg, _t in msgs:
            if key == robo_bus.map_objects_key("rover"):
                continue                                   # the fake's own labeller: this service is the labeller
            if key == robo_bus.map_keyframe_key("rover"):
                msg.image_url = f"{stub.url}/kf/{(msg.id - 1) % len(frames)}.jpg"
                msg.header.Clear()
                rover_bus.publish(key, msg)
                sent += 1
                wait_until(lambda: lab.status()["counts"].get("labelled", 0) >= sent, 20, f"keyframe {msg.id} labelled")
            else:
                msg.header.Clear()
                rover_bus.publish(key, msg)
        wait_until(lab.idle, 10, "the labeller idle")      # the count rises before the worker clears its busy flag
        st = lab.status()
        wait_until(lambda: model.objects, 5, "objects in the console's map model")

        # what the model was asked, as measured
        body = stub.chats[0]
        assert body["model"] == "qwen3.5:ctx96k" and body["think"] is False and body["format"] == reply.SCHEMA
        assert body["options"] == {"temperature": 0, "seed": 42, "num_predict": 1500, "num_ctx": 8192}
        assert body["keep_alive"] == "2m" and len(body["messages"][0]["images"]) == 1
        assert "The image is 648 pixels wide and 486 pixels high." in body["messages"][0]["content"]
        assert stub.max_in_flight == 1, "one request at a time"
        assert st["counts"]["labelled"] == sent and st["counts"].get("dropped_queue", 0) == 0
        assert st["state"] == "idle" and st["counts"].get("model_failures", 0) == 0

        # what the console holds
        recorded = {" ".join(normalise(d.label)) for f in frames for d in reply.parse_reply(bench.raw(bench.GOOD_MODEL, f)["content"]).detections}
        assert model.objects and model.map_id == MAP_ID
        for o in model.objects.values():
            assert " ".join(normalise(o.label)) in recorded or o.label in recorded
            assert 0.15 <= o.confidence <= 1.0 and o.keyframe_ids and o.first_seen_ns <= o.last_seen_ns
            assert -6 < o.x_m < 8 and -6 < o.y_m < 8 and o.size_y_m > 0
        assert all(p.labeller.startswith("qwen3.5:ctx96k") for p in parts)
        assert st["counts"]["placed_floor+map"] + st["counts"]["placed_floor"] > 0, "boxes were placed from the floor"
        assert st["counts"]["objects_seen"] > sent
        # stable ids: an id never changed its name to an incompatible one, whatever the console saw of it
        for oid, names in history.items():
            assert all(compatible(normalise(a), normalise(b)) for a in names for b in names), (oid, names)
        print("\nconsole map model holds:", sorted((o.id, o.label, round(o.confidence, 2)) for o in model.objects.values()))
        print("status:", json.dumps({k: st[k] for k in ("counts", "refused", "names_reconciled", "names_exact", "objects")}))
        lab.stop()
        assert stub.unloads == [{"model": "qwen3.5:ctx96k", "keep_alive": 0}], "its own model is freed on exit, nothing else"
    finally:
        wire.close()
        stub.close()


# --- the queue, the failures --------------------------------------------------------------------------------
@bench.needs_bench
def test_keyframes_that_wait_are_bounded_and_the_oldest_are_dropped_with_a_count():
    stub, _ = one_frame_stub()
    stub.gate = threading.Event()
    lab = make(stub, queue_max=3)
    lab.start()
    try:
        lab.submit("rover", keyframe(stub, kf_id=1))
        wait_until(lambda: stub.chats, 5, "the first request in flight")
        for i in range(2, 12):
            lab.submit("rover", keyframe(stub, kf_id=i))
        assert lab.status()["queued"] == 3 and lab.status()["counts"]["dropped_queue"] == 7
        assert lab.status()["state"] == "working"
        stub.gate.set()
        wait_until(lab.idle, 20, "the queue to empty")
        st = lab.status()
        assert st["counts"]["labelled"] == 4 and stub.max_in_flight == 1
        seen = {k for o in lab.bus.of("map/objects")[-1].objects for k in o.keyframe_ids}
        assert seen == {1, 9, 10, 11}, "the first, then the newest three: the oldest waiting ones were dropped"
    finally:
        lab.stop()
        stub.close()


@bench.needs_bench
def test_a_failing_model_is_reported_and_retried_with_backoff_then_recovers():
    stub, _ = one_frame_stub()
    stub.fail = 3
    lab = make(stub)
    lab.start()
    try:
        lab.submit("rover", keyframe(stub))
        wait_until(lambda: lab.status()["state"] == "failing", 5, "failing status")
        assert "HTTP 500" in lab.status()["last_error"] and "unexpectedly stopped" in lab.status()["last_error"]
        wait_until(lambda: lab.status()["counts"].get("labelled"), 10, "the retry to succeed")
        st = lab.status()
        assert st["counts"]["model_failures"] == 3 and st["state"] in ("idle", "working")
        assert len(stub.chats) == 4, "the same keyframe, asked again each time"
        # The "working again" note follows the count (label() counts, then the retry loop notes the recovery).
        wait_until(lambda: len(lab.bus.of("session/note")) >= 2, 5, "the recovery note")
        notes = [n.text for n in lab.bus.of("session/note")]
        assert len(notes) == 2 and "failing" in notes[0] and "again" in notes[1]
        assert all(n.author == "labeller" for n in lab.bus.of("session/note"))
    finally:
        lab.stop()
        stub.close()


def test_an_endpoint_that_is_not_there_is_a_status_not_a_crash():
    import socket
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
    stub = Stub(lambda j: None)
    stub.url = f"http://127.0.0.1:{port}"
    stub.close()
    lab = make(stub)
    lab.start()
    try:
        lab._fetch = lambda url: bench_jpeg()
        lab.submit("rover", keyframe(stub))
        wait_until(lambda: lab.status()["state"] == "failing", 5, "failing")
        time.sleep(0.5)
        assert lab.status()["counts"]["model_failures"] >= 2 and lab._threads[0].is_alive()
    finally:
        lab.stop()


def bench_jpeg():
    # a minimal JPEG header: SOI, SOF0 (648 x 486), enough for the size read
    return b"\xff\xd8\xff\xc0\x00\x0b\x08\x01\xe6\x02\x88\x01\x01\x11\x00\xff\xd9"


def test_a_keyframe_whose_image_cannot_be_fetched_is_dropped_after_three_tries():
    stub = Stub(lambda j: None)
    lab = make(stub)
    lab.start()
    try:
        lab.submit("rover", keyframe(stub, url=f"{stub.url}/kf/404.jpg"))
        wait_until(lambda: lab.status()["counts"].get("dropped_image"), 10, "the drop")
        assert lab.status()["counts"]["dropped_image"] == 1 and not stub.chats
        assert "image" in lab.status()["last_error"] and lab.status()["state"] == "idle"
        lab.submit("rover", keyframe(stub, url="file:///etc/passwd"))
        wait_until(lambda: lab.status()["counts"].get("dropped_image") == 2, 10, "a file URL is never fetched")
        lab.submit("rover", pb.Keyframe(id=9, map_id="m1"))
        wait_until(lambda: lab.status()["counts"].get("bad_keyframes"), 5, "a keyframe without a camera is refused")
    finally:
        lab.stop()
        stub.close()


@bench.needs_bench
def test_a_keyframe_older_than_the_limit_is_dropped_not_labelled():
    stub, _ = one_frame_stub()
    lab = make(stub, max_age_s=-1.0)
    lab.start()
    try:
        lab.submit("rover", keyframe(stub))
        wait_until(lambda: lab.status()["counts"].get("dropped_stale"), 5, "the drop")
        assert not stub.chats
    finally:
        lab.stop()
        stub.close()


@bench.needs_bench
def test_a_looping_reply_gives_distinct_objects_and_no_misses():
    f = bench.BENCH / "frames" / "floor-04-pivots_020.60s_f309.jpg"
    stub = Stub(lambda j: bench.raw(bench.LOOPING_MODEL, f), {"1": f.read_bytes()})
    lab = make(stub)
    lab.start()
    try:
        lab.submit("rover", keyframe(stub))
        wait_until(lambda: lab.status()["counts"].get("labelled"), 10, "the keyframe")
        st = lab.status()
        assert st["counts"]["truncated_replies"] == 1 and st["counts"]["malformed_replies"] == 1
        assert st["refused"]["duplicate box"] > 20
        objs = lab.bus.of("map/objects")[-1].objects
        assert 3 <= len(objs) <= reply.MAX_OBJECTS
        assert sum(1 for o in objs if o.label == "black computer tower") <= 1
        # no map here: what stands on the floor is placed, what is above the horizon cannot be and is counted
        c = st["counts"]
        assert c["placed_floor"] + c["unplaced"] == c["objects_seen"] == 14 and c["unplaced"] >= 1
    finally:
        lab.stop()
        stub.close()


@bench.needs_bench
def test_an_object_that_the_next_keyframe_should_show_and_does_not_fades():
    stub, f = one_frame_stub()
    lab = make(stub)
    try:
        lab.start()
        for i in range(1, 4):
            lab.submit("rover", keyframe(stub, kf_id=i))
        wait_until(lambda: lab.idle() and lab.status()["counts"].get("labelled") == 3, 20, "three sightings")
        before = {o.id: o.confidence for o in lab.bus.of("map/objects")[-1].objects}
        assert before and max(before.values()) > 0.7, "the same frame three times: the objects merged and grew sure"
        n_objects = len(before)
        stub.replies = lambda j: {"content": '{"objects": []}', "done_reason": "stop", "total_s": 0.1,
                                  "prompt_tokens": 1, "out_tokens": 1}
        lab.submit("rover", keyframe(stub, kf_id=4))
        wait_until(lambda: lab.idle() and lab.status()["counts"].get("labelled") == 4, 20, "the empty keyframe")
        after = {o.id: o.confidence for o in lab.bus.of("map/objects")[-1].objects}
        assert set(after) <= set(before) and len(before) == n_objects
        assert sum(after.values()) < sum(before.values()), "looked for and not found: less sure"
    finally:
        lab.stop()
        stub.close()


def test_a_cloud_model_or_endpoint_is_refused(capsys):
    for model in ("qwen3.5:cloud", "kimi-k3:cloud", "glm-5.3-cloud"):
        with pytest.raises(ollama.Refused):
            ollama.Ollama("http://127.0.0.1:11434", model)
    with pytest.raises(ollama.Refused):
        ollama.Ollama("https://ollama.com", "qwen3.5:ctx96k")
    assert labeller_main.main(["--model", "x:cloud"]) == 2
    assert "refused" in capsys.readouterr().err
    assert ollama.Ollama("mira", "qwen3.5:ctx96k").host == "http://mira:11434"
    assert ollama.normalise_host("[::1]") == "http://[::1]:11434"
    assert ollama.normalise_host("http://lab:9999/") == "http://lab:9999"


def test_settings_come_from_the_environment_and_the_defaults_are_the_chosen_model():
    assert ollama.env_settings({}) == {"host": "http://127.0.0.1:11434", "model": "qwen3.5:ctx96k", "num_ctx": 8192}
    assert ollama.env_settings({"OLLAMA_HOST": "lab:11434", "ROBO_LABELLER_MODEL": "m", "ROBO_LABELLER_NUM_CTX": "8192"}) == \
        {"host": "lab:11434", "model": "m", "num_ctx": 8192}
    body = ollama.Ollama(num_ctx=8192).request_body(b"x", 10, 10)
    assert body["options"]["num_ctx"] == 8192
    assert ollama.jpeg_size(bench_jpeg()) == (648, 486)
    with pytest.raises(ollama.ImageError):
        ollama.jpeg_size(b"GIF89a")


# --- camera pictures stay on the local network (robo/egress.py, docs/privacy.md) -------------------------------------
def test_a_picture_is_not_sent_to_a_model_that_ollama_forwards_to_a_cloud(capsys):
    """The endpoint is local, the model is not: `/api/show` names a remote host. The service keeps running, says so in its
    status and sends nothing."""
    from robo import egress
    egress.forget_verdicts()
    stub = Stub(lambda j: None)
    stub.remote_host = "https://ollama.com"
    lab = make(stub)
    lab.start()
    try:
        lab._fetch = lambda url: bench_jpeg()
        st = lab.status()
        assert st["state"] == "pictures_not_sent" and "forwarded to https://ollama.com" in st["pictures_not_sent_because"]
        assert "local: NO" in capsys.readouterr().err
        lab.submit("rover", keyframe(stub))
        wait_until(lambda: lab.status()["counts"].get("dropped_pictures_not_sent"), 5, "the keyframe dropped, not sent")
        assert not stub.chats, "no request carried the picture"
        assert lab.status()["state"] == "pictures_not_sent" and lab._threads[0].is_alive()
        wait_until(lambda: any("not being sent" in n.text for n in lab.bus.of("session/note")), 5, "the note")
    finally:
        lab.stop()
        stub.close()
        egress.forget_verdicts()


def test_a_local_endpoint_and_model_is_logged_as_local(capsys):
    from robo import egress
    egress.forget_verdicts()
    stub = Stub(lambda j: None)
    lab = make(stub)
    lab.start()
    try:
        out = capsys.readouterr().err
        assert f"pictures go to {stub.url}, model qwen3.5:ctx96k: local: yes" in out
        assert lab.status()["state"] == "idle" and lab.status()["pictures_not_sent_because"] == ""
        assert stub.shows and stub.shows[0] == {"model": "qwen3.5:ctx96k"}
    finally:
        lab.stop()
        stub.close()
        egress.forget_verdicts()

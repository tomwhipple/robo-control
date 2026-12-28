"""The keyframe mirror (robo/keyframes, robo-control#125): the store, the read-only HTTP side and its refusals, and
the follower that fetches each announced keyframe from the rover."""
import collections
import io
import json
import os
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import pytest
from PIL import Image

import robo_v1_pb2 as pb
from robo import bus as robo_bus
from robo.keyframes import server as server_mod
from robo.keyframes import service as service_mod
from robo.keyframes.server import Server
from robo.keyframes.service import FetchError, Follower, check_url, fetch_jpeg
from robo.keyframes.store import PULLED_NOTE, Store, is_jpeg, valid_names
from robo.testing.wire import Wire

pytestmark = pytest.mark.timeout(60)


def jpeg(colour=(200, 30, 30), size=(64, 48)) -> bytes:
    buf = io.BytesIO()
    Image.new("RGB", size, colour).save(buf, "JPEG")
    return buf.getvalue()


GOOD = jpeg()


def pulled(maps, map_id, n, data=GOOD):
    d = maps / map_id / "objects"
    d.mkdir(parents=True, exist_ok=True)
    (d / f"kf-{n:06d}.jpg").write_bytes(data)


@pytest.fixture
def roots(tmp_path):
    return tmp_path / "store", tmp_path / "maps"


@pytest.fixture
def store(roots):
    return Store(*roots)


@pytest.fixture
def srv(store):
    s = Server(("127.0.0.1", 0), store, lambda: {"waiting": 0})
    threading.Thread(target=s.serve_forever, daemon=True).start()
    s.base = f"http://127.0.0.1:{s.server_address[1]}"
    yield s
    s.shutdown()
    s.server_close()


def raw(srv, request: bytes, wait=2.0) -> tuple[int, dict, bytes]:
    """Send the bytes as they are (a client library would tidy a hostile path) and read the whole answer."""
    with socket.create_connection(srv.server_address, timeout=wait) as c:
        data = b""
        try:
            c.sendall(request)
            while chunk := c.recv(65536):
                data += chunk
        except OSError:
            pass
    head, _, body = data.partition(b"\r\n\r\n")
    lines = head.decode("latin-1").split("\r\n")
    code = int(lines[0].split()[1]) if lines and len(lines[0].split()) > 1 else 0
    return code, dict(ln.split(": ", 1) for ln in lines[1:] if ": " in ln), body


def get(srv, path: str, method="GET"):
    return raw(srv, f"{method} {path} HTTP/1.0\r\nHost: x\r\n\r\n".encode("latin-1"))


# -- the store --------------------------------------------------------------------------------------------
def test_a_jpeg_is_kept_whole_and_found(store, roots):
    assert store.put("rover", "map-1", 12, GOOD)
    assert (roots[0] / "rover" / "map-1" / "12.jpg").read_bytes() == GOOD
    assert not list((roots[0] / "rover" / "map-1").glob(".*")), "no temporary file is left"
    assert store.has("rover", "map-1", 12) and not store.has("rover", "map-1", 13)
    assert store.ids("rover", "map-1") == [12]


def test_what_is_not_a_whole_jpeg_is_never_written(store, roots):
    for bad in (b"", b"<html>no</html>", GOOD[:-20], GOOD[:100], b"\xff\xd8\xff" + b"x" * 50 + b"\xff\xd9"):
        assert not is_jpeg(bad)
        assert not store.put("rover", "map-1", 1, bad)
    assert not (roots[0] / "rover").exists()


def test_a_good_file_is_not_overwritten_but_a_bad_one_is_replaced(store, roots):
    assert store.put("rover", "m", 1, GOOD)
    other = jpeg((10, 200, 10))
    assert not store.put("rover", "m", 1, other)
    assert (roots[0] / "rover" / "m" / "1.jpg").read_bytes() == GOOD
    (roots[0] / "rover" / "m" / "2.jpg").write_bytes(GOOD[:50])        # a torn file from some crash
    assert store.put("rover", "m", 2, other)
    assert (roots[0] / "rover" / "m" / "2.jpg").read_bytes() == other


def test_a_failed_write_leaves_the_old_file_and_no_part_file(store, roots, monkeypatch):
    (roots[0] / "rover" / "m").mkdir(parents=True)
    (roots[0] / "rover" / "m" / "2.jpg").write_bytes(GOOD[:50])
    monkeypatch.setattr("robo.keyframes.store.os.replace", lambda *a: (_ for _ in ()).throw(OSError("disk full")))
    with pytest.raises(OSError):
        store.put("rover", "m", 2, GOOD)
    assert (roots[0] / "rover" / "m" / "2.jpg").read_bytes() == GOOD[:50]
    assert not list((roots[0] / "rover" / "m").glob(".*"))


def test_the_pulled_maps_are_the_second_place_to_look(store, roots):
    pulled(roots[1], "map-9", 5)
    pulled(roots[1], "map-9", 6, jpeg((1, 2, 3)))
    assert store.has("rover", "map-9", 5) and store.has("anyrobot", "map-9", 6)
    assert store.ids("rover", "map-9") == [5, 6]
    store.put("rover", "map-9", 7, GOOD)
    assert store.ids("rover", "map-9") == [5, 6, 7]


def test_the_oldest_maps_go_first_when_the_store_is_over_its_cap(roots, capfd):
    s = Store(*roots, cap_bytes=int(len(GOOD) * 4.5))
    t = [1000.0]
    for i, m in enumerate(("old", "mid", "new")):
        for k in (1, 2):
            assert s.put("rover", m, k, jpeg((i * 50, 9, 9), (64 + k, 48)))
            for f in (roots[0] / "rover" / m).glob("*.jpg"):
                os.utime(f, (t[0] + i, t[0] + i))
    # 6 pictures, cap 4.5: the oldest map goes, with a line in the log
    assert not (roots[0] / "rover" / "old").exists()
    assert (roots[0] / "rover" / "mid").exists() and (roots[0] / "rover" / "new").exists()
    assert s.dropped_maps == ["rover/old"]
    assert "dropped map rover/old" in capfd.readouterr().err
    assert s.size_bytes() <= s.cap_bytes


def test_the_map_being_written_is_never_dropped(roots):
    s = Store(*roots, cap_bytes=10)
    assert s.put("rover", "only", 1, GOOD)
    assert s.has("rover", "only", 1)


@pytest.mark.parametrize("robot,map_id,kid", [("..", "m", "1"), ("r", "..", "1"), ("r/x", "m", "1"), ("r", "m/x", "1"),
                                              ("", "m", "1"), ("r", "", "1"), ("r", "m", "-1"), ("r", "m", "1.5"),
                                              ("r", "m", "x"), ("r", "m", ""), ("r", "m", "1" * 10), (".r", "m", "1"),
                                              ("r", "m\n", "1"), ("r", "m", "٣"), ("a" * 65, "m", "1"),
                                              ("-r", "m", "1"), ("r", "m%2f", "1"), ("r", "m\x00", "1")])
def test_only_plain_names_pass(store, robot, map_id, kid):
    assert not valid_names(robot, map_id, kid)
    assert store.open_jpeg(robot, map_id, kid) is None
    assert not store.put(robot, map_id, kid, GOOD)


# -- the HTTP side -----------------------------------------------------------------------------------------
def test_a_picture_is_served_from_the_store_then_from_the_pulled_maps(srv, store, roots):
    store.put("rover", "map-1", 3, GOOD)
    other = jpeg((5, 5, 200))
    pulled(roots[1], "map-2", 4, other)
    code, hdr, body = get(srv, "/keyframes/rover/map-1/3.jpg")
    assert code == 200 and body == GOOD and hdr["Content-Type"] == "image/jpeg"
    assert hdr["Content-Length"] == str(len(GOOD)) and hdr["X-Content-Type-Options"] == "nosniff"
    code, _, body = get(srv, "/keyframes/rover/map-2/4.jpg")
    assert code == 200 and body == other
    store.put("rover", "map-2", 4, GOOD)               # the store comes first
    assert get(srv, "/keyframes/rover/map-2/4.jpg")[2] == GOOD
    assert get(srv, "/keyframes/rover/map-2/5.jpg")[0] == 404
    code, hdr, body = get(srv, "/keyframes/rover/map-1/3.jpg", "HEAD")
    assert code == 200 and body == b"" and hdr["Content-Length"] == str(len(GOOD))
    assert get(srv, "/keyframes/rover/map-1/003.jpg")[2] == GOOD       # an id with leading zeros is the same id


def test_the_index_and_health(srv, store, roots):
    store.put("rover", "map-1", 3, GOOD)
    pulled(roots[1], "map-1", 1)
    code, hdr, body = get(srv, "/keyframes/rover/map-1/index.json")
    assert code == 200 and json.loads(body) == {"robot": "rover", "map_id": "map-1", "count": 2, "keyframes": [1, 3]}
    assert get(srv, "/keyframes/rover/nope/index.json")[0] == 404
    code, hdr, body = get(srv, "/health")
    assert code == 200 and json.loads(body) == {"ok": True, "waiting": 0,
                                                "pulled_maps": {"served": 0, "maps": {}, "note": PULLED_NOTE}}


def test_a_picture_from_a_pulled_map_says_so(srv, store, roots, capsys):
    """robo-control#137: a pulled map is a copy of the rover's own files, served only as the fallback, and every
    picture that comes from it says so: the header, a count per map in /health, a log line for the first of a map."""
    store.put("rover", "map-1", 3, GOOD)
    pulled(roots[1], "map-1", 4)
    pulled(roots[1], "map-2", 7)
    code, hdr, _ = get(srv, "/keyframes/rover/map-1/3.jpg")
    assert code == 200 and hdr["X-Keyframe-Source"] == "mirror"
    for _ in range(3):
        code, hdr, body = get(srv, "/keyframes/rover/map-1/4.jpg")
        assert code == 200 and body == GOOD and hdr["X-Keyframe-Source"] == "pulled-map"
    assert get(srv, "/keyframes/rover/map-2/7.jpg")[1]["X-Keyframe-Source"] == "pulled-map"
    code, hdr, _ = get(srv, "/keyframes/rover/map-2/7.jpg", "HEAD")     # a HEAD sends no picture: not counted
    assert code == 200 and hdr["X-Keyframe-Source"] == "pulled-map"
    assert get(srv, "/keyframes/rover/map-1/9.jpg")[0] == 404
    health = json.loads(get(srv, "/health")[2])["pulled_maps"]
    assert health["served"] == 4 and health["maps"] == {"rover/map-1": 3, "rover/map-2": 1}
    log = capsys.readouterr().err
    assert log.count("from a pulled map") == 2 and "keyframe 4 of rover/map-1" in log and "pull-maps" in log
    assert "rover-bot#163" in log
    store.put("rover", "map-1", 4, jpeg((1, 2, 3)))                    # once the mirror has it, it is the mirror's
    assert get(srv, "/keyframes/rover/map-1/4.jpg")[1]["X-Keyframe-Source"] == "mirror"
    assert json.loads(get(srv, "/health")[2])["pulled_maps"]["served"] == 4


HOSTILE = [
    "/keyframes/../../etc/passwd",
    "/keyframes/rover/../../../etc/passwd",
    "/keyframes/rover/map-1/../../../../etc/passwd",
    "/keyframes/rover/map-1/../map-1/3.jpg",
    "/keyframes/rover/..%2f..%2fmap-1/3.jpg",
    "/keyframes/rover/map-1%2f..%2f..%2f3.jpg",
    "/keyframes/rover%2fx/map-1/3.jpg",
    "/keyframes/rover/map-1/3%2ejpg",
    "/keyframes/rover/map-1/%33.jpg",
    "/keyframes/rover/%2e%2e/3.jpg",
    "/keyframes/rover/%2E%2E%2F3.jpg",
    "/keyframes/rover/map-1/..%5c3.jpg",
    "//etc/passwd",
    "/etc/passwd",
    "/keyframes//etc/passwd",
    "/keyframes/rover/map-1//3.jpg",
    "/keyframes/rover//3.jpg",
    "/keyframes/rover/map-1/3.jpg?x=1",
    "/keyframes/rover/map-1/3.jpg#frag",
    "/keyframes/rover/map-1/3.JPG",
    "/keyframes/rover/map-1/3.jpg/",
    "/keyframes/rover/map-1/3.jpg/extra",
    "/keyframes/rover/map-1/-3.jpg",
    "/keyframes/rover/map-1/3.5.jpg",
    "/keyframes/rover/map-1/x.jpg",
    "/keyframes/rover/map-1/.jpg",
    "/keyframes/rover/map-1/3.jpg%00.png",
    "/keyframes/rover/.hidden/3.jpg",
    "/keyframes/.rover/map-1/3.jpg",
    "/keyframes/rover/map-1/é.jpg",
    "/keyframes/rover/map-1/index.json?x",
    "/keyframes/rover/map-1/",
    "/keyframes/rover/map-1",
    "/keyframes/rover/",
    "/keyframes/",
    "/keyframes",
    "/",
    "/health/",
    "/health?x",
    "/index.json",
    "http://evil/keyframes/rover/map-1/3.jpg",
    "*",
]


@pytest.mark.parametrize("path", HOSTILE)
def test_the_urls_it_does_not_serve_get_an_error_and_never_a_file(srv, store, path):
    store.put("rover", "map-1", 3, GOOD)
    request = f"GET {path} HTTP/1.0\r\n\r\n".encode("latin-1", "replace")
    code, _, body = raw(srv, request)
    assert code in (400, 404, 414), (path, code)
    assert GOOD not in body and b"root:" not in body


def test_a_listing_of_a_directory_is_never_given(srv, store):
    store.put("rover", "map-1", 3, GOOD)
    for p in ("/keyframes/rover", "/keyframes/rover/map-1/", "/keyframes/rover/map-1", "/keyframes/", "/"):
        code, _, body = get(srv, p)
        assert code == 404 and b"3.jpg" not in body


@pytest.mark.parametrize("method", ["POST", "PUT", "DELETE", "PATCH", "OPTIONS", "TRACE", "CONNECT"])
def test_only_get_and_head_are_answered(srv, store, method):
    store.put("rover", "map-1", 3, GOOD)
    code, hdr, body = raw(srv, f"{method} /keyframes/rover/map-1/3.jpg HTTP/1.0\r\nContent-Length: 4\r\n\r\nabcd".encode())
    assert code == 405 and hdr["Allow"] == "GET, HEAD" and GOOD not in body
    assert store.has("rover", "map-1", 3)


def test_an_unknown_method_is_refused_too(srv):
    code, _, _ = raw(srv, b"BREW /keyframes/rover/map-1/3.jpg HTTP/1.0\r\n\r\n")
    assert code in (400, 501)


def test_a_path_over_the_limit_is_refused(srv):
    code, _, _ = get(srv, "/keyframes/rover/map-1/" + "9" * 300 + ".jpg")
    assert code == 414


def test_a_symlinked_file_is_not_followed(srv, store, roots, tmp_path):
    secret = tmp_path / "secret.jpg"
    secret.write_bytes(GOOD)
    d = roots[0] / "rover" / "map-1"
    d.mkdir(parents=True)
    (d / "3.jpg").symlink_to(secret)
    assert get(srv, "/keyframes/rover/map-1/3.jpg")[0] == 404


def test_a_symlinked_directory_is_not_followed(srv, store, roots, tmp_path):
    outside = tmp_path / "outside"
    outside.mkdir()
    (outside / "3.jpg").write_bytes(GOOD)
    (roots[0] / "rover").mkdir(parents=True)
    (roots[0] / "rover" / "map-1").symlink_to(outside)
    (roots[0] / "linked").symlink_to(tmp_path / "outside")
    assert get(srv, "/keyframes/rover/map-1/3.jpg")[0] == 404
    assert get(srv, "/keyframes/linked/map-1/3.jpg")[0] == 404
    assert get(srv, "/keyframes/rover/map-1/index.json")[0] == 404
    # the pulled maps: a map directory, its objects directory and a picture, each a link out
    roots[1].mkdir()
    (outside / "objects").mkdir()
    (outside / "objects" / "kf-000003.jpg").write_bytes(GOOD)
    (roots[1] / "map-x").symlink_to(outside)
    assert get(srv, "/keyframes/rover/map-x/3.jpg")[0] == 404
    (roots[1] / "map-y" / "objects").mkdir(parents=True)
    (roots[1] / "map-y" / "objects" / "kf-000003.jpg").symlink_to(outside / "3.jpg")
    assert get(srv, "/keyframes/rover/map-y/3.jpg")[0] == 404
    (roots[1] / "map-z").mkdir()
    (roots[1] / "map-z" / "objects").symlink_to(outside / "objects")
    assert get(srv, "/keyframes/rover/map-z/3.jpg")[0] == 404
    assert get(srv, "/keyframes/rover/map-z/index.json")[0] == 404


def test_a_file_that_is_not_a_regular_file_or_is_too_big_is_not_served(srv, roots):
    d = roots[0] / "rover" / "map-1"
    d.mkdir(parents=True)
    os.mkfifo(d / "4.jpg")                                  # opening it must not hang the server
    (d / "5.jpg").mkdir()
    (d / "6.jpg").write_bytes(b"\xff\xd8\xff" + b"0" * (9 << 20))
    for n in (4, 5, 6):
        assert get(srv, f"/keyframes/rover/map-1/{n}.jpg")[0] == 404
    assert get(srv, "/health")[0] == 200


def test_a_client_that_stalls_is_cut_off(store, monkeypatch):
    monkeypatch.setattr(server_mod, "TIMEOUT_S", 0.5)
    s = Server(("127.0.0.1", 0), store)
    threading.Thread(target=s.serve_forever, daemon=True).start()
    try:
        with socket.create_connection(s.server_address, timeout=5) as c:
            c.sendall(b"GET /keyframes/rover/map-1/3.jp")        # and nothing more
            t0 = time.monotonic()
            assert c.recv(100) == b""                              # closed on us, no answer to half a request
            assert time.monotonic() - t0 < 3
        assert get(s, "/health")[0] == 200
    finally:
        s.shutdown()
        s.server_close()


def test_connections_over_the_limit_are_dropped_not_queued(store, monkeypatch):
    monkeypatch.setattr(server_mod, "MAX_CONNECTIONS", 2)
    monkeypatch.setattr(server_mod, "TIMEOUT_S", 3.0)
    s = Server(("127.0.0.1", 0), store)
    threading.Thread(target=s.serve_forever, daemon=True).start()
    held = [socket.create_connection(s.server_address, timeout=3) for _ in range(2)]
    try:
        time.sleep(0.3)
        code, _, body = get(s, "/health")
        assert code == 0 and body == b""                       # no answer: dropped
    finally:
        for c in held:
            c.close()
        time.sleep(0.3)
        assert get(s, "/health")[0] == 200                     # and served again when there is room
        s.shutdown()
        s.server_close()


# -- the follower: the bus in, the rover's pictures fetched, the store out ----------------------------------------
class Rover:
    """A stand-in for the rover's own HTTP server: /keyframes/<n>.jpg, failing the first `fail` requests with 500."""

    def __init__(self, pictures: dict[int, bytes], fail=0):
        self.pictures, self.fail, self.requests = pictures, fail, []
        rover = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                rover.requests.append(self.path)
                if self.path == "/keyframes/99.jpg":
                    self.send_response(302)
                    self.send_header("Location", "http://127.0.0.1:1/keyframes/1.jpg")
                    self.end_headers()
                    return
                if rover.fail > 0:
                    rover.fail -= 1
                    self.send_error(500)
                    return
                n = self.path.split("?")[0].removeprefix("/keyframes/").removesuffix(".jpg")
                data = rover.pictures.get(int(n)) if n.isdigit() else None
                if data is None:
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), H)
        self.base = f"http://127.0.0.1:{self.server.server_address[1]}"
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()


@pytest.fixture
def rover():
    r = Rover({1: GOOD, 2: jpeg((9, 99, 9)), 3: b"not a jpeg at all"})
    yield r
    r.close()


def kf(rover, n, map_id="map-1", url=None):
    return pb.Keyframe(map_id=map_id, id=n, image_url=url if url is not None else f"{rover.base}/keyframes/{n}.jpg")


def wait_until(cond, timeout=10.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.02)
    raise AssertionError("timed out")


def test_the_rovers_urls_are_checked_before_anything_is_fetched():
    for good in ("http://rover.local:8081/keyframes/12.jpg", "https://h/keyframes/0.jpg", "http://1.2.3.4/keyframes/5.jpg?x=1"):
        check_url(good)
    for bad in ("file:///etc/passwd", "ftp://h/keyframes/1.jpg", "http://h/other/1.jpg", "http://h/keyframes/../x/1.jpg",
                "http://h/keyframes/1.png", "http://h/keyframes/a.jpg", "http://h/keyframes/1/2.jpg", "http:///keyframes/1.jpg",
                "http://h/keyframes/٣.jpg", "http://h/api/keyframes/1.jpg", ""):
        with pytest.raises(FetchError):
            check_url(bad)


def test_a_fetch_checks_what_came_back(rover):
    assert fetch_jpeg(f"{rover.base}/keyframes/1.jpg") == GOOD
    with pytest.raises(FetchError, match="not a whole JPEG"):
        fetch_jpeg(f"{rover.base}/keyframes/3.jpg")
    with pytest.raises(FetchError):
        fetch_jpeg(f"{rover.base}/keyframes/7.jpg")                    # 404
    with pytest.raises(FetchError):
        fetch_jpeg(f"{rover.base}/keyframes/99.jpg")                   # a redirect is not followed
    assert rover.requests.count("/keyframes/99.jpg") == 1


def test_a_keyframe_is_fetched_with_a_few_retries_and_stored(rover, store):
    rover.fail = 2
    f = Follower(None, store, delays_s=(0.01, 0.01, 0.01))
    assert f.handle("rover", "map-1", 1, f"{rover.base}/keyframes/1.jpg")
    assert store.has("rover", "map-1", 1) and f.counts["stored"] == 1
    assert len(rover.requests) == 3


def test_a_keyframe_is_given_up_after_the_tries_and_nothing_bad_is_stored(rover, store, capfd):
    f = Follower(None, store, delays_s=(0.01, 0.01))
    assert not f.handle("rover", "map-1", 3, f"{rover.base}/keyframes/3.jpg")         # not a JPEG, three times
    assert len(rover.requests) == 3 and f.counts["gave_up"] == 1
    assert not store.has("rover", "map-1", 3)
    assert "keyframe 3 of map-1: not fetched after 3 tries" in capfd.readouterr().err


def test_every_keyframe_the_bus_announces_is_mirrored(monkeypatch, rover, store):
    wire = Wire(monkeypatch).start()
    try:
        f = Follower(wire.bus(), store, delays_s=(0.01,)).start()
        pub = wire.bus()
        time.sleep(0.5)
        pub.publish(robo_bus.map_keyframe_key("rover"), kf(rover, 1))
        wait_until(lambda: store.has("rover", "map-1", 1))
        pub.publish(robo_bus.map_keyframe_key("rover"), kf(rover, 2, map_id="map-2"))     # then on another map
        wait_until(lambda: store.has("rover", "map-2", 2))
        assert (store.store / "rover" / "map-2" / "2.jpg").read_bytes() == rover.pictures[2]
        before = len(rover.requests)
        pub.publish(robo_bus.map_keyframe_key("rover"), kf(rover, 1))            # announced again: not fetched again
        pub.publish(robo_bus.map_keyframe_key("rover"), kf(rover, 5, url="http://127.0.0.1:1/other/5.jpg"))
        pub.publish(robo_bus.map_keyframe_key("rover"), kf(rover, 6, map_id="../x"))
        pub.publish(robo_bus.map_keyframe_key("rover"), kf(rover, 7, url=""))
        wait_until(lambda: f.counts["refused"] >= 2 and f.counts["already_held"] >= 1)
        time.sleep(0.3)
        assert len(rover.requests) == before
        assert f.health()["stored"] == 2
        f.stop()
    finally:
        wire.close()


def test_a_robot_filter_and_a_keyframe_in_a_pulled_map_are_not_fetched(monkeypatch, rover, store, roots):
    pulled(roots[1], "map-1", 1)
    f = Follower(None, store, robots=frozenset({"rover"}), delays_s=())
    f.submit("rover", kf(rover, 1))
    assert f.counts["already_held"] == 1 and not f._queue
    f._on_msg(robo_bus.map_keyframe_key("biped"), kf(rover, 2))
    assert not f._queue
    f._on_msg(robo_bus.map_keyframe_key("rover"), kf(rover, 2))
    assert len(f._queue) == 1


# -- retries over the rover's ring (robo-control#137) ----------------------------------------------------------------
def test_the_retries_span_the_rovers_ring():
    from robo.record import RING_S
    assert sum(service_mod.RETRY_DELAYS_S) == RING_S
    assert service_mod.RETRY_DELAYS_S[0] <= 1.0 and max(service_mod.RETRY_DELAYS_S) <= 30.0


class Outage:
    """A fetch that fails for some keyframes for their first `fails` tries (a Wi-Fi gap), and answers otherwise."""

    def __init__(self, fails: dict[int, int]):
        self.fails, self.tries = dict(fails), collections.Counter()
        self.seen_at: dict[int, dict[int, int]] = {}         # the tries of every keyframe when n was first asked for

    def __call__(self, url: str) -> bytes:
        n = int(url.rsplit("/", 1)[1].removesuffix(".jpg"))
        self.seen_at.setdefault(n, dict(self.tries))
        self.tries[n] += 1
        if self.tries[n] <= self.fails.get(n, 0):
            raise FetchError(f"{url}: no route to host")
        return jpeg((n * 20 % 255, 40, 90))


def test_a_keyframe_announced_in_a_gap_is_fetched_once_the_link_is_back_and_holds_no_worker(store):
    gap = Outage({1: 6, 2: 6, 3: 6})                                # three keyframes lost to a gap of 6 tries each
    f = Follower(None, store, fetch=gap, delays_s=(0.3,) * 10)
    for n in (1, 2, 3, 4):
        f.submit("rover", pb.Keyframe(map_id="map-1", id=n, image_url=f"http://rover.local:8081/keyframes/{n}.jpg"))
    f.submit("rover", pb.Keyframe(map_id="map-1", id=1, image_url="http://rover.local:8081/keyframes/1.jpg"))
    assert f.counts["already_waiting"] == 1                                      # announced again while it waits
    for i in range(service_mod.WORKERS):
        f._threads.append(threading.Thread(target=f._work, daemon=True))
        f._threads[-1].start()
    try:
        wait_until(lambda: store.has("rover", "map-1", 4))
        assert all(gap.seen_at[4].get(n, 0) < 7 for n in (1, 2, 3))             # fetched while the three still waited
        wait_until(lambda: all(store.has("rover", "map-1", n) for n in (1, 2, 3)))
        assert [gap.tries[n] for n in (1, 2, 3, 4)] == [7, 7, 7, 1]
        assert f.counts["stored"] == 4 and f.counts["gave_up"] == 0 and f.health()["retrying"] == 0 and not f._held
    finally:
        f.stop()


def test_a_keyframe_is_given_up_after_the_ring_and_can_be_announced_again(store, capfd):
    gap = Outage({5: 100})
    clock = [1000.0]
    f = Follower(None, store, fetch=gap, delays_s=(1.0, 2.0, 4.0), clock=lambda: clock[0])
    f.submit("rover", pb.Keyframe(map_id="map-1", id=5, image_url="http://rover.local:8081/keyframes/5.jpg"))
    item = f._queue.popleft()
    results = []
    while True:
        results.append(f.try_once(item))
        if results[-1] is not None:
            break
        due, _, item = f._later.pop(0)
        assert due == clock[0] + f.delays_s[item[4] - 1]                         # the timetable, not a sleep
        clock[0] = due
    assert results == [None, None, None, False] and gap.tries[5] == 4
    assert f.counts["gave_up"] == 1 and f.counts["retries"] == 3 and not f._held and not f._later
    assert "keyframe 5 of map-1: not fetched after 4 tries over 7 s" in capfd.readouterr().err
    f.submit("rover", pb.Keyframe(map_id="map-1", id=5, image_url="http://rover.local:8081/keyframes/5.jpg"))
    assert len(f._queue) == 1                                                    # a later announcement tries again


# -- catch-up from the map archive (robo-control#137) ----------------------------------------------------------------
def grey(level: int) -> bytes:
    buf = io.BytesIO()
    Image.new("L", (32, 24), level).save(buf, "JPEG")
    return buf.getvalue()


def archive_line(map_id: str, n: int) -> dict:
    return {"id": n, "t_ns": 1, "keyframe": {"map_id": map_id, "id": n,
                                             "image_url": f"http://rover.local:8081/keyframes/{n}.jpg"}}


class RoverMaps:
    """The rover's keyframe server as it is: `/keyframes/<id>.jpg` of the map it is on only, the same ids in every map."""

    def __init__(self, maps: dict[str, dict[int, bytes]], on: str):
        self.maps, self.on, self.asked = maps, on, []

    def __call__(self, url: str) -> bytes:
        n = int(url.rsplit("/", 1)[1].removesuffix(".jpg"))
        self.asked.append((self.on, n))
        data = self.maps[self.on].get(n)
        if data is None:
            raise service_mod.NotThere(f"{url}: HTTP Error 404")
        return data


def run_workers(f):
    for _ in range(service_mod.WORKERS):
        f._threads.append(threading.Thread(target=f._work, daemon=True))
        f._threads[-1].start()


# -- asking the rover for the keyframes of a map nobody announced (rover-bot#164) --------------------------------------
def told(map_id: str, n: int, base="http://rover.local:8081") -> pb.Keyframe:
    return pb.Keyframe(map_id=map_id, id=n, station_id=n // 5, image_url=f"{base}/keyframes/{n}.jpg")


def graph(map_id: str, ids, part=1, parts=1) -> pb.MapStations:
    ids = sorted(ids)
    return pb.MapStations(map_id=map_id, part=part, parts=parts,
                          stations=[pb.Station(id=i // 5, keyframe_ids=ids[i:i + 5]) for i in range(0, len(ids), 5)])


class Mapper:
    """A mapper's answer to the query, and how often it was asked."""

    def __init__(self, maps: dict[str, list[int]]):
        self.maps, self.asked = maps, []

    def __call__(self, rid: str, map_id: str) -> list[pb.Keyframe]:
        self.asked.append(map_id)
        return [told(map_id, n) for n in self.maps.get(map_id, [])]


STATIONS_KEY = robo_bus.map_stations_key("rover")


def test_the_pictures_of_a_joined_map_are_asked_of_the_rover_and_fetched_slowly(store, monkeypatch, capfd):
    monkeypatch.setattr(service_mod, "ASKED_PER_PASS", 4)
    ids = list(range(10))
    rover = RoverMaps({"joined": {n: grey(10 * n) for n in ids}}, on="joined")
    mapper, clock = Mapper({"joined": ids}), [1000.0]
    f = Follower(None, store, fetch=rover, delays_s=(), clock=lambda: clock[0], ask=mapper)
    store.put("rover", "joined", 0, grey(0))
    f._on_stations(STATIONS_KEY, graph("joined", range(5), 1, 2))           # the graph in two parts
    f._on_stations(STATIONS_KEY, graph("joined", range(5, 10), 2, 2))
    f.ask_rover()
    assert mapper.asked == []                                                # no status names the map: not asked
    f.note_map("rover", "joined")
    f.ask_rover()
    assert mapper.asked == ["joined"] and [x[2] for x in f._queue] == [1, 2, 3, 4]     # 0 is held; a pass's worth
    assert f.health()["catchup"]["asked_of_rover"]["rover/joined"] == {"named": 10, "missing": 9, "told": 9}
    assert "names 9 keyframes not here: its mapper told of 10, 9 of them to fetch" in capfd.readouterr().err
    for _ in range(3):
        while f._queue:
            assert f.try_once(f._queue.popleft())
        f.ask_rover()
    assert store.ids("rover", "joined") == ids and mapper.asked == ["joined"]          # asked once
    clock[0] += 10 * service_mod.REASK_S
    f.note_map("rover", "joined")
    f.ask_rover()
    assert mapper.asked == ["joined"] and not f._queue                      # nothing missing: never again
    assert f.health()["catchup"]["asked_of_rover"]["rover/joined"]["missing"] == 0


def test_an_ordinary_run_asks_nothing(store):
    """Each keyframe is announced before its station joins the graph: it is held or waiting, so there is nothing to ask."""
    mapper = Mapper({"map-1": [1, 2]})
    f = Follower(None, store, fetch=lambda url: GOOD, delays_s=(1.0,), ask=mapper)
    for n in (1, 2):
        f._on_msg(robo_bus.map_keyframe_key("rover"), told("map-1", n))
    f._on_stations(STATIONS_KEY, graph("map-1", (1, 2)))
    f.ask_rover()
    assert mapper.asked == [] and len(f._queue) == 2


def test_a_mapper_that_does_not_answer_is_asked_seldom_and_a_map_left_is_not_fetched(store, capfd):
    mapper, clock = Mapper({}), [1000.0]
    rover = RoverMaps({"joined": {1: grey(10)}, "map-2": {1: grey(200)}}, on="map-2")
    f = Follower(None, store, fetch=rover, delays_s=(), clock=lambda: clock[0], ask=mapper)
    f._on_stations(STATIONS_KEY, graph("joined", (1,)))
    f.note_map("rover", "joined")
    for _ in range(5):
        f.ask_rover()
    assert mapper.asked == ["joined"] and not f._queue                      # an older mapper: as before, no picture
    assert capfd.readouterr().err.count("did not answer the question") == 1
    clock[0] += service_mod.REASK_S
    f.ask_rover()
    assert mapper.asked == ["joined"]                                       # its status is old: not known where it is
    f.note_map("rover", "joined")
    mapper.maps["joined"] = [1]                                              # deployed since
    f._ask = lambda rid, m: (f.note_map("rover", "map-2"), mapper(rid, m))[1]           # it leaves the map meanwhile
    f.ask_rover()
    assert mapper.asked == ["joined", "joined"] and not f._queue and rover.asked == []
    f._ask = mapper
    f._on_stations(STATIONS_KEY, graph("map-2", ()))                        # on map-2; then back on the joined one
    f.ask_rover()
    f._on_stations(STATIONS_KEY, graph("joined", (1,)))
    f.note_map("rover", "joined")
    f.ask_rover()
    assert mapper.asked == ["joined"] * 3 and [x[1:3] for x in f._queue] == [("joined", 1)]


def test_an_answer_for_another_map_and_a_picture_gone_for_good_are_left(store):
    clock = [1000.0]
    f = Follower(None, store, fetch=RoverMaps({"joined": {}}, on="joined"), delays_s=(0.0,) * 3, clock=lambda: clock[0],
                 ask=lambda rid, m: [told("map-1", 1), told("joined", 2)])
    f._on_stations(STATIONS_KEY, graph("joined", (2,)))
    f.note_map("rover", "joined")
    f.ask_rover()
    assert [x[1:3] for x in f._queue] == [("joined", 2)]
    assert f.try_once(f._queue.popleft()) is None and f.try_once(f._later.pop()[2]) is False     # 404 twice: gone
    f.ask_rover()
    assert f.counts["gone"] == 1 and not f._queue and f.counts["rover_asked"] == 1


def test_the_question_goes_over_the_bus(monkeypatch, rover, store):
    wire = Wire(monkeypatch).start()
    try:
        mapper = wire.bus()
        asked = []

        def answer(req):
            asked.append(req.map_id)
            return [told("joined", n, rover.base) for n in (1, 2)]

        mapper.serve(robo_bus.map_keyframe_key("rover"), answer, pb.MapRequest)
        f = Follower(wire.bus(), store, delays_s=(0.01,), catchup_s=0.1).start()          # with no archive
        time.sleep(0.5)
        mapper.publish(robo_bus.map_status_key("rover"), pb.MapStatus(map_id="joined"))
        mapper.publish(robo_bus.map_stations_key("rover"), graph("joined", (1, 2)))     # (the key in this test's namespace)
        wait_until(lambda: store.ids("rover", "joined") == [1, 2])
        assert asked == ["joined"]
        f.stop()
    finally:
        wire.close()


def test_the_mirror_fetches_what_the_archive_has_only_while_the_rover_is_on_that_map(store, capfd):
    rover = RoverMaps({"map-1": {n: grey(10 * n) for n in (1, 2, 3)}, "map-2": {n: grey(200 + n) for n in (1, 2, 3, 4)}},
                      on="map-2")
    archive = {("rover", "map-1"): [archive_line("map-1", n) for n in (1, 2, 3, 4)]}
    f = Follower(None, store, fetch=rover, delays_s=(0.01,) * 3, archive=lambda r, m: archive.get((r, m)))
    store.put("rover", "map-1", 1, grey(10))                       # heard live before the gap
    assert f.catch_up() == {}                                       # no map heard of the robot: nothing to compare
    f.note_map("rover", "map-1")
    f.note_map("rover", "map-2")                                    # the robot left map-1 for map-2
    rep = f.catch_up()[("rover", "map-1")]
    assert rep["missing"] == 3 and rep["state"].startswith("waiting: rover is on map map-2") and not f._queue
    assert rover.asked == []                                        # map-2's pictures have map-1's numbers: never asked
    f._on_msg(robo_bus.map_keyframe_key("rover"), pb.Keyframe(map_id="map-2", id=4,
                                                              image_url="http://rover.local:8081/keyframes/4.jpg"))
    f.submit("rover", pb.Keyframe(map_id="map-1", id=2, image_url="http://rover.local:8081/keyframes/2.jpg"))
    run_workers(f)
    try:
        wait_until(lambda: store.has("rover", "map-2", 4) and f.counts["not_on_map"] == 1)
        assert not store.has("rover", "map-1", 2) and ("map-2", 2) not in rover.asked   # a retry on another map: not asked
        assert "rover is on map map-2 now and serves only its pictures" in capfd.readouterr().err
        rover.on = "map-1"
        f.note_map("rover", "map-1")                                # back on map-1: the three are asked for
        rep = f.catch_up()[("rover", "map-1")]
        assert rep["missing"] == 3 and rep["state"] == "fetching"
        wait_until(lambda: store.has("rover", "map-1", 2) and store.has("rover", "map-1", 3) and f.counts["gone"] == 1)
        assert open(store.store / "rover" / "map-1" / "3.jpg", "rb").read() == grey(30)
        err = capfd.readouterr().err
        assert "keyframe 4 of map-1: gone for good: rover is on map-1 and has no picture of it (404)" in err
        assert rover.asked.count(("map-1", 4)) == 2                 # asked twice, then not again
        rep = f.catch_up()[("rover", "map-1")]
        assert rep == {"archive": 4, "held": 3, "missing": 0, "gone": 1, "state": "complete"}
        assert rover.asked.count(("map-1", 4)) == 2
        assert f.health()["catchup"]["maps"]["rover/map-1"]["gone"] == 1 and f.health()["catchup"]["on_map"] == {"rover": "map-1"}
    finally:
        f.stop()


def test_leaving_a_map_with_pictures_missing_is_logged_and_a_given_up_keyframe_is_asked_again_later(store, capfd):
    clock = [1000.0]
    archive ={("rover", "map-1"): [archive_line("map-1", 7)]}
    f = Follower(None, store, fetch=lambda url: (_ for _ in ()).throw(FetchError(f"{url}: no route to host")),
                 delays_s=(1.0,), archive=lambda r, m: archive.get((r, m)), clock=lambda: clock[0])
    f.note_map("rover", "map-1")
    assert f.catch_up()[("rover", "map-1")]["missing"] == 1 and len(f._queue) == 1
    item = f._queue.popleft()
    assert f.try_once(item) is None
    clock[0] += 1.0
    assert f.try_once(heapq_pop(f)) is False and f.counts["gave_up"] == 1      # the rover did not answer: given up
    f.catch_up()
    assert not f._queue                                             # not asked again at once ...
    clock[0] += service_mod.REASK_S
    f.note_map("rover", "map-1")
    f.catch_up()
    assert len(f._queue) == 1                                       # ... but after a while
    f._queue.clear()
    f._held.clear()
    capfd.readouterr()
    f.note_map("rover", "map-2")
    assert "rover is on map map-2 now (was map-1); 1 pictures of map-1 are not here" in capfd.readouterr().err


def heapq_pop(f):
    import heapq
    return heapq.heappop(f._later)[2]


# -- the pace of the catch-up (rover-bot#164) -------------------------------------------------------------------------
def queued_ids(f) -> list[int]:
    return [x[2] for x in f._queue]


def drain(f) -> list[int]:
    """Try everything queued, in order; the ids tried."""
    tried = []
    while f._queue:
        item = f._queue.popleft()
        tried.append(item[2])
        f.try_once(item)
    return tried


def test_a_map_of_600_is_caught_up_a_pass_at_a_time_in_order(store, capfd):
    lines, clock = [archive_line("map-1", n) for n in range(600)], [1000.0]
    f = Follower(None, store, fetch=lambda url: GOOD, archive=lambda r, m: lines, clock=lambda: clock[0])
    tried, passes = [], 0
    while len(tried) < 600:
        f.note_map("rover", "map-1")
        rep = f.catch_up()[("rover", "map-1")]
        assert len(f._queue) == min(service_mod.ASKED_PER_PASS, 600 - len(tried)) and rep["state"] == "fetching"
        assert rep["missing"] == 600 - len(tried)
        tried += drain(f)
        passes += 1
        clock[0] += service_mod.CATCHUP_S
    assert passes == 15 and tried == list(range(600)) and f.counts["catchup_asked"] == 600
    assert capfd.readouterr().err.count("catch-up rover/map-1") == 5            # once a PROGRESS_S, not once a pass
    f.note_map("rover", "map-1")
    assert f.catch_up()[("rover", "map-1")]["state"] == "complete" and not f._queue
    assert "0 missing (complete)" in capfd.readouterr().err                     # the end is said at once


def test_what_is_in_flight_takes_the_room_and_a_long_retry_does_not(store):
    lines, clock = [archive_line("map-1", n) for n in range(100)], [1000.0]
    def fail(url):
        raise FetchError(f"{url}: no route to host")
    f = Follower(None, store, fetch=fail, delays_s=(30.0,), archive=lambda r, m: lines, clock=lambda: clock[0])
    f.note_map("rover", "map-1")
    f.catch_up()
    f.catch_up()                                              # a slow link: nothing has left the queue
    assert queued_ids(f) == list(range(40))
    f._on_msg(robo_bus.map_keyframe_key("rover"), told("map-1", 500))       # announced: queued whatever the pace
    assert queued_ids(f)[-1] == 500
    f._queue.pop()
    f._held.discard(("rover", "map-1", 500))
    for _ in range(10):
        f.try_once(f._queue.popleft())                        # ten wait 30 s, longer than a pass: out of the way
    f.catch_up()
    assert queued_ids(f) == list(range(10, 50))
    clock[0] += 15.0                                          # now they are due within a pass: they count
    f.note_map("rover", "map-1")
    for _ in range(5):
        f._held.discard(f._queue.popleft()[:3])
    f.catch_up()
    assert len(f._queue) == 35 and len(f._later) == 10


def test_the_catch_up_and_the_asking_share_the_room_of_a_pass(store):
    lines = [archive_line("map-1", n) for n in range(30)]
    f = Follower(None, store, fetch=lambda url: GOOD, archive=lambda r, m: lines,
                 ask=lambda rid, m: [told("map-1", n) for n in range(100)])
    f.note_map("rover", "map-1")
    f._on_stations(STATIONS_KEY, graph("map-1", range(100)))
    queued = collections.Counter()
    f.catch_up(queued)
    drain(f)                                                  # fetched before the rover is asked: still one pass
    f.ask_rover(queued)
    assert queued_ids(f) == list(range(30, 40)) and queued["rover"] == 40 and f.counts["rover_told"] == 10
    drain(f)
    queued = collections.Counter()                            # the next pass
    lines.clear()
    f.catch_up(queued)
    f.ask_rover(queued)
    assert queued_ids(f) == list(range(40, 80))


def test_given_up_and_unusable_keyframes_do_not_keep_the_others_out(store):
    lines, clock = [archive_line("map-1", n) for n in range(150)], [1000.0]
    for x in lines[:45]:
        x["keyframe"]["image_url"] = ""                       # unusable: takes no room
    def fetch(url):
        if int(url.rsplit("/", 1)[1].removesuffix(".jpg")) < 95:
            raise FetchError(f"{url}: not a whole JPEG")
        return GOOD
    f = Follower(None, store, fetch=fetch, delays_s=(), archive=lambda r, m: lines, clock=lambda: clock[0])

    def one_pass():
        f.note_map("rover", "map-1")
        f.catch_up()
        tried = drain(f)
        clock[0] += service_mod.CATCHUP_S
        return tried

    assert one_pass() == list(range(45, 85))                  # given up
    assert one_pass() == list(range(85, 125))                 # the next ones, not the same again
    clock[0] += service_mod.REASK_S                           # those given up may be asked again ...
    assert one_pass() == list(range(125, 150)) + list(range(45, 60))     # ... after the ones never tried


def test_the_catch_up_asks_the_map_archive_over_http(tmp_path):
    from robo.maps.server import Server as MapsServer
    from robo.maps.store import Archive
    a = Archive(tmp_path / "archive")
    a.append_keyframes("rover", "map-1", [archive_line("map-1", 1), archive_line("map-1", 2)])
    s = MapsServer(("127.0.0.1", 0), a)
    threading.Thread(target=s.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{s.server_address[1]}"
    try:
        assert [x["id"] for x in service_mod.archive_keyframes(base, "rover", "map-1")] == [1, 2]
        assert service_mod.archive_keyframes(base, "rover", "map-9") is None          # a map it does not keep
        assert service_mod.archive_keyframes(base, "rover", "../x") is None           # never asked
        assert service_mod.line_keyframe(archive_line("map-1", 2)).image_url.endswith("/keyframes/2.jpg")
    finally:
        s.shutdown()
        s.server_close()
    with pytest.raises(FetchError):
        service_mod.archive_keyframes(base, "rover", "map-1", timeout_s=1.0)      # the archive is down
    from robo.keyframes.__main__ import parser
    assert parser().parse_args([]).archive_url == "http://127.0.0.1:7454"

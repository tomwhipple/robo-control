"""The console's keyframe pictures when the rover is off: the fall back to the lab server's mirror (robo-control#125)."""
import threading

import pytest

from robo.console import keyframe_images as ki
from robo.console.keyframe_images import FROM_MIRROR, KeyframeImages, mirror_address, mirror_url
from robo.console.settings import Settings
from robo.keyframes.server import Server
from robo.keyframes.store import Store
from tests.test_console_map import feed, hover, run, tab  # noqa: F401  (fixtures)
from tests.test_console_map_viewpoint import click
from tests.test_keyframes_mirror import GOOD, Rover, jpeg

pytestmark = pytest.mark.timeout(90)

DEAD = "http://127.0.0.1:9"                   # nothing listens there: the rover is off
PIC = jpeg((20, 120, 220), (80, 60))


@pytest.fixture
def mirror(tmp_path):
    store = Store(tmp_path / "store", tmp_path / "maps")
    s = Server(("127.0.0.1", 0), store)
    threading.Thread(target=s.serve_forever, daemon=True).start()
    s.base, s.kfs = f"http://127.0.0.1:{s.server_address[1]}", store
    yield s
    s.shutdown()
    s.server_close()


@pytest.fixture
def rover_on():
    r = Rover({1: PIC})
    yield r
    r.close()


class Clock:
    t = 100.0

    def __call__(self):
        return self.t


def images(qtbot, mirror_base, clock=None):
    im = KeyframeImages(mirror=mirror_base, **({"clock": clock} if clock else {}))
    return im


def fetch(qtbot, im, url, ref):
    im.get(url, ref)
    qtbot.waitUntil(lambda: not im.pending(url), timeout=10000)
    return im.get(url, ref)


def test_a_picture_the_rover_cannot_give_comes_from_the_mirror(qtbot, mirror):
    mirror.kfs.put("rover", "map-1", 7, PIC)
    im = images(qtbot, mirror.base)
    url = f"{DEAD}/keyframes/7.jpg"
    img = fetch(qtbot, im, url, ("rover", "map-1", 7))
    assert img is not None and (img.width(), img.height()) == (80, 60)
    assert im.source(url) == "mirror" and im.note(url) == FROM_MIRROR == "from the lab server's copy"
    assert im.problem(url) == ""


def test_a_picture_of_a_pulled_map_comes_from_the_mirror_with_no_import(qtbot, mirror):
    d = mirror.kfs.maps / "map-9" / "objects"
    d.mkdir(parents=True)
    (d / "kf-000012.jpg").write_bytes(PIC)
    im = images(qtbot, mirror.base)
    assert fetch(qtbot, im, f"{DEAD}/keyframes/12.jpg", ("rover", "map-9", 12)) is not None


def test_a_rover_that_answers_is_the_source_and_the_mirror_is_not_asked(qtbot, mirror, rover_on, monkeypatch):
    asked = []
    real = ki._get
    monkeypatch.setattr(ki, "_get", lambda url, who: (asked.append(url), real(url, who))[1])
    mirror.kfs.put("rover", "map-1", 1, GOOD)
    im = images(qtbot, mirror.base)
    url = f"{rover_on.base}/keyframes/1.jpg"
    assert fetch(qtbot, im, url, ("rover", "map-1", 1)) is not None
    assert im.source(url) == "rover" and im.note(url) == "" and asked == [url]


def test_neither_having_it_says_both(qtbot, mirror):
    im = images(qtbot, mirror.base)
    url = f"{DEAD}/keyframes/7.jpg"
    assert fetch(qtbot, im, url, ("rover", "map-1", 7)) is None
    assert im.problem(url) == "the rover is off and the lab server has no copy of keyframe 7 of map map-1"


def test_a_rover_that_answers_with_an_error_and_no_copy_says_so(qtbot, mirror, rover_on):
    im = images(qtbot, mirror.base)
    url = f"{rover_on.base}/keyframes/8.jpg"                     # the rover answers 404
    assert fetch(qtbot, im, url, ("rover", "map-1", 8)) is None
    assert im.problem(url) == "neither the rover (HTTP 404) nor the lab server has keyframe 8 of map map-1"
    mirror.kfs.put("rover", "map-1", 9, PIC)
    url = f"{rover_on.base}/keyframes/9.jpg"
    assert fetch(qtbot, im, url, ("rover", "map-1", 9)) is not None and im.source(url) == "mirror"


def test_a_mirror_that_is_down_too_is_said(qtbot):
    im = images(qtbot, DEAD)
    url = f"{DEAD}/keyframes/7.jpg"
    assert fetch(qtbot, im, url, ("rover", "map-1", 7)) is None
    p = im.problem(url)
    assert "keyframe 7 of map map-1" in p and "the rover is off" in p and "the lab server did not answer either" in p


def test_no_mirror_keeps_the_old_words_and_the_mirror_is_never_asked(qtbot, monkeypatch):
    asked = []
    real = ki._get
    monkeypatch.setattr(ki, "_get", lambda url, who: (asked.append(url), real(url, who))[1])
    im = images(qtbot, "")
    url = f"{DEAD}/keyframes/7.jpg"
    assert fetch(qtbot, im, url, ("rover", "map-1", 7)) is None
    assert im.problem(url).startswith("could not fetch: the rover did not answer, it may be off")
    assert asked == [url]
    im2 = images(qtbot, "http://127.0.0.1:1")                    # a mirror, but no keyframe's identity: nothing to ask
    assert fetch(qtbot, im2, f"{DEAD}/keyframes/8.jpg", None) is None and asked[-1] == f"{DEAD}/keyframes/8.jpg"
    assert len(asked) == 2


def test_a_dead_rover_is_not_asked_again_for_every_picture(qtbot, mirror, monkeypatch):
    asked = []
    real = ki._get
    monkeypatch.setattr(ki, "_get", lambda url, who: (asked.append(url), real(url, who))[1])
    for n in (1, 2, 3):
        mirror.kfs.put("rover", "map-1", n, jpeg((n * 40, 9, 9)))
    clock = Clock()
    im = images(qtbot, mirror.base, clock)
    rover_asked = lambda: [u for u in asked if u.startswith(DEAD)]            # noqa: E731
    assert fetch(qtbot, im, f"{DEAD}/keyframes/1.jpg", ("rover", "map-1", 1)) is not None
    assert len(rover_asked()) == 1
    clock.t += 5
    assert fetch(qtbot, im, f"{DEAD}/keyframes/2.jpg", ("rover", "map-1", 2)) is not None
    assert len(rover_asked()) == 1, "remembered as off: straight to the mirror"
    clock.t += ki.DOWN_S
    assert fetch(qtbot, im, f"{DEAD}/keyframes/3.jpg", ("rover", "map-1", 3)) is not None
    assert len(rover_asked()) == 2, "asked again after a minute"


def test_a_rover_that_comes_on_is_used_again(qtbot, mirror, rover_on):
    mirror.kfs.put("rover", "map-1", 1, GOOD)
    clock = Clock()
    im = images(qtbot, mirror.base, clock)
    host = rover_on.base.removeprefix("http://")
    im._down[host] = clock.t - 1                                          # it was off, the minute is over
    url = f"{rover_on.base}/keyframes/1.jpg"
    assert fetch(qtbot, im, url, ("rover", "map-1", 1)) is not None
    assert im.source(url) == "rover" and host not in im._down


def test_the_mirror_address_setting(tmp_path, monkeypatch):
    monkeypatch.delenv("ROBO_KEYFRAME_MIRROR", raising=False)
    cfg = Settings.machine(tmp_path)
    assert mirror_address() == mirror_address(cfg) == "http://mira:7453"
    cfg.set("keyframe_mirror", "http://lab:9000/")
    assert mirror_address(cfg) == "http://lab:9000"
    cfg.set("keyframe_mirror", "")
    assert mirror_address(cfg) == ""                                       # empty turns the fallback off
    monkeypatch.setenv("ROBO_KEYFRAME_MIRROR", "http://other:1")
    cfg.set("keyframe_mirror", "")
    assert mirror_address(cfg) == "http://other:1"                         # the environment wins
    monkeypatch.setenv("ROBO_KEYFRAME_MIRROR", "")
    cfg.set("keyframe_mirror", "http://lab:9000")
    assert mirror_address(cfg) == ""
    monkeypatch.setenv("ROBO_KEYFRAME_MIRROR", "ftp://x")
    assert mirror_address(cfg) == ""                                       # only http(s)


def test_the_mirror_url_is_quoted():
    assert mirror_url("http://m:1", ("rover", "map-1", 5)) == "http://m:1/keyframes/rover/map-1/5.jpg"
    assert "/" not in mirror_url("http://m:1", ("a/b", "..", 5)).split("/keyframes/", 1)[1].split("/", 2)[0]


# -- the Map tab ---------------------------------------------------------------------------------------------
def test_the_map_tab_shows_the_mirrors_picture_and_says_where_it_came_from(qtbot, tab, run, mirror):
    tab.images.mirror = mirror.base
    feed(tab, run)
    crate = next(o for o in tab.model.objects.values() if o.label == "crate")
    for kid in crate.keyframe_ids:
        kf = tab.model.keyframes[kid]
        kf.image_url = f"{DEAD}/keyframes/{kid}.jpg"
        mirror.kfs.put(tab.d.id, kf.map_id, kid, PIC)
    click(tab, crate.x_m, crate.y_m)
    qtbot.waitUntil(lambda: tab.frame_panel.image is not None, timeout=8000)
    assert tab.frame_note.isVisible() and tab.frame_note.text() == FROM_MIRROR
    hover(tab, crate.x_m, crate.y_m)
    qtbot.waitUntil(lambda: tab.peek.image is not None, timeout=8000)
    assert tab.peek.note == FROM_MIRROR


def test_the_map_tab_says_the_rover_is_off_and_the_lab_server_has_no_copy(qtbot, tab, run, mirror):
    tab.images.mirror = mirror.base
    feed(tab, run)
    crate = next(o for o in tab.model.objects.values() if o.label == "crate")
    for kid in crate.keyframe_ids:
        tab.model.keyframes[kid].image_url = f"{DEAD}/keyframes/{kid}.jpg"
    click(tab, crate.x_m, crate.y_m)
    qtbot.waitUntil(lambda: "no copy" in tab.frame_note.text().replace("\n", " "), timeout=8000)
    kid = tab._frames[tab._frame_i].keyframe.id
    note = tab.frame_note.text().replace("\n", " ")
    assert f"the rover is off and the lab server has no copy of keyframe {kid} of map {tab.model.map_id}" in note
    assert tab.frame_panel.image is None


def test_a_keyframe_a_simulator_on_another_machine_announced_on_loopback_is_fetched_at_that_machine(qtbot, monkeypatch):
    """A lab simulator's mapper announces its keyframes at 127.0.0.1 (its own machine); a console that reached the simulator's
    adapter at the lab server fetches them there, as it does the camera streams (robo-control#153)."""
    asked = []

    def get(url, who):
        asked.append(url)
        raise ki._Fail("off", "test")

    monkeypatch.setattr(ki, "_get", get)
    im = images(qtbot, "")
    im.connect = ["tcp/192.0.2.7:7449"]
    url = "http://127.0.0.1:41234/keyframes/3.jpg"
    assert fetch(qtbot, im, url, ("rover", "map-1", 3)) is None
    assert asked == ["http://192.0.2.7:41234/keyframes/3.jpg"]
    im2 = images(qtbot, "")                       # a console on the simulator's own machine: the URL as announced
    im2.connect = ["tcp/127.0.0.1:7449"]
    asked.clear()
    fetch(qtbot, im2, url, ("rover", "map-1", 3))
    assert asked == [url]

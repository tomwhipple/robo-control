"""Keyframe pictures for the Map tab: each `Keyframe.image_url` fetched once, off the GUI thread, and kept.

`get(url, ref)` answers at once: the picture, or None while it is being fetched (the first ask starts the fetch) or
when it could not be had (`problem(url)` says why; it is asked for again after RETRY_S). `loaded(url)` is emitted when
a fetch ends either way.

The rover is on only during floor sessions, so a picture the rover does not give comes from the lab server's mirror
(`robo.keyframes`, docs/lab-server.md) when `ref` = (robot id, map id, keyframe id) says which keyframe it is and a
mirror address is set (`mirror_address`). A rover that did not answer is remembered as off for DOWN_S, and its pictures
are asked of the mirror at once, so a dead rover costs one timeout a minute and not one a picture. `source(url)` says
which of the two the picture came from.
"""
from __future__ import annotations

import os
import time
import urllib.error
import urllib.parse
import urllib.request
from collections import OrderedDict
from concurrent.futures import ThreadPoolExecutor

from PyQt6.QtCore import QObject, pyqtSignal
from PyQt6.QtGui import QImage

from robo.endpoints import reachable_url

TIMEOUT_S = 3.0
KEEP = 64                  # pictures kept, the least recently asked for dropped first
RETRY_S = 10.0             # a picture that could not be had is asked for again after this
DOWN_S = 60.0              # a rover that did not answer is not asked again for this long
MAX_BYTES = 8 << 20
DEFAULT_MIRROR = "http://mira:7453"
MIRROR_ENV = "ROBO_KEYFRAME_MIRROR"
MIRROR_KEY = "keyframe_mirror"          # in console.json (this machine's console settings)
FROM_MIRROR = "from the lab server's copy"

Ref = tuple[str, str, int]              # robot id, map id, keyframe id


def mirror_address(machine=None) -> str:
    """The mirror's base address: $ROBO_KEYFRAME_MIRROR (empty: no fallback), else the console setting `keyframe_mirror`
    of console.json (`machine`: robo.console.settings.Settings.machine()), else http://mira:7453."""
    raw = os.environ.get(MIRROR_ENV)
    if raw is None:
        saved = machine.get(MIRROR_KEY) if machine is not None else None
        raw = DEFAULT_MIRROR if saved is None else str(saved)
    raw = raw.strip().rstrip("/")
    return raw if raw.startswith(("http://", "https://")) else ""


def mirror_url(mirror: str, ref: Ref) -> str:
    robot, map_id, kid = ref
    q = urllib.parse.quote
    return f"{mirror}/keyframes/{q(robot, safe='')}/{q(map_id, safe='')}/{int(kid)}.jpg"


class _Fail(Exception):
    def __init__(self, kind: str, text: str) -> None:
        super().__init__(text)
        self.kind, self.text = kind, text        # kind: "off" (no answer), "http" (an answer that was an error), "other"


def _get(url: str, who: str) -> QImage:
    """The picture at url, or _Fail."""
    try:
        with urllib.request.urlopen(url, timeout=TIMEOUT_S) as resp:
            data = resp.read(MAX_BYTES + 1)
    except urllib.error.HTTPError as err:
        raise _Fail("http", f"HTTP {err.code}") from err
    except OSError as err:           # URLError, a timeout, a refused or reset connection
        raise _Fail("off", f"{type(err).__name__}") from err
    except Exception as err:
        raise _Fail("other", type(err).__name__) from err
    if len(data) > MAX_BYTES:
        raise _Fail("other", "too large")
    img = QImage.fromData(data)
    if img.isNull():
        raise _Fail("other", "not a picture")
    return img


class KeyframeImages(QObject):
    loaded = pyqtSignal(str)
    _done = pyqtSignal(str, object, str, str)      # from a worker: url, QImage or None, problem, source

    def __init__(self, parent: QObject | None = None, clock=time.monotonic, mirror: str | None = None) -> None:
        """`mirror`: the lab server's mirror address, "" for none; None reads it (mirror_address)."""
        super().__init__(parent)
        self.clock = clock
        self.mirror = mirror_address() if mirror is None else mirror.strip().rstrip("/")
        self._images: OrderedDict[str, QImage] = OrderedDict()
        self._sources: dict[str, str] = {}
        self._problems: dict[str, tuple[str, float]] = {}
        self._pending: set[str] = set()
        self._down: dict[str, float] = {}          # rover host -> asked again after this time
        self._pool = ThreadPoolExecutor(max_workers=3, thread_name_prefix="keyframe-image")
        self._done.connect(self._finish)
        # The bus endpoints the console connected to: a keyframe announced on loopback (a simulator's mapper on another
        # machine, the lab server's) is fetched at that machine, like a camera (robo.endpoints.reachable_url).
        self.connect: list[str] = []

    def get(self, url: str, ref: Ref | None = None) -> QImage | None:
        img = self._images.get(url)
        if img is not None:
            self._images.move_to_end(url)
            return img
        failed = self._problems.get(url)
        if failed is not None and self.clock() - failed[1] >= RETRY_S:
            del self._problems[url]
            failed = None
        if failed is None and url not in self._pending:
            if not url.startswith(("http://", "https://")):
                self._problems[url] = ("not an http address", float("inf"))
            else:
                self._pending.add(url)
                self._pool.submit(self._fetch, url, ref)
        return None

    def pending(self, url: str) -> bool:
        return url in self._pending

    def problem(self, url: str) -> str:
        return self._problems.get(url, ("", 0.0))[0]

    def source(self, url: str) -> str:
        """"rover" or "mirror" for a picture held, else ""."""
        return self._sources.get(url, "") if url in self._images else ""

    def note(self, url: str) -> str:
        """What to say under a picture that is held: where it came from when that is the mirror, else nothing."""
        return FROM_MIRROR if self.source(url) == "mirror" else ""

    def close(self) -> None:
        self._pool.shutdown(wait=False, cancel_futures=True)

    # -- the worker ----------------------------------------------------------------------------------------
    def _rover_to_ask(self, host: str) -> bool:
        """False while the rover is remembered as off. The first ask after that time claims the probe: the others keep
        going to the mirror until it answers or its time runs out."""
        now = self.clock()
        until = self._down.get(host)
        if until is None:
            return True
        if now < until:
            return False
        self._down[host] = now + TIMEOUT_S + 1
        return True

    def _fetch(self, url: str, ref: Ref | None) -> None:
        img, problem, source = None, "", ""
        try:
            img, source, problem = self._fetch_either(url, ref)
        except Exception as err:
            problem = f"could not fetch ({type(err).__name__})"
        try:
            self._done.emit(url, img, problem, source)
        except RuntimeError:          # the console closed meanwhile
            pass

    def _fetch_either(self, url: str, ref: Ref | None) -> tuple[QImage | None, str, str]:
        url = reachable_url(url, self.connect)
        host = urllib.parse.urlsplit(url).netloc
        rover: _Fail | None = None
        if self._rover_to_ask(host):
            try:
                img = _get(url, "rover")
                self._down.pop(host, None)
                return img, "rover", ""
            except _Fail as f:
                rover = f
                if f.kind == "off":
                    self._down[host] = self.clock() + DOWN_S
                elif f.kind == "http":
                    self._down.pop(host, None)         # it answered: it is on
        else:
            rover = _Fail("off", "remembered as off")
        use_mirror = bool(self.mirror) and ref is not None and bool(ref[1])
        if not use_mirror:
            return None, "", self._rover_problem(rover)
        robot, map_id, kid = ref
        try:
            return _get(mirror_url(self.mirror, ref), "mirror"), "mirror", ""
        except _Fail as m:
            return None, "", self._both_problem(rover, m, map_id, kid)

    @staticmethod
    def _rover_problem(f: _Fail) -> str:
        if f.kind == "http":
            return f"could not fetch: the rover has no such picture ({f.text})"
        if f.kind == "off":
            return f"could not fetch: the rover did not answer, it may be off ({f.text})"
        return f"could not fetch ({f.text})"

    @staticmethod
    def _both_problem(rover: _Fail, mirror: _Fail, map_id: str, kid: int) -> str:
        what = f"keyframe {kid} of map {map_id}"
        if mirror.kind == "http" and mirror.text == "HTTP 404":
            if rover.kind == "off":
                return f"the rover is off and the lab server has no copy of {what}"
            return f"neither the rover ({rover.text}) nor the lab server has {what}"
        if mirror.kind == "http":
            theirs = f"the lab server answered {mirror.text}"
        elif mirror.kind == "off":
            theirs = f"the lab server did not answer either ({mirror.text})"
        else:
            theirs = f"the lab server's copy: {mirror.text}"
        mine = ("the rover is off" if rover.kind == "off" else
                f"the rover has no such picture ({rover.text})" if rover.kind == "http" else f"the rover: {rover.text}")
        return f"could not fetch {what}: {mine}; {theirs}"

    def _finish(self, url: str, img: QImage | None, problem: str, source: str) -> None:
        self._pending.discard(url)
        if img is None:
            self._problems[url] = (problem, self.clock())
        else:
            self._images[url] = img
            self._sources[url] = source
            while len(self._images) > KEEP:
                old, _ = self._images.popitem(last=False)
                self._sources.pop(old, None)
        self.loaded.emit(url)

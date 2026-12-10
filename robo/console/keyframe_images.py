"""Keyframe pictures for the Map tab: each `Keyframe.image_url` fetched once, off the GUI thread, and kept.

`get(url)` answers at once: the picture, or None while it is being fetched (the first ask starts the fetch) or when
it could not be had (`problem(url)` says why; it is asked for again after RETRY_S). `loaded(url)` is emitted when a
fetch ends either way.
"""
from __future__ import annotations

import time
import urllib.error
import urllib.request
from collections import OrderedDict
from concurrent.futures import ThreadPoolExecutor

from PyQt6.QtCore import QObject, pyqtSignal
from PyQt6.QtGui import QImage

TIMEOUT_S = 3.0
KEEP = 64                  # pictures kept, the least recently asked for dropped first
RETRY_S = 10.0             # a picture that could not be had is asked for again after this
MAX_BYTES = 8 << 20


class KeyframeImages(QObject):
    loaded = pyqtSignal(str)
    _done = pyqtSignal(str, object, str)      # from a worker: url, QImage or None, problem

    def __init__(self, parent: QObject | None = None, clock=time.monotonic) -> None:
        super().__init__(parent)
        self.clock = clock
        self._images: OrderedDict[str, QImage] = OrderedDict()
        self._problems: dict[str, tuple[str, float]] = {}
        self._pending: set[str] = set()
        self._pool = ThreadPoolExecutor(max_workers=3, thread_name_prefix="keyframe-image")
        self._done.connect(self._finish)

    def get(self, url: str) -> QImage | None:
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
                self._pool.submit(self._fetch, url)
        return None

    def pending(self, url: str) -> bool:
        return url in self._pending

    def problem(self, url: str) -> str:
        return self._problems.get(url, ("", 0.0))[0]

    def close(self) -> None:
        self._pool.shutdown(wait=False, cancel_futures=True)

    def _fetch(self, url: str) -> None:
        img, problem = None, ""
        try:
            with urllib.request.urlopen(url, timeout=TIMEOUT_S) as resp:
                data = resp.read(MAX_BYTES + 1)
            if len(data) > MAX_BYTES:
                problem = "too large"
            else:
                img = QImage.fromData(data)
                if img.isNull():
                    img, problem = None, "not a picture"
        except urllib.error.HTTPError as err:
            problem = f"could not fetch: the rover has no such picture (HTTP {err.code})"
        except OSError as err:           # URLError, a timeout, a refused or reset connection
            problem = f"could not fetch: the rover did not answer, it may be off ({type(err).__name__})"
        except Exception as err:
            problem = f"could not fetch ({type(err).__name__})"
        try:
            self._done.emit(url, img, problem)
        except RuntimeError:          # the console closed meanwhile
            pass

    def _finish(self, url: str, img: QImage | None, problem: str) -> None:
        self._pending.discard(url)
        if img is None:
            self._problems[url] = (problem, self.clock())
        else:
            self._images[url] = img
            while len(self._images) > KEEP:
                self._images.popitem(last=False)
        self.loaded.emit(url)

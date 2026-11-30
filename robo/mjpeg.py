"""MJPEG over HTTP (`multipart/x-mixed-replace`), the lab's camera format (docs/interfaces.md §6). Standard library
only: the recorder (robo/logger/video.py) and the vision tools (robo/lab), which may run in another venv, share it."""
from __future__ import annotations

import threading
import time
import urllib.request
from typing import Any, Iterator


def boundary_of(content_type: str) -> str | None:
    for part in content_type.split(";"):
        part = part.strip()
        if part.startswith("boundary="):
            return part[len("boundary="):].strip('"')
    return None


def parse_parts(resp: Any, boundary: str | None, stop: threading.Event) -> Iterator[tuple[bytes, dict[str, str], int]]:
    """Yield `(jpeg, headers, rx_ns)` for each part of a multipart/x-mixed-replace stream."""
    marker = b"--" + boundary.encode() if boundary else None
    while not stop.is_set():
        line = resp.readline()
        if not line:
            raise ConnectionError("stream ended")
        if marker is not None and not line.startswith(marker):
            continue
        headers: dict[str, str] = {}
        while True:
            h = resp.readline()
            if not h:
                raise ConnectionError("stream ended")
            h = h.strip()
            if not h:
                break
            k, _, v = h.decode("latin-1").partition(":")
            headers[k.strip().lower()] = v.strip()
        n = int(headers.get("content-length", "0") or 0)
        if not n:
            continue
        data = resp.read(n)
        if len(data) != n:
            raise ConnectionError("stream ended")
        yield data, headers, time.time_ns()


def capture_ns(headers: dict[str, str]) -> int | None:
    """The camera's capture time (UTC ns), from `X-Timestamp-Ns` only; None otherwise.

    A bare `X-Timestamp` (rovercam's: when the frame reached it) is not the capture, so it counts as no stamp."""
    try:
        return int(headers["x-timestamp-ns"])
    except (KeyError, ValueError):
        return None


def frames(url: str, stop: threading.Event, timeout_s: float = 3.0) -> Iterator[tuple[bytes, int | None, int]]:
    """`(jpeg, capture_ns or None, rx_ns)` from one connection to an MJPEG URL, until it ends or `stop` is set."""
    with urllib.request.urlopen(url, timeout=timeout_s) as resp:
        for jpeg, headers, rx in parse_parts(resp, boundary_of(resp.headers.get("Content-Type", "")), stop):
            yield jpeg, capture_ns(headers), rx


def split_jpegs(data: bytes) -> list[bytes]:
    """The JPEGs of a recorded `.mjpg` (back to back, as the recorder writes them)."""
    out, i = [], 0
    while True:
        a = data.find(b"\xff\xd8", i)
        if a < 0:
            return out
        b = data.find(b"\xff\xd9", a + 2)
        if b < 0:
            return out
        out.append(data[a:b + 2])
        i = b + 2

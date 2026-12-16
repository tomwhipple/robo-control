"""The mirror's read-only HTTP side, on the LAN.

    GET|HEAD /keyframes/<robot>/<map_id>/<keyframe_id>.jpg    the picture; X-Keyframe-Source: mirror | pulled-map
    GET|HEAD /keyframes/<robot>/<map_id>/index.json           {"robot", "map_id", "count", "keyframes": [ids]}
    GET|HEAD /health                                          {"ok": true, ...the service's counts, "pulled_maps"}

A picture from a map pulled off the rover (the store's fallback) says so: `X-Keyframe-Source: pulled-map`, a count per
map in /health's `pulled_maps`, and a log line for the first of each map (robo-control#137).

Nothing else is answered. The request path is matched whole, as it came, against these shapes, with an ASCII
character set for the names: no query, no '%' (so no encoded slash), no '.' or '/' in a name, no absolute path, no
directory listing. Files are opened by `Store.open_jpeg`, which never follows a symlink and takes regular files
only. Methods other than GET and HEAD get 405. A slow client is cut off (`TIMEOUT_S`), a request line over
`MAX_PATH` gets 414, and only `MAX_CONNECTIONS` are served at once.
"""
from __future__ import annotations

import json
import os
import re
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Callable

from robo.keyframes.store import MAX_JPEG_BYTES, SOURCE_PULLED, Store, valid_names

TIMEOUT_S = 10.0
MAX_PATH = 200
MAX_CONNECTIONS = 32
PICTURE_RE = re.compile(r"/keyframes/([A-Za-z0-9_-]{1,64})/([A-Za-z0-9_-]{1,64})/([0-9]{1,9})\.jpg")
INDEX_RE = re.compile(r"/keyframes/([A-Za-z0-9_-]{1,64})/([A-Za-z0-9_-]{1,64})/index\.json")


def make_handler(store: Store, health: Callable[[], dict]):
    class Handler(BaseHTTPRequestHandler):
        server_version = "robo-keyframes"
        sys_version = ""
        protocol_version = "HTTP/1.0"          # one request a connection, closed after the answer
        timeout = TIMEOUT_S

        def log_message(self, *args) -> None:
            pass

        def _send(self, code: int, body: bytes, ctype: str, head: bool, extra: dict | None = None) -> None:
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("X-Content-Type-Options", "nosniff")
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.end_headers()
            if not head:
                self.wfile.write(body)

        def _error(self, code: int, text: str, head: bool = False, extra: dict | None = None) -> None:
            self._send(code, (text + "\n").encode(), "text/plain; charset=utf-8", head, extra)

        def _serve(self, head: bool) -> None:
            path = self.path
            if len(path) > MAX_PATH:
                return self._error(414, "path too long", head)
            if path == "/health":
                return self._send(200, json.dumps({"ok": True, **health(), "pulled_maps": store.pulled_health()}).encode(),
                                  "application/json", head)
            m = PICTURE_RE.fullmatch(path)
            if m:
                return self._picture(*m.groups(), head=head)
            m = INDEX_RE.fullmatch(path)
            if m:
                return self._index(*m.groups(), head=head)
            self._error(404, "not found", head)

        def _picture(self, robot: str, map_id: str, kid: str, head: bool) -> None:
            fd, source = store.open_jpeg_from(robot, map_id, kid)
            if fd is None:
                return self._error(404, f"no copy of keyframe {int(kid)} of map {map_id}", head)
            try:
                size = os.fstat(fd).st_size
                if size > MAX_JPEG_BYTES:
                    return self._error(404, "not found", head)
                with os.fdopen(fd, "rb", closefd=False) as f:
                    data = f.read(MAX_JPEG_BYTES + 1)
            finally:
                os.close(fd)
            if len(data) > MAX_JPEG_BYTES:
                return self._error(404, "not found", head)
            if source == SOURCE_PULLED and not head:
                store.note_pulled_served(robot, map_id, int(kid))
            self._send(200, data, "image/jpeg", head, {"Cache-Control": "public, max-age=86400",
                                                       "X-Keyframe-Source": source})

        def _index(self, robot: str, map_id: str, head: bool) -> None:
            ids = store.ids(robot, map_id) if valid_names(robot, map_id) else None
            if ids is None:
                return self._error(404, f"no keyframes of map {map_id}", head)
            body = json.dumps({"robot": robot, "map_id": map_id, "count": len(ids), "keyframes": ids}).encode()
            self._send(200, body, "application/json", head)

        def do_GET(self) -> None:
            self._serve(head=False)

        def do_HEAD(self) -> None:
            self._serve(head=True)

        def _refuse(self) -> None:
            self._error(405, "only GET and HEAD", extra={"Allow": "GET, HEAD"})

        do_POST = do_PUT = do_DELETE = do_PATCH = do_OPTIONS = do_TRACE = do_CONNECT = _refuse

    return Handler


class Server(ThreadingHTTPServer):
    daemon_threads = True
    request_queue_size = 32

    def __init__(self, addr: tuple[str, int], store: Store, health: Callable[[], dict] = lambda: {}) -> None:
        self._slots = threading.BoundedSemaphore(MAX_CONNECTIONS)
        super().__init__(addr, make_handler(store, health))

    def process_request(self, request, client_address) -> None:
        if not self._slots.acquire(blocking=False):
            self.shutdown_request(request)          # busy: drop the connection rather than queue threads
            return
        super().process_request(request, client_address)

    def process_request_thread(self, request, client_address) -> None:
        try:
            super().process_request_thread(request, client_address)
        finally:
            self._slots.release()

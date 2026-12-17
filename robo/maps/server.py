"""The archive's read-only HTTP side, on the LAN (docs/lab-server.md, docs/recording.md).

    GET|HEAD /health                                   {"ok": true, ...the service's counts}
    GET|HEAD /maps.json                                {"maps": [one summary per map]}  (catalog.map_summaries)
    GET|HEAD /sessions.json                            {"runs": [every session-index line]}
    GET|HEAD /sessions.jsonl                           the same, one JSON line each
    GET|HEAD /maps/<robot>/<map_id>/index.json         {"map", "snapshots": [...], "runs": [...]}
    GET|HEAD /maps/<robot>/<map_id>/<n>.json           snapshot n: metadata, stations, edges, objects, off-limits, home
    GET|HEAD /maps/<robot>/<map_id>/<n>.png            its picture (drawn on the spot when only interval-snapshotted)
    GET|HEAD /maps/<robot>/<map_id>/<n>.npz            its cells: one array per layer (numpy savez)
    GET|HEAD /maps/<robot>/<map_id>/latest.png         the newest snapshot's picture (and latest.json)
    GET|HEAD /maps/<robot>/<map_id>/keyframes.json     {"robot", "map_id", "count", "keyframes": [the map's Keyframe lines]}

The request path is matched whole against these shapes, with an ASCII character set for the names: no query, no '%',
no '.' or '/' in a name, no directory listing, so no path leaves the archive. Methods other than GET and HEAD get 405;
a slow client is cut off, and only MAX_CONNECTIONS are served at once. Nothing is ever written.
"""
from __future__ import annotations

import json
import re
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Callable

from robo.maps import catalog, render
from robo.maps.store import Archive, valid_name

TIMEOUT_S = 10.0
MAX_PATH = 200
MAX_CONNECTIONS = 16
NAME = r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}"

SNAP_RE = re.compile(rf"/maps/({NAME})/({NAME})/([0-9]{{1,6}}|latest)\.(json|png|npz)")
INDEX_RE = re.compile(rf"/maps/({NAME})/({NAME})/index\.json")
KEYFRAMES_RE = re.compile(rf"/maps/({NAME})/({NAME})/keyframes\.json")


def make_handler(archive: Archive, health: Callable[[], dict]):
    class Handler(BaseHTTPRequestHandler):
        server_version = "robo-maps"
        sys_version = ""
        protocol_version = "HTTP/1.0"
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

        def _json(self, obj, head: bool) -> None:
            self._send(200, json.dumps(obj, sort_keys=True).encode(), "application/json", head)

        def _error(self, code: int, text: str, head: bool = False, extra: dict | None = None) -> None:
            self._send(code, (text + "\n").encode(), "text/plain; charset=utf-8", head, extra)

        def _serve(self, head: bool) -> None:
            path = self.path
            if len(path) > MAX_PATH:
                return self._error(414, "path too long", head)
            try:
                if path == "/health":
                    return self._json({"ok": True, **health()}, head)
                if path == "/maps.json":
                    return self._json({"maps": catalog.map_summaries(archive)}, head)
                if path == "/sessions.json":
                    return self._json({"runs": archive.runs()}, head)
                if path == "/sessions.jsonl":
                    body = "".join(json.dumps(r, sort_keys=True) + "\n" for r in archive.runs()).encode()
                    return self._send(200, body, "application/x-ndjson", head)
                m = INDEX_RE.fullmatch(path)
                if m:
                    return self._index(*m.groups(), head=head)
                m = KEYFRAMES_RE.fullmatch(path)
                if m:
                    return self._keyframes(*m.groups(), head=head)
                m = SNAP_RE.fullmatch(path)
                if m:
                    return self._snapshot(*m.groups(), head=head)
            except (OSError, ValueError) as e:
                return self._error(500, f"{type(e).__name__}", head)
            self._error(404, "not found", head)

        def _index(self, robot: str, map_id: str, head: bool) -> None:
            if not (valid_name(robot) and valid_name(map_id)) or map_id not in archive.maps(robot):
                return self._error(404, f"no map {map_id}", head)
            snaps = [{k: s.get(k) for k in ("seq", "kind", "time_ns", "time_utc", "revision", "stats", "run", "png",
                                            "imported", "revision_only", "stale", "lab_session")} |
                     {"stations": len(s.get("stations", [])), "objects": len(s.get("objects", []))}
                     for s in archive.snapshots(robot, map_id)]
            self._json({"map": archive.map_meta(robot, map_id), "snapshots": snaps, "runs": archive.runs(robot, map_id),
                        "keyframes": len(archive.keyframes(robot, map_id))}, head)

        def _keyframes(self, robot: str, map_id: str, head: bool) -> None:
            if not (valid_name(robot) and valid_name(map_id)) or map_id not in archive.maps(robot):
                return self._error(404, f"no map {map_id}", head)
            kfs = archive.keyframes(robot, map_id)
            self._json({"robot": robot, "map_id": map_id, "count": len(kfs), "keyframes": kfs}, head)

        def _snapshot(self, robot: str, map_id: str, n: str, ext: str, head: bool) -> None:
            if not valid_name(robot) or map_id not in archive.maps(robot):
                return self._error(404, f"no map {map_id}", head)
            seq = archive.latest_seq(robot, map_id) if n == "latest" else int(n)
            if seq is None or seq not in archive.seqs(robot, map_id):
                return self._error(404, f"no snapshot {n} of map {map_id}", head)
            if ext == "json":
                return self._json(archive.snapshot_meta(robot, map_id, seq), head)
            if ext == "npz":
                data = archive.snap_path(robot, map_id, seq, "npz").read_bytes()
                return self._send(200, data, "application/octet-stream", head)
            p = archive.snap_path(robot, map_id, seq, "png")
            if p.is_file():
                data = p.read_bytes()
            else:
                meta, layers = archive.read_snapshot(robot, map_id, seq)
                data = render.render_png(meta, layers)
            self._send(200, data, "image/png", head, {"Cache-Control": "public, max-age=3600"})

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
    request_queue_size = 16

    def __init__(self, addr: tuple[str, int], archive: Archive, health: Callable[[], dict] = lambda: {}) -> None:
        self._slots = threading.BoundedSemaphore(MAX_CONNECTIONS)
        super().__init__(addr, make_handler(archive, health))

    def process_request(self, request, client_address) -> None:
        if not self._slots.acquire(blocking=False):
            self.shutdown_request(request)
            return
        super().process_request(request, client_address)

    def process_request_thread(self, request, client_address) -> None:
        try:
            super().process_request_thread(request, client_address)
        finally:
            self._slots.release()

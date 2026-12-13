"""A TCP proxy that takes a link away for a while: the Wi-Fi gap of docs/recording.md ("A 10 s Wi-Fi gap") in a test.

    proxy = GapProxy(upstream_port)          # listens on proxy.port, forwards to 127.0.0.1:upstream_port
    proxy.hold(10.0)                         # the link is gone for 10 s

A bus peer connects to `tcp/127.0.0.1:<proxy.port>` instead of to the publisher. `hold(s)` cuts every connection
through the proxy at once, as a link that is gone, and holds every packet of a connection made during the next `s`
seconds: such a connection is accepted but nothing is read from it or sent on until the hold ends, when it goes on
as if the link had come back. What the publisher sent meanwhile never reached the subscriber: a gap to catch up.
"""
from __future__ import annotations

import select
import socket
import threading
import time


class GapProxy:
    def __init__(self, upstream_port: int, host: str = "127.0.0.1") -> None:
        self.upstream = (host, upstream_port)
        self._srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._srv.bind((host, 0))
        self._srv.listen(16)
        self.port = self._srv.getsockname()[1]
        self._lock = threading.Lock()
        self._pairs: list[tuple[socket.socket, socket.socket]] = []
        self._hold_until = 0.0
        self._closed = threading.Event()
        self.connections = 0
        self.cuts = 0
        self._threads: list[threading.Thread] = []
        self._spawn(self._accept_loop, "gap-proxy-accept")

    def _spawn(self, target, name: str, *args) -> None:
        t = threading.Thread(target=target, args=args, name=name, daemon=True)
        self._threads.append(t)
        t.start()

    def hold(self, seconds: float) -> None:
        """Cut every connection now and hold new ones for `seconds`."""
        with self._lock:
            self._hold_until = time.monotonic() + seconds
            pairs, self._pairs = self._pairs, []
            self.cuts += 1
        for a, b in pairs:
            _close(a)
            _close(b)

    def holding(self) -> bool:
        return time.monotonic() < self._hold_until

    def _accept_loop(self) -> None:
        self._srv.settimeout(0.2)
        while not self._closed.is_set():
            try:
                client, _ = self._srv.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            self._spawn(self._serve, "gap-proxy-conn", client)

    def _serve(self, client: socket.socket) -> None:
        while not self._closed.is_set():          # a connection made in a hold waits, unread, until it ends
            with self._lock:
                wait = self._hold_until - time.monotonic()
            if wait <= 0:
                break
            self._closed.wait(min(wait, 0.1))
        if self._closed.is_set():
            _close(client)
            return
        try:
            up = socket.create_connection(self.upstream, timeout=5)
        except OSError:
            _close(client)
            return
        with self._lock:
            self._pairs.append((client, up))
            self.connections += 1
        self._pump(client, up)

    def _pump(self, a: socket.socket, b: socket.socket) -> None:
        peer = {a: b, b: a}
        try:
            while not self._closed.is_set():
                ready, _, _ = select.select([a, b], [], [], 0.2)
                for s in ready:
                    data = s.recv(65536)
                    if not data:
                        return
                    peer[s].sendall(data)
        except (OSError, ValueError):
            return
        finally:
            _close(a)
            _close(b)
            with self._lock:
                if (a, b) in self._pairs:
                    self._pairs.remove((a, b))

    def close(self) -> None:
        self._closed.set()
        _close(self._srv)
        with self._lock:
            pairs, self._pairs = self._pairs, []
        for a, b in pairs:
            _close(a)
            _close(b)
        for t in self._threads:
            t.join(timeout=2)


def _close(s: socket.socket) -> None:
    try:
        s.shutdown(socket.SHUT_RDWR)
    except OSError:
        pass
    try:
        s.close()
    except OSError:
        pass

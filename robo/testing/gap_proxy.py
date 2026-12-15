"""A TCP proxy that takes a link away for a while: the Wi-Fi gap of docs/recording.md ("A 10 s Wi-Fi gap") in a test.

    proxy = GapProxy(upstream_port)          # listens on proxy.port, forwards to 127.0.0.1:upstream_port
    proxy.hold(10.0)                         # the link is gone for 10 s
    proxy.hold(10.0, park=False)             # ... and a connection tried meanwhile is refused (a Zenoh peer's)
    proxy.deafen()                           # the open Zenoh links stay up and route nothing (robo-control#192)

A bus peer connects to `tcp/127.0.0.1:<proxy.port>` instead of to the publisher. `hold(s)` cuts every connection
through the proxy at once, as a link that is gone, and holds every packet of a connection made during the next `s`
seconds: such a connection is accepted but nothing is read from it or sent on until the hold ends, when it goes on
as if the link had come back. What the publisher sent meanwhile never reached the subscriber: a gap to catch up.

`hold(s, park=False)` closes a connection made during the hold at once instead: the client's next try after the hold
gets through. Use it for a Zenoh peer (robo-control#192). A peer reconnects at once when its link is cut, so a parked
handshake waits exactly `s`; with s = 10 that is Zenoh's open timeout (transport/unicast/open_timeout, 10 s), and when
the timeout fires as the parked handshake completes, Zenoh 1.10.2 can keep a transport that routes nothing: both
sessions list each other as peers, nothing is delivered, and every later try is turned away (6 of 240 runs of the
logger's gap test under load, 7 of 90 bare bus pairs). A real link that is gone carries no handshake, so refusing is the
nearer model for a new connection. An HTTP client (tests/test_video_from.py) times out in 3 s and parks harmlessly.

`deafen()` makes that link that routes nothing on purpose, every time (robo-control#192 Next 2): each Zenoh connection
open through the proxy keeps its TCP connection, but from the end of the batch in flight on (a Zenoh TCP batch is a
2-byte little-endian length and that many bytes) nothing more is passed on either way; instead the proxy sends each
side a KeepAlive batch every second, so neither side's lease runs out and both go on listing the other as a peer. A
connection made after `deafen()` is forwarded as usual: a peer that reopens its session gets through.
"""
from __future__ import annotations

import select
import socket
import threading
import time

ZENOH_KEEP_ALIVE = b"\x01\x00\x04"      # a Zenoh TCP batch of one KeepAlive message (id 0x04), as an idle link sends
KEEP_ALIVE_EVERY_S = 1.0               # Zenoh's lease is 10 s, its own keep-alive every 2.5 s


class _Batches:
    """Where one direction of a Zenoh TCP stream is between its batches: a 2-byte little-endian length, then that
    many bytes."""

    def __init__(self) -> None:
        self.rest = 0                       # bytes of the current batch still to come
        self.low: int | None = None         # a length's first byte, its second not yet seen

    def at_boundary(self) -> bool:
        return self.rest == 0 and self.low is None

    def feed(self, data: bytes, stop: bool = False) -> int:
        """Walk data; with `stop`, stop at the first batch boundary. Returns the bytes walked."""
        i, n = 0, len(data)
        while i < n:
            if self.rest:
                k = min(self.rest, n - i)
                self.rest -= k
                i += k
            elif self.low is None:
                if stop:
                    return i
                self.low = data[i]
                i += 1
            else:
                self.rest = self.low | data[i] << 8
                self.low = None
                i += 1
        return i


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
        self._park = True
        self._closed = threading.Event()
        self.connections = 0
        self.cuts = 0
        self.refused = 0                    # connections closed because they were made in a hold(park=False)
        self.deafened = 0                   # connections made deaf by deafen()
        self._deaf: set[tuple[socket.socket, socket.socket]] = set()
        self._threads: list[threading.Thread] = []
        self._spawn(self._accept_loop, "gap-proxy-accept")

    def _spawn(self, target, name: str, *args) -> None:
        t = threading.Thread(target=target, args=args, name=name, daemon=True)
        self._threads.append(t)
        t.start()

    def hold(self, seconds: float, park: bool = True) -> None:
        """Cut every connection now, and for `seconds` hold new ones until it ends (park) or close them at once."""
        with self._lock:
            self._hold_until = time.monotonic() + seconds
            self._park = park
            pairs, self._pairs = self._pairs, []
            self.cuts += 1
        for a, b in pairs:
            _close(a)
            _close(b)

    def deafen(self) -> int:
        """Every Zenoh connection open now keeps its TCP connection and its peers' leases, but routes nothing from
        here on (the module's docstring). Returns how many."""
        with self._lock:
            self._deaf.update(self._pairs)
            n = len(self._pairs)
            self.deafened += n
        return n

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
        with self._lock:
            refuse = not self._park and time.monotonic() < self._hold_until
            if refuse:
                self.refused += 1
        if refuse:
            _close(client)
            return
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
        batches = {a: _Batches(), b: _Batches()}
        muted: set[socket.socket] = set()          # deaf: what comes from it is dropped, KeepAlives go to its peer
        next_keep_alive = 0.0
        try:
            while not self._closed.is_set():
                ready, _, _ = select.select([a, b], [], [], 0.2)
                deaf = (a, b) in self._deaf
                for s in ready:
                    data = s.recv(65536)
                    if not data:
                        return
                    if s in muted:
                        continue
                    if deaf:                              # pass on the end of the batch in flight, then nothing
                        k = batches[s].feed(data, stop=True)
                        if k:
                            peer[s].sendall(data[:k])
                        continue
                    batches[s].feed(data)
                    peer[s].sendall(data)
                if deaf:
                    muted.update(s for s in (a, b) if batches[s].at_boundary())
                    now = time.monotonic()
                    if muted and now >= next_keep_alive:
                        next_keep_alive = now + KEEP_ALIVE_EVERY_S
                        for s in muted:
                            peer[s].sendall(ZENOH_KEEP_ALIVE)
        except (OSError, ValueError):
            return
        finally:
            _close(a)
            _close(b)
            with self._lock:
                if (a, b) in self._pairs:
                    self._pairs.remove((a, b))
                self._deaf.discard((a, b))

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

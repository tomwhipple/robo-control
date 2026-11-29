"""Spike S2: Zenoh latency and loss between two hosts at the console's rates (plan.md §1 and §5, #43).

One host serves, the other runs. The runner sends two streams for `--duration` seconds on a test key
(`spike/<run>/...`, never a robot's): command-sized messages (96 B, an `Intent`) at 20 Hz and
state-sized ones (384 B, a 12-joint `State`) at 50 Hz, best effort with congestion control DROP, as the
bus sends `cmd/intent` and `state`. The server stamps each one as it arrives and echoes it straight back.
That gives, per stream and per direction:

- round trip, on the runner's own clock: no clock sync needed;
- one-way times with the clock offset between the hosts taken out: the offset is estimated NTP-style
  from the fastest 10% of round trips, and printed, which also measures the two clocks against each other;
- one-way times as stamped (what a logger joining both clocks would see);
- loss each way (the server reports what it received), duplicates, reordering, and the longest gap
  between arrivals at each end.

Standalone on purpose (the standard library and `eclipse-zenoh` only), so it can be copied to a Pi:

    python3 bus_spike.py serve --listen tcp/0.0.0.0:7460
    python3 bus_spike.py run --connect tcp/<server>:7460 --duration 1800 --out spike.json

`ROBO_ZENOH_MODE`/`_LISTEN`/`_CONNECT`/`_SCOUTING` apply as on the bus; `--listen`, `--connect` and
`--no-scouting` override them. With neither side given an endpoint, multicast scouting finds the peer.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import socket
import statistics
import struct
import sys
import threading
import time
import uuid
from dataclasses import dataclass, field
from typing import Any, Callable

import zenoh

PREFIX = "spike"
MAGIC = b"RSP1"
# magic, stream, seq, runner send (UTC ns), server receive (UTC ns), server send (UTC ns)
PACKET = struct.Struct("!4sBIQQQ")


@dataclass(frozen=True)
class Stream:
    name: str
    hz: float
    size: int


# Sizes of real messages: an Intent with three channels and a controller id; a State with 12 actuators.
STREAMS = (Stream("cmd", 20.0, 96), Stream("state", 50.0, 384))
QUANTILES = (0.5, 0.9, 0.99, 0.999)


# -- zenoh ---------------------------------------------------------------------------------------------
def _env_list(var: str) -> list[str]:
    return [e for e in os.environ.get(var, "").split(",") if e]


def open_session(listen: list[str] | None, connect: list[str] | None, scouting: bool | None) -> zenoh.Session:
    listen = listen if listen else _env_list("ROBO_ZENOH_LISTEN")
    connect = connect if connect else _env_list("ROBO_ZENOH_CONNECT")
    scouting = scouting if scouting is not None else os.environ.get("ROBO_ZENOH_SCOUTING", "1") != "0"
    cfg = zenoh.Config()
    cfg.insert_json5("mode", json.dumps(os.environ.get("ROBO_ZENOH_MODE", "peer")))
    if listen:
        cfg.insert_json5("listen/endpoints", json.dumps(listen))
    if connect:
        cfg.insert_json5("connect/endpoints", json.dumps(connect))
    if not scouting:
        cfg.insert_json5("scouting/multicast/enabled", "false")
    return zenoh.open(cfg)


def _publisher(session: zenoh.Session, key: str, reliable: bool) -> zenoh.Publisher:
    if reliable:
        return session.declare_publisher(key, reliability=zenoh.Reliability.RELIABLE,
                                          congestion_control=zenoh.CongestionControl.BLOCK)
    return session.declare_publisher(key, reliability=zenoh.Reliability.BEST_EFFORT,
                                      congestion_control=zenoh.CongestionControl.DROP)


# -- statistics ----------------------------------------------------------------------------------------
def quantile(sorted_values: list[float], q: float) -> float:
    """Nearest-rank quantile of an already sorted list."""
    if not sorted_values:
        return float("nan")
    return sorted_values[min(len(sorted_values) - 1, max(0, math.ceil(q * len(sorted_values)) - 1))]


def summary_ms(values_ns: list[float]) -> dict[str, float]:
    v = sorted(x / 1e6 for x in values_ns)
    if not v:
        return {"n": 0}
    out: dict[str, float] = {"n": len(v), "min": v[0]}
    for q in QUANTILES:
        out[f"p{q * 100:g}"] = quantile(v, q)
    out["max"] = v[-1]
    out["mean"] = statistics.fmean(v)
    return out


def offset_ns(samples: list[tuple[int, int, int, int]]) -> float | None:
    """Server clock minus runner clock, from (t1 runner send, t2 server receive, t3 server send, t4 runner
    receive): the median NTP offset of the fastest 10% of round trips, where path asymmetry has least room."""
    if not samples:
        return None
    ranked = sorted(samples, key=lambda s: (s[3] - s[0]) - (s[2] - s[1]))
    best = ranked[:max(1, len(ranked) // 10)]
    return statistics.median(((t2 - t1) + (t3 - t4)) / 2 for t1, t2, t3, t4 in best)


@dataclass
class Arrivals:
    """What one end received of one stream."""
    seqs: set[int] = field(default_factory=set)
    dups: int = 0
    reordered: int = 0
    last_seq: int = -1
    last_mono: int = 0
    gaps_ns: list[int] = field(default_factory=list)

    def add(self, seq: int, mono_ns: int) -> None:
        if seq in self.seqs:
            self.dups += 1
            return
        self.seqs.add(seq)
        if seq < self.last_seq:
            self.reordered += 1
        self.last_seq = max(self.last_seq, seq)
        if self.last_mono:
            self.gaps_ns.append(mono_ns - self.last_mono)
        self.last_mono = mono_ns

    def report(self, period_s: float) -> dict[str, Any]:
        g = sorted(self.gaps_ns)
        return {"received": len(self.seqs), "max_seq": self.last_seq, "duplicates": self.dups,
                "reordered": self.reordered, "max_gap_ms": g[-1] / 1e6 if g else None,
                "gap_p99_ms": quantile(g, 0.99) / 1e6 if g else None,
                "gaps_over_100ms": sum(1 for x in g if x > 100e6),
                "gaps_over_3_periods": sum(1 for x in g if x > 3 * period_s * 1e9)}


# -- server --------------------------------------------------------------------------------------------
class Server:
    """Echoes every ping straight back and reports what it received when a run says it is done."""

    def __init__(self, session: zenoh.Session, clock_ns: Callable[[], int] = time.time_ns,
                 reliable: bool = False, out: Callable[[str], None] = print) -> None:
        self.session, self.clock_ns, self.reliable, self.out = session, clock_ns, reliable, out
        self._lock = threading.Lock()
        self._runs: dict[str, dict[str, Arrivals]] = {}
        self._pubs: dict[str, zenoh.Publisher] = {}
        self._subs = [session.declare_subscriber(f"{PREFIX}/*/ping/*", self._on_ping),
                      session.declare_subscriber(f"{PREFIX}/*/hello", self._on_hello),
                      session.declare_subscriber(f"{PREFIX}/*/done", self._on_done)]

    def _pub(self, key: str, reliable: bool) -> zenoh.Publisher:
        with self._lock:
            p = self._pubs.get(key)
        if p is None:
            p = _publisher(self.session, key, reliable)
            with self._lock:
                p = self._pubs.setdefault(key, p)
        return p

    def _on_ping(self, sample: zenoh.Sample) -> None:
        t2 = self.clock_ns()
        mono = time.monotonic_ns()
        data = bytearray(sample.payload.to_bytes())
        if len(data) < PACKET.size:
            return
        magic, sid, seq, t1, _, _ = PACKET.unpack_from(data)
        if magic != MAGIC:
            return
        _, run, _, stream = str(sample.key_expr).split("/")
        with self._lock:
            arr = self._runs.setdefault(run, {}).setdefault(stream, Arrivals())
            arr.add(seq, mono)
        PACKET.pack_into(data, 0, MAGIC, sid, seq, t1, t2, self.clock_ns())
        self._pub(f"{PREFIX}/{run}/pong/{stream}", self.reliable).put(bytes(data))

    def _on_hello(self, sample: zenoh.Sample) -> None:
        run = str(sample.key_expr).split("/")[1]
        with self._lock:
            new = run not in self._runs
            self._runs.setdefault(run, {})
        if new:
            self.out(f"run {run}: started by {sample.payload.to_bytes().decode(errors='replace')}")
        self._pub(f"{PREFIX}/{run}/ready", True).put(socket.gethostname().encode())

    def _on_done(self, sample: zenoh.Sample) -> None:
        run = str(sample.key_expr).split("/")[1]
        periods = {s.name: 1.0 / s.hz for s in STREAMS}
        try:
            periods.update({k: 1.0 / v for k, v in json.loads(sample.payload.to_bytes()).items()})
        except (ValueError, ZeroDivisionError, AttributeError):
            pass
        with self._lock:
            got = {name: a.report(periods.get(name, 0.05)) for name, a in self._runs.get(run, {}).items()}
        self._pub(f"{PREFIX}/{run}/report", True).put(json.dumps({"host": socket.gethostname(),
                                                                  "streams": got}).encode())
        self.out(f"run {run}: done; received " + ", ".join(f"{k} {v['received']}" for k, v in sorted(got.items())))

    def close(self) -> None:
        for s in self._subs:
            s.undeclare()


# -- runner --------------------------------------------------------------------------------------------
@dataclass
class Sent:
    count: int = 0
    late_ns: list[int] = field(default_factory=list)   # how far behind its schedule each send went out


class Runner:
    def __init__(self, session: zenoh.Session, streams: tuple[Stream, ...] = STREAMS, reliable: bool = False,
                 clock_ns: Callable[[], int] = time.time_ns, out: Callable[[str], None] = print) -> None:
        self.session, self.streams, self.reliable, self.clock_ns, self.out = session, streams, reliable, clock_ns, out
        self.run_id = uuid.uuid4().hex[:10]
        self.base = f"{PREFIX}/{self.run_id}"
        self._lock = threading.Lock()
        self._sent_at: dict[tuple[int, int], tuple[int, int]] = {}   # (stream, seq) -> (mono, utc) at send
        self.sent = {s.name: Sent() for s in streams}
        self.pongs = {s.name: Arrivals() for s in streams}
        self.samples: dict[str, list[tuple[int, int, int, int, int]]] = {s.name: [] for s in streams}
        self._ready = threading.Event()
        self._report: dict | None = None
        self._got_report = threading.Event()
        self._stop = threading.Event()
        self.server_host = ""
        self._subs = [session.declare_subscriber(f"{self.base}/pong/*", self._on_pong),
                      session.declare_subscriber(f"{self.base}/ready", self._on_ready),
                      session.declare_subscriber(f"{self.base}/report", self._on_report)]

    def _on_ready(self, sample: zenoh.Sample) -> None:
        self.server_host = sample.payload.to_bytes().decode(errors="replace")
        self._ready.set()

    def _on_report(self, sample: zenoh.Sample) -> None:
        self._report = json.loads(sample.payload.to_bytes())
        self._got_report.set()

    def _on_pong(self, sample: zenoh.Sample) -> None:
        t4 = self.clock_ns()
        mono = time.monotonic_ns()
        data = sample.payload.to_bytes()
        if len(data) < PACKET.size:
            return
        magic, sid, seq, t1, t2, t3 = PACKET.unpack_from(data)
        if magic != MAGIC or sid >= len(self.streams):
            return
        name = self.streams[sid].name
        with self._lock:
            sent = self._sent_at.get((sid, seq))
            if sent is None:
                return
            first = seq not in self.pongs[name].seqs
            self.pongs[name].add(seq, mono)
            if first:
                self.samples[name].append((t1, t2, t3, t4, mono - sent[0]))

    def wait_for_server(self, timeout_s: float) -> bool:
        pub = _publisher(self.session, f"{self.base}/hello", True)
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            pub.put(socket.gethostname().encode())
            if self._ready.wait(0.25):
                return True
        return False

    def _send(self, sid: int, s: Stream, until: float) -> None:
        pub = _publisher(self.session, f"{self.base}/ping/{s.name}", self.reliable)
        period = 1.0 / s.hz
        pad = bytes(max(0, s.size - PACKET.size))
        seq = 0
        next_t = time.monotonic()
        while not self._stop.is_set():
            now = time.monotonic()
            if now >= until:
                break
            if now < next_t:
                time.sleep(next_t - now)
                continue
            mono, utc = time.monotonic_ns(), self.clock_ns()
            with self._lock:
                self._sent_at[(sid, seq)] = (mono, utc)
            pub.put(PACKET.pack(MAGIC, sid, seq, utc, 0, 0) + pad)
            self.sent[s.name].count += 1
            self.sent[s.name].late_ns.append(int((now - next_t) * 1e9))
            seq += 1
            next_t += period
            if next_t < now - 1.0:     # fell more than a second behind (a suspended laptop): do not burst
                next_t = now

    def run(self, duration_s: float, progress_s: float = 60.0) -> dict[str, Any]:
        until = time.monotonic() + duration_s
        threads = [threading.Thread(target=self._send, args=(i, s, until), daemon=True)
                   for i, s in enumerate(self.streams)]
        t0 = time.monotonic()
        for t in threads:
            t.start()
        try:
            while any(t.is_alive() for t in threads):
                for t in threads:
                    t.join(min(progress_s, max(0.1, until - time.monotonic())))
                if any(t.is_alive() for t in threads) and progress_s:
                    self.out(self._progress(time.monotonic() - t0))
        except KeyboardInterrupt:
            self._stop.set()
            self.out("interrupted: reporting what was measured so far")
            for t in threads:
                t.join()
        time.sleep(1.0)                                  # the last echoes in flight
        done = _publisher(self.session, f"{self.base}/done", True)
        rates = json.dumps({s.name: s.hz for s in self.streams}).encode()
        for _ in range(20):
            done.put(rates)
            if self._got_report.wait(0.25):
                break
        return self.result(time.monotonic() - t0)

    def _progress(self, elapsed: float) -> str:
        parts = []
        with self._lock:
            for s in self.streams:
                rtt = sorted(x[4] for x in self.samples[s.name][-int(60 * s.hz):])
                p = f"rtt p50 {quantile(rtt, .5) / 1e6:.1f} p99 {quantile(rtt, .99) / 1e6:.1f} ms" if rtt else "no echoes"
                parts.append(f"{s.name}: sent {self.sent[s.name].count}, back {len(self.pongs[s.name].seqs)}, {p}")
        return f"[{elapsed:6.0f} s] " + "; ".join(parts)

    def result(self, elapsed_s: float) -> dict[str, Any]:
        server = (self._report or {}).get("streams", {})
        out: dict[str, Any] = {"run": self.run_id, "runner": socket.gethostname(), "server": self.server_host,
                               "duration_s": elapsed_s, "reliable": self.reliable, "server_report": self._report is not None,
                               "streams": {}}
        with self._lock:
            for s in self.streams:
                smp = self.samples[s.name]
                theta = offset_ns([x[:4] for x in smp])
                sent = self.sent[s.name].count
                srv = server.get(s.name, {})
                fwd = srv.get("received")
                back = len(self.pongs[s.name].seqs)
                out["streams"][s.name] = {
                    "hz": s.hz, "bytes": s.size, "sent": sent, "server_received": fwd, "echoes_received": back,
                    "loss_out_pct": None if fwd is None or not sent else 100.0 * (sent - fwd) / sent,
                    "loss_back_pct": None if not fwd else 100.0 * (fwd - back) / fwd,
                    "loss_round_trip_pct": 100.0 * (sent - back) / sent if sent else None,
                    "clock_offset_ms": None if theta is None else theta / 1e6,   # server minus runner
                    "rtt_ms": summary_ms([x[4] for x in smp]),
                    "one_way_out_ms": summary_ms([x[1] - x[0] - theta for x in smp] if theta is not None else []),
                    "one_way_back_ms": summary_ms([x[3] - x[2] + theta for x in smp] if theta is not None else []),
                    "as_stamped_out_ms": summary_ms([x[1] - x[0] for x in smp]),
                    "as_stamped_back_ms": summary_ms([x[3] - x[2] for x in smp]),
                    "server_end": srv,
                    "runner_end": self.pongs[s.name].report(1.0 / s.hz),
                    "send_lateness_ms": summary_ms([float(x) for x in self.sent[s.name].late_ns]),
                }
        return out

    def close(self) -> None:
        self._stop.set()
        for s in self._subs:
            s.undeclare()


def format_result(r: dict[str, Any]) -> str:
    def pct(d: dict[str, float]) -> str:
        if not d.get("n"):
            return "-"
        return " / ".join(f"{d[k]:.1f}" for k in ("p50", "p90", "p99", "p99.9", "max"))

    def loss(x: float | None) -> str:
        return "?" if x is None else f"{x:.2f}%"
    lines = [f"run {r['run']}: {r['runner']} -> {r['server'] or '?'} for {r['duration_s']:.0f} s, "
             f"{'reliable' if r['reliable'] else 'best effort, drop'}"
             + ("" if r["server_report"] else " (NO server report: one-way loss unknown)"),
             "latency ms as p50 / p90 / p99 / p99.9 / max"]
    for name, s in r["streams"].items():
        off = s["clock_offset_ms"]
        lines += [
            f"{name} ({s['hz']:g} Hz, {s['bytes']} B): sent {s['sent']}, server got {s['server_received']}, "
            f"echoes back {s['echoes_received']}; loss out {loss(s['loss_out_pct'])}, back {loss(s['loss_back_pct'])}, "
            f"round trip {loss(s['loss_round_trip_pct'])}",
            f"  round trip          {pct(s['rtt_ms'])}",
            f"  one way out         {pct(s['one_way_out_ms'])}   (clock offset taken out)",
            f"  one way back        {pct(s['one_way_back_ms'])}",
            f"  as stamped out/back {pct(s['as_stamped_out_ms'])}  |  {pct(s['as_stamped_back_ms'])}",
            f"  server clock minus runner clock: {'?' if off is None else f'{off:+.2f} ms'}",
            f"  longest gap: at server {s['server_end'].get('max_gap_ms') or 0:.0f} ms "
            f"({s['server_end'].get('gaps_over_100ms', '?')} over 100 ms), at runner "
            f"{s['runner_end'].get('max_gap_ms') or 0:.0f} ms ({s['runner_end']['gaps_over_100ms']} over 100 ms); "
            f"reordered {s['server_end'].get('reordered', '?')}/{s['runner_end']['reordered']}, "
            f"duplicates {s['server_end'].get('duplicates', '?')}/{s['runner_end']['duplicates']}; "
            f"sender p99 lateness {s['send_lateness_ms'].get('p99', float('nan')):.1f} ms",
        ]
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="bus_spike", description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("serve", "run"):
        p = sub.add_parser(name)
        p.add_argument("--listen", action="append", default=[], help="zenoh endpoint to listen on")
        p.add_argument("--connect", action="append", default=[], help="zenoh endpoint to connect to")
        p.add_argument("--no-scouting", action="store_true", help="multicast scouting off")
        p.add_argument("--reliable", action="store_true", help="reliable/BLOCK instead of best effort/DROP")
    r = sub.choices["run"]
    r.add_argument("--duration", type=float, default=1800.0, help="seconds (default 1800)")
    r.add_argument("--progress", type=float, default=60.0, help="seconds between progress lines")
    r.add_argument("--wait", type=float, default=30.0, help="seconds to wait for the server")
    r.add_argument("--out", help="write the result (JSON) here")
    r.add_argument("--cmd", default="20:96", help="command stream HZ:BYTES (default 20:96)")
    r.add_argument("--state", default="50:384", help="state stream HZ:BYTES (default 50:384)")
    s = sub.choices["serve"]
    s.add_argument("--duration", type=float, default=0.0, help="exit after this many seconds (default: never)")
    a = ap.parse_args(argv)
    session = open_session(a.listen, a.connect, False if a.no_scouting else None)
    try:
        if a.cmd == "serve":
            srv = Server(session, reliable=a.reliable, out=lambda t: print(t, flush=True))
            print(f"serving on {socket.gethostname()}; Ctrl-C to stop", flush=True)
            try:
                deadline = time.monotonic() + a.duration if a.duration else None
                while deadline is None or time.monotonic() < deadline:
                    time.sleep(0.5)
            except KeyboardInterrupt:
                pass
            srv.close()
            return 0
        streams = []
        for name, spec in (("cmd", a.cmd), ("state", a.state)):
            hz, _, size = spec.partition(":")
            streams.append(Stream(name, float(hz), max(PACKET.size, int(size))))
        run = Runner(session, tuple(streams), reliable=a.reliable, out=lambda t: print(t, flush=True))
        if not run.wait_for_server(a.wait):
            print(f"no server answered in {a.wait:g} s (is `bus_spike.py serve` running and reachable?)", file=sys.stderr)
            return 2
        print(f"run {run.run_id}: {socket.gethostname()} -> {run.server_host} for {a.duration:g} s", flush=True)
        res = run.run(a.duration, a.progress)
        run.close()
        print(format_result(res))
        if a.out:
            with open(a.out, "w") as f:
                json.dump(res, f, indent=2)
        return 0
    finally:
        session.close()


if __name__ == "__main__":
    sys.exit(main())

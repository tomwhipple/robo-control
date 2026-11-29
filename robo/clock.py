"""This host's clock: whether it is synchronised, to what, and by how much (docs/interfaces.md section 1).

Nothing here needs root. Linux asks the kernel (the flag chrony and systemd-timesyncd keep, the one
`timedatectl` reports as NTPSynchronized) and, where chrony runs, `chronyc tracking` for the source and
offset. macOS has no such flag a user can read, so it measures: it asks the server in `/etc/ntp.conf`
(what Date & Time is set to) for the time over SNTP and compares. Anything else is reported as not known
to be synchronised.

`current()` is what the bus stamps on every message (`Header.synced`) and reports on
`<ns>/host/<host>/clock`. It never blocks on the network: a background thread re-checks every
`ROBO_CLOCK_INTERVAL_S` (60 s).

    python -m robo.clock                    this host's state
    python -m robo.clock --server mira      ... and its offset from another NTP server, measured here
"""
from __future__ import annotations

import argparse
import ctypes
import ctypes.util
import dataclasses
import json
import os
import platform
import re
import socket
import struct
import subprocess
import sys
import threading
import time
from typing import Callable

# A host is synchronised only if its offset from its source is known to be within this.
SYNC_LIMIT_MS = 10.0
NTP_PORT = 123
_NTP_EPOCH_S = 2208988800        # 1900-01-01 to 1970-01-01
_TIME_ERROR = 5                  # adjtimex(): the clock is not synchronised
NTP_CONF = "/etc/ntp.conf"
MACOS_DEFAULT_SERVER = "time.apple.com"

Run = Callable[[list[str]], str | None]


def limit_ms() -> float:
    try:
        return float(os.environ.get("ROBO_CLOCK_LIMIT_MS", SYNC_LIMIT_MS))
    except ValueError:
        return SYNC_LIMIT_MS


def hostname() -> str:
    """This host's name as a key chunk: no '/', '*', '$', '?', '#'."""
    return re.sub(r"[^A-Za-z0-9._-]", "_", socket.gethostname()) or "unknown"


@dataclasses.dataclass(frozen=True)
class ClockState:
    synced: bool
    method: str                       # how it was judged: kernel, kernel+chrony, chrony, sntp, none, pending
    server: str = ""                  # this host's time source, when known
    stratum: int = 0                  # the source's stratum, when known
    offset_ms: float | None = None    # this host's clock minus its source's (+ = this host is ahead)
    error_ms: float | None = None     # how far the true offset may be from offset_ms
    detail: str = ""
    checked_ns: int = 0

    def as_dict(self) -> dict:
        return dataclasses.asdict(self)


# -- Linux ---------------------------------------------------------------------------------------------
def kernel_synced() -> bool | None:
    """The kernel's NTP flag (adjtimex, read only), or None where there is none to read."""
    if not sys.platform.startswith("linux"):
        return None
    try:
        libc = ctypes.CDLL(ctypes.util.find_library("c") or "libc.so.6", use_errno=True)
        buf = ctypes.create_string_buffer(512)     # struct timex with modes = 0; only the result is read
        rc = libc.adjtimex(buf)
    except (OSError, AttributeError):
        return None
    if rc < 0:
        return None
    return rc != _TIME_ERROR


def run_command(argv: list[str], timeout: float = 3.0) -> str | None:
    try:
        r = subprocess.run(argv, capture_output=True, text=True, timeout=timeout, stdin=subprocess.DEVNULL)
    except (OSError, subprocess.SubprocessError):
        return None
    return r.stdout if r.returncode == 0 else None


def chrony_tracking(run: Run = run_command) -> dict | None:
    """`chronyc -n -c tracking` as {server, stratum, offset_ms, error_ms, leap}; None without chrony."""
    out = run(["chronyc", "-n", "-c", "tracking"])
    if not out:
        return None
    f = out.strip().splitlines()[0].split(",")
    if len(f) < 14:
        return None
    try:
        correction, root_delay, root_disp = float(f[4]), float(f[10]), float(f[11])
        stratum = int(f[2])
    except ValueError:
        return None
    # chrony's "system time" is the correction still to apply: negative when this clock is fast.
    return {"server": f[1], "stratum": stratum, "offset_ms": -correction * 1e3,
            "error_ms": (root_disp + root_delay / 2) * 1e3, "leap": f[13]}


def timesyncd_server(run: Run = run_command) -> str:
    out = run(["timedatectl", "show-timesync", "-p", "ServerName", "--value"])
    return (out or "").strip()


def check_linux(kernel: Callable[[], bool | None] = kernel_synced, run: Run = run_command,
                limit: float | None = None) -> ClockState:
    limit = limit_ms() if limit is None else limit
    k = kernel()
    tr = chrony_tracking(run)
    now = time.time_ns()
    if tr is None:
        if k is None:
            return ClockState(False, "none", detail="no kernel NTP flag and no chrony", checked_ns=now)
        return ClockState(k, "kernel", server=timesyncd_server(run),
                          detail="kernel reports synchronised" if k else "kernel reports not synchronised",
                          checked_ns=now)
    chrony_ok = tr["leap"] != "Not synchronised" and 1 <= tr["stratum"] <= 15
    within = abs(tr["offset_ms"]) <= limit
    synced = (k if k is not None else True) and chrony_ok and within
    why = ("synchronised" if synced else
           "kernel reports not synchronised" if k is False else
           f"chrony: {tr['leap']}, stratum {tr['stratum']}" if not chrony_ok else
           f"offset {tr['offset_ms']:+.1f} ms is over {limit:g} ms")
    return ClockState(synced, "chrony" if k is None else "kernel+chrony", server=tr["server"],
                      stratum=tr["stratum"], offset_ms=tr["offset_ms"], error_ms=tr["error_ms"], detail=why,
                      checked_ns=now)


# -- SNTP (macOS, and measuring against another server) ----------------------------------------------
@dataclasses.dataclass(frozen=True)
class Sample:
    offset_ms: float      # this host minus the server
    delay_ms: float       # round trip less the server's own time
    stratum: int
    leap: int             # 3 = the server says it is not synchronised


def _to_ntp(ns: int) -> bytes:
    s, rem = divmod(ns, 1_000_000_000)
    return struct.pack("!II", (s + _NTP_EPOCH_S) & 0xFFFFFFFF, (rem << 32) // 1_000_000_000)


def _from_ntp(data: bytes, at: int) -> int:
    s, frac = struct.unpack_from("!II", data, at)
    return (s - _NTP_EPOCH_S) * 1_000_000_000 + (frac * 1_000_000_000 >> 32)


def sntp_query(server: str, port: int = NTP_PORT, samples: int = 4, timeout: float = 1.0,
               clock: Callable[[], int] = time.time_ns) -> list[Sample]:
    """Ask server for the time `samples` times (SNTP, RFC 4330). Unprivileged: any local port."""
    try:
        addr = socket.getaddrinfo(server, port, type=socket.SOCK_DGRAM)[0]
    except OSError:
        return []
    out: list[Sample] = []
    for i in range(samples):
        with socket.socket(addr[0], socket.SOCK_DGRAM) as s:
            s.settimeout(timeout)
            t1 = clock()
            pkt = bytearray(48)
            pkt[0] = 0x23                                  # LI 0, version 4, mode 3 (client)
            pkt[40:48] = _to_ntp(t1)
            try:
                s.sendto(bytes(pkt), addr[4])
                while True:
                    data, _ = s.recvfrom(512)
                    t4 = clock()
                    if len(data) >= 48 and data[24:32] == bytes(pkt[40:48]) and data[0] & 7 == 4:
                        break
            except OSError:
                continue
        t2, t3 = _from_ntp(data, 32), _from_ntp(data, 40)
        theta = ((t2 - t1) + (t3 - t4)) / 2               # the server minus this host
        delay = (t4 - t1) - (t3 - t2)
        out.append(Sample(-theta / 1e6, delay / 1e6, data[1], data[0] >> 6))
        if i + 1 < samples:
            time.sleep(0.05)
    return out


def best(samples: list[Sample]) -> Sample | None:
    """The sample with the shortest round trip: the least room for an asymmetric path."""
    return min(samples, key=lambda x: x.delay_ms) if samples else None


def ntp_conf_servers(text: str) -> list[str]:
    return [ln.split()[1] for ln in text.splitlines() if ln.split()[:1] in (["server"], ["pool"]) and len(ln.split()) > 1]


def _read(path: str) -> str:
    try:
        with open(path) as f:
            return f.read()
    except OSError:
        return ""


def check_sntp(servers: list[str], query: Callable[[str], list[Sample]] = sntp_query,
               limit: float | None = None) -> ClockState:
    """Synchronised when a server answers as synchronised and this host is provably within limit of it."""
    limit = limit_ms() if limit is None else limit
    now = time.time_ns()
    for server in servers:
        b = best(query(server))
        if b is None:
            continue
        server_ok = b.leap != 3 and 1 <= b.stratum <= 15
        err = b.delay_ms / 2
        synced = server_ok and abs(b.offset_ms) + err <= limit
        why = ("synchronised" if synced else
               f"{server} says it is not synchronised (stratum {b.stratum})" if not server_ok else
               f"offset {b.offset_ms:+.1f} ms ± {err:.1f} ms is over {limit:g} ms")
        return ClockState(synced, "sntp", server=server, stratum=b.stratum, offset_ms=b.offset_ms, error_ms=err,
                          detail=why, checked_ns=now)
    return ClockState(False, "sntp", server=",".join(servers), detail="no time server answered", checked_ns=now)


def check_macos(read: Callable[[str], str] = _read, query: Callable[[str], list[Sample]] = sntp_query,
                limit: float | None = None) -> ClockState:
    servers = ntp_conf_servers(read(NTP_CONF)) or [MACOS_DEFAULT_SERVER]
    return check_sntp(servers, query, limit)


def check(system: str | None = None) -> ClockState:
    """This host's clock state, measured now (may take a second or two on macOS)."""
    system = system or platform.system()
    if system == "Linux":
        return check_linux()
    if system == "Darwin":
        return check_macos()
    return ClockState(False, "none", detail=f"no clock check for {system}", checked_ns=time.time_ns())


# -- the process's current state -----------------------------------------------------------------------
_lock = threading.Lock()
_state: ClockState | None = None
_thread: threading.Thread | None = None


def _interval_s() -> float:
    try:
        return max(1.0, float(os.environ.get("ROBO_CLOCK_INTERVAL_S", "60")))
    except ValueError:
        return 60.0


def _monitor() -> None:
    global _state
    while True:
        try:
            s = check()
        except Exception as exc:  # a broken check must not take the bus down; report not synced
            s = ClockState(False, "none", detail=f"check failed: {exc!r}", checked_ns=time.time_ns())
        with _lock:
            _state = s
        time.sleep(_interval_s())


def _quick() -> ClockState:
    k = kernel_synced()
    if k is None:
        return ClockState(False, "pending", detail="first check not finished")
    return ClockState(k, "kernel", detail="kernel flag; chrony not yet read", checked_ns=time.time_ns())


def current() -> ClockState:
    """The latest state; starts the background check on first use. Never blocks on the network."""
    global _thread
    with _lock:
        s = _state
        if _thread is None:
            _thread = threading.Thread(target=_monitor, name="clock-check", daemon=True)
            _thread.start()
    return s if s is not None else _quick()


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m robo.clock", description=__doc__.split("\n\n")[0])
    ap.add_argument("--server", action="append", default=[], help="also measure this host against NTP server(s)")
    ap.add_argument("--samples", type=int, default=8)
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args(argv)
    st = check()
    rows = []
    for srv in a.server:
        got = sntp_query(srv, samples=a.samples)
        b = best(got)
        rows.append({"server": srv, "replies": len(got), "of": a.samples,
                     **(dataclasses.asdict(b) if b else {}),
                     "median_offset_ms": sorted(x.offset_ms for x in got)[len(got) // 2] if got else None})
    if a.json:
        print(json.dumps({"host": hostname(), "state": st.as_dict(), "measured": rows}, indent=2))
        return 0 if st.synced else 1
    off = f"{st.offset_ms:+.3f} ms" if st.offset_ms is not None else "unknown"
    err = f" ± {st.error_ms:.3f} ms" if st.error_ms is not None else ""
    print(f"{hostname()}: synced={st.synced} ({st.method}: {st.detail}); source {st.server or '?'} "
          f"stratum {st.stratum or '?'}; offset {off}{err}")
    for r in rows:
        if not r["replies"]:
            print(f"  vs {r['server']}: no reply")
            continue
        flag = " (server says NOT synchronised)" if r["leap"] == 3 else ""
        print(f"  vs {r['server']}: {r['replies']}/{r['of']} replies; this host minus server {r['offset_ms']:+.3f} ms "
              f"(round trip {r['delay_ms']:.3f} ms; median {r['median_offset_ms']:+.3f} ms); stratum {r['stratum']}{flag}")
    return 0 if st.synced else 1


if __name__ == "__main__":
    sys.exit(main())

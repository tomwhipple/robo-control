"""This host's clock state (robo/clock.py): Linux from the kernel flag and chrony, macOS by SNTP, on the bus."""
import functools
import re
import shutil
import socket
import struct
import subprocess
import sys
import threading
import time

import pytest

import robo_v1_pb2 as pb
from robo import bus, clock
from robo.testing.wire import free_port

pytestmark = pytest.mark.timeout(60)

# `chronyc -n -c tracking` on mira, 2026-11-29: 0.7 ms fast of its source (chrony prints the correction).
CHRONY_SYNCED = ("03DC2A27,3.220.42.39,3,1795978485.897177434,-0.000717519,0.000021757,0.000498180,"
                 "-26.483,0.001,0.074,0.055687945,0.002956546,1024.9,Normal\n")
CHRONY_UNSYNCED = "00000000,0.0.0.0,0,0.000000000,0.000000000,0.0,0.0,0.0,0.0,0.0,1.0,1.0,0.0,Not synchronised\n"


def runner(outputs: dict[str, str | None]):
    def run(argv):
        return outputs.get(argv[0])
    return run


# -- Linux ---------------------------------------------------------------------------------------------
def test_linux_chrony_synced_reports_source_and_offset():
    s = clock.check_linux(kernel=lambda: True, run=runner({"chronyc": CHRONY_SYNCED}), limit=10)
    assert s.synced and s.method == "kernel+chrony" and s.server == "3.220.42.39" and s.stratum == 3
    assert s.offset_ms == pytest.approx(+0.7175, abs=1e-3)                 # fast = positive
    assert s.error_ms == pytest.approx((0.002956546 + 0.055687945 / 2) * 1e3)


def test_linux_kernel_says_unsynced_wins_over_chrony():
    s = clock.check_linux(kernel=lambda: False, run=runner({"chronyc": CHRONY_SYNCED}), limit=10)
    assert not s.synced and "kernel" in s.detail


def test_linux_chrony_not_synchronised():
    s = clock.check_linux(kernel=lambda: None, run=runner({"chronyc": CHRONY_UNSYNCED}), limit=10)
    assert not s.synced and s.method == "chrony" and "Not synchronised" in s.detail


def test_linux_offset_over_the_limit_is_not_synced():
    s = clock.check_linux(kernel=lambda: True, run=runner({"chronyc": CHRONY_SYNCED}), limit=0.5)
    assert not s.synced and "over 0.5 ms" in s.detail


def test_linux_timesyncd_host_uses_the_kernel_flag():
    s = clock.check_linux(kernel=lambda: True, run=runner({"timedatectl": "mira\n"}), limit=10)
    assert s.synced and s.method == "kernel" and s.server == "mira" and s.offset_ms is None
    s = clock.check_linux(kernel=lambda: False, run=runner({}), limit=10)
    assert not s.synced and s.method == "kernel"


def test_linux_with_nothing_to_ask_is_not_synced():
    s = clock.check_linux(kernel=lambda: None, run=runner({}), limit=10)
    assert not s.synced and s.method == "none"


def test_chrony_output_that_does_not_parse_is_ignored():
    assert clock.chrony_tracking(runner({"chronyc": "506 Cannot talk to daemon\n"})) is None
    assert clock.chrony_tracking(runner({"chronyc": "a,b,c,d,e,f,g,h,i,j,k,l,m,n\n"})) is None


@pytest.mark.skipif(not sys.platform.startswith("linux"), reason="Linux kernel flag")
def test_kernel_flag_agrees_with_timedatectl():
    if not shutil.which("timedatectl"):
        pytest.skip("no timedatectl")
    r = subprocess.run(["timedatectl", "show", "-p", "NTPSynchronized", "--value"], capture_output=True, text=True)
    if r.returncode != 0 or r.stdout.strip() not in ("yes", "no"):
        pytest.skip("timedatectl cannot answer here")
    assert clock.kernel_synced() is (r.stdout.strip() == "yes")


# -- SNTP, against a fake server on loopback ------------------------------------------------------------
class FakeNtp:
    """Answers SNTP with its clock `skew_ms` ahead of this host's, as stratum `stratum` with leap `leap`."""

    def __init__(self, skew_ms=0.0, stratum=2, leap=0):
        self.skew_ns = int(skew_ms * 1e6)
        self.stratum, self.leap = stratum, leap
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.port = self.sock.getsockname()[1]
        self.sock.settimeout(0.2)
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._serve, daemon=True)
        self.thread.start()

    def _serve(self):
        while not self.stop.is_set():
            try:
                data, peer = self.sock.recvfrom(512)
            except OSError:
                continue
            t2 = time.time_ns() + self.skew_ns
            out = bytearray(48)
            out[0] = (self.leap << 6) | (4 << 3) | 4
            out[1] = self.stratum
            out[24:32] = data[40:48]                       # origin = the client's transmit time
            out[32:40] = clock._to_ntp(t2)
            out[40:48] = clock._to_ntp(time.time_ns() + self.skew_ns)
            self.sock.sendto(bytes(out), peer)

    def query(self, server):
        return clock.sntp_query(server, port=self.port, samples=4, timeout=0.5)

    def close(self):
        self.stop.set()
        self.thread.join()
        self.sock.close()


@pytest.fixture
def ntp():
    servers = []

    def make(**kw):
        servers.append(FakeNtp(**kw))
        return servers[-1]
    yield make
    for s in servers:
        s.close()


def test_sntp_measures_a_server_ahead_of_this_host(ntp):
    srv = ntp(skew_ms=50)
    b = clock.best(srv.query("127.0.0.1"))
    assert b.offset_ms == pytest.approx(-50, abs=2) and b.delay_ms < 5 and b.stratum == 2 and b.leap == 0


def test_sntp_synced_within_the_limit(ntp):
    srv = ntp(skew_ms=0.0)
    s = clock.check_sntp(["127.0.0.1"], srv.query, limit=10)
    assert s.synced and s.method == "sntp" and s.server == "127.0.0.1" and abs(s.offset_ms) < 2


def test_sntp_the_macs_125_ms_is_not_synced(ntp):
    srv = ntp(skew_ms=125)                            # #9: the Mac ran about 125 ms slow
    s = clock.check_sntp(["127.0.0.1"], srv.query, limit=10)
    assert not s.synced and s.offset_ms == pytest.approx(-125, abs=3) and "over 10 ms" in s.detail


def test_sntp_server_that_says_it_is_unsynchronised(ntp):
    srv = ntp(leap=3)
    s = clock.check_sntp(["127.0.0.1"], srv.query, limit=10)
    assert not s.synced and "not synchronised" in s.detail


def test_sntp_no_answer_is_not_synced():
    port = free_port()     # nothing listens: ICMP refuses at once or the reply times out
    q = functools.partial(clock.sntp_query, port=port, samples=1, timeout=0.2)
    s = clock.check_sntp(["127.0.0.1"], q, limit=10)
    assert not s.synced and s.detail == "no time server answered"


def test_sntp_ignores_a_reply_to_some_other_request(ntp):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", 0))

    def liar():
        data, peer = sock.recvfrom(512)
        out = bytearray(48)
        out[0], out[1] = (4 << 3) | 4, 2
        out[24:32] = b"\x01" * 8                      # not our transmit time
        sock.sendto(bytes(out), peer)
    threading.Thread(target=liar, daemon=True).start()
    try:
        assert clock.sntp_query("127.0.0.1", port=sock.getsockname()[1], samples=1, timeout=0.3) == []
    finally:
        sock.close()


def test_macos_asks_the_server_date_and_time_is_set_to(ntp):
    srv = ntp(skew_ms=0.0)
    asked = []

    def query(server):
        asked.append(server)
        return srv.query("127.0.0.1") if server == "mira" else []
    s = clock.check_macos(read=lambda p: "server time.apple.com\nserver mira\n" if p == clock.NTP_CONF else "",
                          query=query, limit=10)
    assert asked == ["time.apple.com", "mira"] and s.synced and s.server == "mira"
    clock.check_macos(read=lambda p: "", query=query, limit=10)
    assert asked[-1] == clock.MACOS_DEFAULT_SERVER


def test_ntp_conf_parsing():
    assert clock.ntp_conf_servers("# x\nserver a iburst\n\npool b\nrestrict default\nserver\n") == ["a", "b"]


def test_an_unknown_os_is_not_synced():
    s = clock.check("Plan9")
    assert not s.synced and s.method == "none"


# -- on the bus ----------------------------------------------------------------------------------------
def fake_state(monkeypatch, synced):
    st = clock.ClockState(synced, "sntp", server="mira", stratum=3, offset_ms=-0.4, error_ms=1.5, detail="x",
                          checked_ns=123)
    monkeypatch.setattr(clock, "current", lambda: st)
    return st


def test_the_bus_stamps_and_reports_this_hosts_clock(monkeypatch):
    port = free_port()
    ns = f"t_clock_{port}"
    monkeypatch.setenv("ROBO_NS", ns)
    monkeypatch.setenv("ROBO_ZENOH_SCOUTING", "0")
    monkeypatch.setenv("ROBO_ZENOH_LISTEN", f"tcp/127.0.0.1:{port}")
    fake_state(monkeypatch, True)
    a = bus.Bus()
    monkeypatch.delenv("ROBO_ZENOH_LISTEN")
    monkeypatch.setenv("ROBO_ZENOH_CONNECT", f"tcp/127.0.0.1:{port}")
    b = bus.Bus()
    clocks, notes = [], []
    b.subscribe(f"{ns}/host/*/clock", lambda k, m: clocks.append((k, m)))
    b.subscribe(f"{ns}/session/note", lambda k, m: notes.append(m))
    try:
        deadline = time.monotonic() + 10
        while not notes and time.monotonic() < deadline:           # until b hears a
            a.publish(bus.session_key("note"), pb.Note(text="hi"))
            time.sleep(0.1)
        assert notes and notes[-1].header.synced is True
        # The first report may have gone before b was linked; a change of state is reported at once.
        fake_state(monkeypatch, False)
        a.publish(bus.session_key("note"), pb.Note(text="after"))
        deadline = time.monotonic() + 5
        while not any(not m.synced for _, m in clocks) and time.monotonic() < deadline:
            time.sleep(0.05)
        k, m = [c for c in clocks if not c[1].synced][0]
        assert k == bus.host_clock_key() == f"{ns}/host/{clock.hostname()}/clock"
        assert (m.host, m.method, m.server, m.stratum, m.offset_known) == (clock.hostname(), "sntp", "mira", 3, True)
        assert m.offset_ms == pytest.approx(-0.4) and m.header.synced is False and m.checked_ns == 123
        assert bus.message_type(k) is pb.HostClock and bus.host_of_clock_topic(bus.topic_of(k)[1]) == clock.hostname()
        # Unchanged, it is not re-sent with every message: at most every CLOCK_REPORT_S.
        n = len(clocks)
        for _ in range(20):
            a.publish(bus.session_key("note"), pb.Note(text="more"))
        time.sleep(0.5)
        assert len(clocks) == n and notes[-1].header.synced is False
    finally:
        a.close(); b.close()


def test_host_clock_dict_without_an_offset():
    d = bus.host_clock_dict(pb.HostClock(host="pi", synced=True, method="kernel", server="mira"))
    assert d["offset_ms"] is None and d["error_ms"] is None and d["synced"] is True and d["server"] == "mira"


def test_current_never_blocks_and_starts_one_check(monkeypatch):
    calls = []
    gate = threading.Event()

    def slow_check(system=None):
        calls.append(1)
        gate.wait(5)
        return clock.ClockState(True, "sntp", checked_ns=1)
    monkeypatch.setattr(clock, "check", slow_check)
    monkeypatch.setattr(clock, "_state", None)
    monkeypatch.setattr(clock, "_thread", None)
    t = time.monotonic()
    first = clock.current()
    clock.current()
    assert time.monotonic() - t < 0.5 and first.method in ("kernel", "pending")
    gate.set()
    deadline = time.monotonic() + 5
    while clock.current().method != "sntp" and time.monotonic() < deadline:
        time.sleep(0.02)
    assert clock.current().synced and len(calls) == 1
    monkeypatch.setattr(clock, "_state", None)  # leave the real check to the next user


def test_cli_measures_against_a_server(ntp, capsys, monkeypatch):
    srv = ntp(skew_ms=20)
    monkeypatch.setattr(clock, "check", lambda system=None: clock.ClockState(True, "kernel", checked_ns=1))
    real = clock.sntp_query
    monkeypatch.setattr(clock, "sntp_query", lambda s, samples=4: real(s, port=srv.port, samples=samples, timeout=0.5))
    assert clock.main(["--server", "127.0.0.1", "--samples", "3"]) == 0
    out = capsys.readouterr().out
    assert "synced=True" in out and "3/3 replies" in out
    assert -23 < float(re.search(r"this host minus server ([-+.0-9]+) ms", out).group(1)) < -17

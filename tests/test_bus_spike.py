"""Spike S2's tool (robo/bus_spike.py): its arithmetic, and a short run between two peers on loopback."""
import time

import pytest

from robo import bus_spike as sp
from robo.testing.wire import free_port

pytestmark = pytest.mark.timeout(60)


def test_quantile_is_nearest_rank():
    v = [float(x) for x in range(1, 101)]
    assert sp.quantile(v, 0.5) == 50 and sp.quantile(v, 0.99) == 99 and sp.quantile(v, 0.999) == 100
    assert sp.quantile([7.0], 0.5) == 7.0


def test_offset_comes_from_the_fastest_round_trips():
    # The server is 40 ms ahead. Fast exchanges are symmetric (1 ms each way); slow ones are delayed on
    # the way out only, which would bias a plain average.
    fast = [(t, t + 1_000_000 + 40_000_000, t + 1_100_000 + 40_000_000, t + 2_100_000) for t in range(0, 10**9, 10**7)]
    slow = [(t, t + 30_000_000 + 40_000_000, t + 30_100_000 + 40_000_000, t + 31_100_000) for t in range(0, 10**10, 10**7)]
    assert sp.offset_ns(fast + slow) == pytest.approx(40e6, abs=1)
    assert sp.offset_ns([]) is None


def test_arrivals_count_gaps_duplicates_and_reordering():
    a = sp.Arrivals()
    for seq, ms in [(0, 0), (1, 50), (3, 100), (2, 105), (2, 110), (4, 400)]:
        a.add(seq, ms * 1_000_000)
    r = a.report(0.05)
    assert (r["received"], r["duplicates"], r["reordered"], r["max_seq"]) == (5, 1, 1, 4)
    assert r["max_gap_ms"] == 295 and r["gaps_over_100ms"] == 1 and r["gaps_over_3_periods"] == 1


def test_a_short_run_on_loopback_measures_loss_latency_and_the_clock_offset():
    port = free_port()
    ss = sp.open_session([f"tcp/127.0.0.1:{port}"], None, False)
    rs = sp.open_session(None, [f"tcp/127.0.0.1:{port}"], False)
    lines: list[str] = []
    srv = sp.Server(ss, clock_ns=lambda: time.time_ns() + 40_000_000, out=lines.append)   # 40 ms ahead
    run = sp.Runner(rs, (sp.Stream("cmd", 20, 96), sp.Stream("state", 50, 384)), out=lines.append)
    try:
        assert run.wait_for_server(10) and run.server_host
        r = run.run(3.0, progress_s=0)
    finally:
        run.close(); srv.close(); rs.close(); ss.close()
    assert r["server_report"]
    for name, hz in (("cmd", 20), ("state", 50)):
        s = r["streams"][name]
        assert abs(s["sent"] - 3 * hz) <= 2
        assert s["server_received"] == s["echoes_received"] == s["sent"]           # nothing lost on loopback
        assert s["loss_out_pct"] == s["loss_back_pct"] == s["loss_round_trip_pct"] == 0
        assert s["clock_offset_ms"] == pytest.approx(40, abs=2)
        assert s["rtt_ms"]["p50"] < 20 and s["one_way_out_ms"]["p50"] < 10 and s["one_way_back_ms"]["p50"] < 10
        assert s["as_stamped_out_ms"]["p50"] == pytest.approx(40, abs=10)            # the skew shows as stamped
        assert s["server_end"]["duplicates"] == 0 and s["runner_end"]["received"] == s["sent"]
    text = sp.format_result(r)
    assert "cmd (20 Hz, 96 B)" in text and "server clock minus runner clock: +40" in text
    assert any("done; received cmd" in x for x in lines)


def test_the_runner_says_when_no_server_answers():
    rs = sp.open_session(None, [f"tcp/127.0.0.1:{free_port()}"], False)
    try:
        run = sp.Runner(rs, out=lambda t: None)
        assert not run.wait_for_server(1.0)
        run.close()
    finally:
        rs.close()

"""The console's measurement of its own command tick."""
from __future__ import annotations

import io

import pytest

from robo.console.tick_stats import TickLog, TickStats
from robo.testing.tick_probe import parse_phases, report, wire_gaps


def test_summary_of_a_steady_tick():
    s = TickStats(0.05, window_s=5.0)
    for i in range(200):
        s.note(i * 0.05)
    out = s.summary(199 * 0.05)
    assert out.count == 100                       # the last 5 s only
    assert out.mean_ms == pytest.approx(50.0) and out.worst_ms == pytest.approx(50.0) and out.late == 0


def test_a_late_tick_is_the_worst_and_is_counted():
    s = TickStats(0.05)
    t = 0.0
    for gap in (0.05, 0.05, 0.4, 0.05, 0.08):
        s.note(t)
        t += gap
    s.note(t)
    out = s.summary(t)
    assert out.worst_ms == pytest.approx(400.0) and out.late == 2 and out.count == 5


def test_a_stalled_tick_shows_while_it_is_stalled():
    s = TickStats(0.05)
    for i in range(10):
        s.note(i * 0.05)
    assert s.summary(0.45 + 2.0).worst_ms == pytest.approx(2000.0)
    assert s.summary(0.45 + 60.0).count == 1, "old good intervals have left the window; the stall has not"


def test_tick_log_writes_one_line_a_second():
    out = io.StringIO()
    log = TickLog(out)
    t = 100.0
    log.note(t, None, "active", True, False)
    for _ in range(45):                           # 1/16 s is exact in binary: 16 ticks to the second
        t += 0.0625
        log.note(t, 0.0625, "minimised", True, True, "1:minimised")
    lines = out.getvalue().splitlines()
    assert lines[0] == TickLog.HEADER.strip() and len(lines) == 3
    f = lines[1].split(",")
    assert f[1:5] == ["minimised", "1", "1", "16"] and float(f[5]) == pytest.approx(62.5) and f[7] == "1:minimised"


def test_probe_report_splits_a_phase_into_its_first_seconds_and_the_rest(tmp_path):
    log = tmp_path / "tick.csv"
    rows = [TickLog.HEADER]
    rows += [f"t,active,1,0,20,50.00,51.00,0:active\n"] * 5
    rows += [f"t,minimised,1,0,20,50.00,52.00,1:minimised\n"] * 10 + [f"t,minimised,1,0,2,500.00,1000.00,1:minimised\n"] * 4
    log.write_text("".join(rows))
    out = report(log, parse_phases("active:5,minimised:14"))
    assert [(r["phase"], r["part"], r["ticks"]) for r in out] == [
        ("active", "first 10 s", 100), ("minimised", "first 10 s", 200), ("minimised", "after", 8)]
    assert out[2]["mean_ms"] == pytest.approx(500.0) and out[2]["worst_ms"] == 1000.0
    with pytest.raises(ValueError):
        parse_phases("asleep:5")


def test_wire_gaps_charge_a_transition_to_the_state_being_entered():
    arrivals = [0.00, 0.05, 0.10, 0.70, 0.75, 0.80, 1.40, 1.45]
    out = wire_gaps(arrivals, [("active", 0.0), ("minimised", 0.12), ("active", 0.78)])
    assert [(g["phase"], g["intents"], g["worst_gap_ms"]) for g in out] == [
        ("active", 2, 50.0), ("minimised", 2, 600.0), ("active", 3, 600.0)]
    assert wire_gaps([], [("active", 0.0)])[0]["worst_gap_ms"] is None


def test_the_run_loop_change_is_only_for_the_cocoa_platform(qtbot):
    from PyQt6.QtGui import QGuiApplication

    from robo.console import macos
    assert macos.keep_timers_through_window_animations() == (QGuiApplication.platformName() == "cocoa")

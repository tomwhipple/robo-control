"""Compare what a twin did during a replay with what was recorded.

Two comparisons, both over time from the first replayed Intent:

- **State**: every actuator the State carries (applied, and measured where the robot has it) and the
  range sensor, recorded against the replay, the replay linearly interpolated at the recorded sample
  times. Works for any robot and any session, since both sides are bus State messages.
- **Path**: pose samples (t, x, y, yaw_deg), when both runs have them. The rover twin writes its pose to a
  file (`--dump-pose-file`); a State message carries no position, so a recording has a path only if
  something sampled one beside it.

Plain Python; no plotting.
"""
from __future__ import annotations

import math
from bisect import bisect_left
from typing import Any, Sequence

import robo_v1_pb2 as pb

Samples = list[tuple[float, float]]            # (t, value), t ascending
LAG_RANGE_S = 1.0
LAG_STEP_S = 0.05


def state_series(states: Sequence[tuple[float, pb.State]]) -> dict[str, Samples]:
    out: dict[str, Samples] = {}
    for t, st in states:
        for a in st.actuators:
            out.setdefault(f"{a.name}.applied", []).append((t, float(a.applied)))
            if a.has_measured:
                out.setdefault(f"{a.name}.measured", []).append((t, float(a.measured)))
        for s in st.sensors:
            if s.valid and s.name == "range":
                out.setdefault("range", []).append((t, float(s.value)))
    return out


def interp(series: Samples, t: float) -> float | None:
    """Linear interpolation; None outside the sampled span (no extrapolation)."""
    if not series or t < series[0][0] or t > series[-1][0]:
        return None
    i = bisect_left(series, (t, -math.inf))
    if i < len(series) and series[i][0] == t:
        return series[i][1]
    (t0, v0), (t1, v1) = series[i - 1], series[i]
    return v0 + (v1 - v0) * (t - t0) / (t1 - t0) if t1 > t0 else v1


def _errors(rec: Samples, rep: Samples, lag: float = 0.0) -> list[tuple[float, float]]:
    """(t, replay - recorded) at each recorded sample, the replay read `lag` s later."""
    out = []
    for t, v in rec:
        r = interp(rep, t + lag)
        if r is not None:
            out.append((t, r - v))
    return out


def _stats(errs: list[tuple[float, float]]) -> dict[str, Any]:
    if not errs:
        return {"n": 0}
    e = [x for _, x in errs]
    return {"n": len(e), "max_abs": max(abs(x) for x in e), "rms": math.sqrt(sum(x * x for x in e) / len(e)),
            "mean": sum(e) / len(e), "final": e[-1]}


def best_lag(rec: dict[str, Samples], rep: dict[str, Samples], names: Sequence[str]) -> tuple[float, float]:
    """The shift of the replay (s, + = the replay is late) that best matches the recording over `names`,
    and the RMS (summed over names) left at that shift. Searches +-LAG_RANGE_S."""
    best = (0.0, math.inf)
    steps = int(round(LAG_RANGE_S / LAG_STEP_S))
    for k in range(-steps, steps + 1):
        lag = k * LAG_STEP_S
        total, n = 0.0, 0
        for name in names:
            for _, e in _errors(rec.get(name, []), rep.get(name, []), lag):
                total += e * e
                n += 1
        if n and total / n < best[1]:
            best = (lag, total / n)
    return best[0], math.sqrt(best[1]) if best[1] < math.inf else math.nan


def compare_states(recorded: Sequence[tuple[float, pb.State]], replayed: Sequence[tuple[float, pb.State]]) -> dict[str, Any]:
    rec, rep = state_series(recorded), state_series(replayed)
    channels = {}
    for name in sorted(rec):
        st = _stats(_errors(rec[name], rep.get(name, [])))
        st["recorded"] = len(rec[name])
        channels[name] = st
    drive = [n for n in rec if n.endswith(".applied") and not n.startswith("pan")]
    lag, rms = best_lag(rec, rep, drive) if drive else (math.nan, math.nan)
    return {"recorded_states": len(recorded), "replayed_states": len(replayed), "channels": channels,
            "time_alignment": {"best_lag_s": lag, "rms_at_best_lag": rms,
                               "note": "positive: the replay is late against the recording"}}


Pose = tuple[float, float, float, float]       # t, x, y, yaw_deg


def path_length(path: Sequence[Pose]) -> float:
    return sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(path, path[1:]))


def _angle_diff(a: float, b: float) -> float:
    return (a - b + 180.0) % 360.0 - 180.0


def compare_paths(recorded: Sequence[Pose], replayed: Sequence[Pose]) -> dict[str, Any]:
    """Position and heading error at each recorded sample (replay interpolated), both paths given as
    (t, x, y, yaw_deg) with t from the start of the replayed commands. Both must be in the same
    frame and start from the same pose, as a twin restarted at the recording's start does. Recorded
    samples outside the replayed span are not matched; `recorded` and `n` give the coverage."""
    xs = [(t, x) for t, x, _, _ in replayed]
    ys = [(t, y) for t, _, y, _ in replayed]
    errs: list[tuple[float, float, float]] = []      # t, position error, heading error
    for t, x, y, yaw in recorded:
        rx, ry = interp(xs, t), interp(ys, t)
        if rx is None or ry is None:
            continue
        j = min(range(len(replayed)), key=lambda k: abs(replayed[k][0] - t))
        errs.append((t, math.hypot(rx - x, ry - y), abs(_angle_diff(replayed[j][3], yaw))))
    if not errs:
        return {"n": 0, "recorded": len(recorded)}
    pe = [e for _, e, _ in errs]
    return {"n": len(errs), "recorded": len(recorded), "max_position_error_m": max(pe), "rms_position_error_m": math.sqrt(sum(e * e for e in pe) / len(pe)),
            "final_position_error_m": pe[-1], "final_heading_error_deg": errs[-1][2],
            "max_heading_error_deg": max(h for _, _, h in errs),
            "recorded_path_m": path_length(recorded), "replayed_path_m": path_length(replayed)}


MIN_SPAN_COVERAGE = 0.95      # of the session's Intent span the replay must have played
MIN_SAMPLE_COVERAGE = 0.9     # of the recorded samples of each channel the comparison must have matched


def coverage(report: dict[str, Any], span_s: float, played_s: float) -> dict[str, Any]:
    """How much of the recording the comparison covers; `complete` is false when the replay was cut short
    or too few recorded samples found a replayed one to meet (a short replay otherwise looks like a match)."""
    span = min(1.0, played_s / span_s) if span_s > 0 else 1.0
    fractions = [st["n"] / st["recorded"] for st in report.get("states", {}).get("channels", {}).values()
                 if st.get("recorded")]
    p = report.get("path")
    if p and p.get("recorded"):
        fractions.append(p["n"] / p["recorded"])
    low = min(fractions) if fractions else 0.0
    return {"played_s": played_s, "session_span_s": span_s, "span_fraction": span, "min_sample_fraction": low,
            "complete": span >= MIN_SPAN_COVERAGE and low >= MIN_SAMPLE_COVERAGE}


def format_report(report: dict[str, Any]) -> str:
    lines = [f"playback of {report.get('session', '?')} into {report.get('robot', '?')}: "
             f"{report.get('intents', 0)} Intents over {report.get('span_s', 0):.1f} s, "
             f"exit code {report.get('exit_code')}"]
    c = report.get("coverage")
    if c:
        lines.append(f"coverage: replayed {c['played_s']:.1f} of {c['session_span_s']:.1f} s, at least "
                     f"{c['min_sample_fraction'] * 100:.0f} % of each channel's recorded samples matched: "
                     + ("complete" if c["complete"] else "INCOMPLETE, do not trust the figures below"))
    s = report.get("states")
    if s:
        lines.append(f"state ({s['recorded_states']} recorded, {s['replayed_states']} replayed samples):")
        for name, st in s["channels"].items():
            if st["n"]:
                lines.append(f"  {name:22s} max {st['max_abs']:8.2f}  rms {st['rms']:8.2f}  final {st['final']:+8.2f}")
            else:
                lines.append(f"  {name:22s} no overlapping samples")
        ta = s["time_alignment"]
        lines.append(f"  time alignment: best lag {ta['best_lag_s']:+.2f} s (rms {ta['rms_at_best_lag']:.2f}); {ta['note']}")
    p = report.get("path")
    if p and p.get("n"):
        lines.append(f"path ({p['n']} samples): max error {p['max_position_error_m'] * 100:.1f} cm, rms "
                     f"{p['rms_position_error_m'] * 100:.1f} cm, final {p['final_position_error_m'] * 100:.1f} cm, "
                     f"heading final {p['final_heading_error_deg']:.1f} deg; length {p['recorded_path_m']:.2f} m "
                     f"recorded, {p['replayed_path_m']:.2f} m replayed")
    return "\n".join(lines)

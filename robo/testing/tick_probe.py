"""Measure the console's command tick while its window is active, in the background, minimised and hidden.

    python -m robo.testing.tick_probe [--phases active:20,background:45,minimised:90,active:10,hidden:90,active:10]
                                      [--log FILE] [-- <console arguments>]

Starts the console against the fake rover (as `robo.testing.fake_session` does), takes control, walks the
window through the phases and prints, for each, the tick's mean and worst interval from the console's own
tick log (`ROBO_TICK_LOG`, robo/console/tick_stats.py), and then the longest gap between two Intents as
the fake rover received them: what a robot's command timeout sees. The first seconds of a phase are reported
separately from the rest, because an operating system slows a hidden window's timers only after a while
(macOS App Nap). It opens a real window and, for `background`, brings Finder to the front: run it on a
desk you are not typing at. A game controller that is plugged in and remembered for the fake rover is
bound as usual; the log's `pad` column says whether one was.

The same module is the console process of that session (it is started with --robot): it runs the ordinary
console and adds the timers that change the window's state.
"""
from __future__ import annotations

import argparse
import csv
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path

PHASES_ENV = "ROBO_TICK_PROBE_PHASES"
STARTS_ENV = "ROBO_TICK_PROBE_STARTS"     # the console process notes when each phase began (wall clock)
DEFAULT_PHASES = "active:20,background:45,minimised:90,active:10,hidden:90,active:10"
SETTLE_S = 10.0     # a phase's first seconds, reported apart


def parse_phases(text: str) -> list[tuple[str, float]]:
    out = []
    for part in text.split(","):
        name, _, seconds = part.strip().partition(":")
        if name not in ("active", "background", "minimised", "hidden"):
            raise ValueError(f"unknown phase {name!r}")
        out.append((name, float(seconds)))
    return out


def _application(selector: bytes, argument: int = 0) -> None:
    """Send NSApplication one message through the Objective-C runtime (no extra package needed):
    hide: and unhide: are what Cmd-H does and its undo, activateIgnoringOtherApps: brings the
    application to the front even when another process started it."""
    import ctypes
    import ctypes.util
    objc = ctypes.cdll.LoadLibrary(ctypes.util.find_library("objc"))
    ctypes.cdll.LoadLibrary(ctypes.util.find_library("AppKit"))
    objc.objc_getClass.restype = ctypes.c_void_p
    objc.objc_getClass.argtypes = [ctypes.c_char_p]
    objc.sel_registerName.restype = ctypes.c_void_p
    objc.sel_registerName.argtypes = [ctypes.c_char_p]
    send = objc.objc_msgSend
    send.restype = ctypes.c_void_p
    send.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p]
    app = send(objc.objc_getClass(b"NSApplication"), objc.sel_registerName(b"sharedApplication"), None)
    send(app, objc.sel_registerName(selector), argument)


def _console_process(argv: list[str]) -> int:
    from robo.console import app_bundle
    app_bundle.enter()
    import robo.console.__main__ as console_main
    from PyQt6.QtCore import QTimer

    phases = parse_phases(os.environ[PHASES_ENV])
    plain_timers = console_main._timers

    mac = sys.platform == "darwin"

    def enter(win, name: str, index: int) -> None:
        win.tick_note = f"{index}:{name}"
        with open(os.environ[STARTS_ENV], "a") as f:
            f.write(f"{index},{name},{time.time():.3f}\n")
        if name != "hidden":
            if mac:
                _application(b"unhide:")
            win.show()
        if name == "active":
            win.showNormal()
            win.raise_()
            win.activateWindow()
            if mac:
                _application(b"activateIgnoringOtherApps:", 1)
        elif name == "background":
            win.showNormal()
            if mac:
                subprocess.Popen(["open", "-a", "Finder"])
        elif name == "minimised":
            win.showMinimized()
        else:
            if mac:
                _application(b"hide:")
            # Cmd-H is refused for an application that is not in front; taking the window off the
            # screen leaves the process with nothing visible either way.
            QTimer.singleShot(1000, lambda: win.tick_note == f"{index}:{name}"
                              and win.window_state() != "hidden" and win.hide())

    def timers(win, args, close) -> None:
        plain_timers(win, args, close)
        QTimer.singleShot(1500, win.take_control)
        at = 0.0
        for index, (name, seconds) in enumerate(phases):
            QTimer.singleShot(int(at * 1000), lambda n=name, i=index: enter(win, n, i))
            at += seconds
        # The last timer may itself be late if the window's timers are being slowed: that is the finding.
        QTimer.singleShot(int(at * 1000), close)

    console_main._timers = timers
    return console_main.main(argv)


def report(log: Path, phases: list[tuple[str, float]]) -> list[dict]:
    rows = list(csv.DictReader(log.open()))
    out = []
    for index, (name, seconds) in enumerate(phases):
        mine = [r for r in rows if r["note"] == f"{index}:{name}"]
        for part, chunk in (("first %d s" % SETTLE_S, mine[:int(SETTLE_S)]), ("after", mine[int(SETTLE_S):])):
            ticks = sum(int(r["ticks"]) for r in chunk)
            if not ticks:
                continue
            mean = sum(float(r["mean_ms"]) * int(r["ticks"]) for r in chunk) / ticks
            out.append({"phase": name, "part": part, "planned_s": seconds, "log_lines": len(chunk), "ticks": ticks,
                        "mean_ms": round(mean, 2), "worst_ms": max(float(r["worst_ms"]) for r in chunk),
                        "window": "/".join(sorted({r["window"] for r in chunk})),
                        "holding": all(r["holding"] == "1" for r in chunk), "pad": all(r["pad"] == "1" for r in chunk)})
    return out


def wire_gaps(arrivals: list[float], starts: list[tuple[str, float]]) -> list[dict]:
    """The longest gap between consecutive Intents in each phase. `arrivals` are when the robot received
    each Intent and `starts` each phase's name and start, on one clock; a gap belongs to the phase it ends
    in, so the stall of a window-state change counts for the state being entered."""
    out = []
    for i, (name, start) in enumerate(starts):
        end = starts[i + 1][1] if i + 1 < len(starts) else float("inf")
        gaps = [b - a for a, b in zip(arrivals, arrivals[1:]) if start <= b < end]
        out.append({"phase": name, "intents": len(gaps), "worst_gap_ms": round(1000 * max(gaps), 1) if gaps else None})
    return out


def main(argv: list[str] | None = None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    if "--robot" in argv and PHASES_ENV in os.environ:
        return _console_process(argv)
    console_args: list[str] = []
    if "--" in argv:
        i = argv.index("--")
        argv, console_args = argv[:i], argv[i + 1:]
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--phases", default=DEFAULT_PHASES)
    ap.add_argument("--log", default=None, help="keep the console's tick log here (default: a temporary file)")
    args = ap.parse_args(argv)
    phases = parse_phases(args.phases)
    log = Path(args.log) if args.log else Path(tempfile.mkdtemp(prefix="tick-probe-")) / "tick.csv"
    if log.exists():
        log.unlink()
    starts_file = log.with_suffix(".phases")
    starts_file.write_text("")
    os.environ[PHASES_ENV] = args.phases
    os.environ[STARTS_ENV] = str(starts_file)
    os.environ["ROBO_TICK_LOG"] = str(log)
    from robo.testing import fake_session
    arrivals: list[float] = []

    def inspect(adapter) -> None:
        to_wall = time.time() - time.monotonic()      # the adapter stamps what it receives on the monotonic clock
        arrivals.extend(r.t + to_wall for r in list(adapter.received) if r.topic == "cmd/intent")

    code = fake_session.main(["--no-cameras", "--console-module", "robo.testing.tick_probe", "--", *console_args],
                             inspect=inspect)
    print(f"tick log: {log}")
    print(f"{'phase':<11}{'part':<12}{'window':<11}{'ticks':>6}{'mean ms':>9}{'worst ms':>10}  holding pad")
    for r in report(log, phases):
        print(f"{r['phase']:<11}{r['part']:<12}{r['window']:<11}{r['ticks']:>6}{r['mean_ms']:>9.2f}{r['worst_ms']:>10.1f}"
              f"  {str(r['holding']):<7} {r['pad']}")
    starts = [(name, float(t)) for _, name, t in (line.split(",") for line in starts_file.read_text().splitlines())]
    print("\nIntents as the fake rover received them:")
    print(f"{'phase':<11}{'intents':>8}{'worst gap ms':>14}")
    for g in wire_gaps(arrivals, starts):
        gap = "-" if g["worst_gap_ms"] is None else f"{g['worst_gap_ms']:.1f}"
        print(f"{g['phase']:<11}{g['intents']:>8}{gap:>14}")
    return code


if __name__ == "__main__":
    raise SystemExit(main())

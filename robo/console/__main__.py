"""Open one robot's console window, or with no robot the New Connection dialog to choose one.

    python -m robo.console --robot rover --description PATH [--screenshot OUT.png --screenshot-after S]
                           [--exit-after S] [--tab state|map|history|events|setup] [--new-connection]
    python -m robo.console [--screenshot OUT.png --screenshot-after S] [--exit-after S]

A window's bus session comes from its environment (ROBO_NS, ROBO_ZENOH_*), set by whoever started it: the
launcher, or the New Connection dialog of another window.
"""
from __future__ import annotations

import argparse
import getpass
import os
import signal
import socket
import sys
import time
from pathlib import Path

TABS = {"state": "state_tab", "map": "map_tab", "history": "history_tab", "events": "events_tab",
        "setup": "setup_tab"}     # the window attribute of each tab


def _app(title: str):
    from PyQt6.QtWidgets import QApplication

    from robo.console import branding, macos, theme
    app = QApplication(sys.argv[:1])
    macos.keep_timers_through_window_animations()
    branding.apply(app)
    app.setApplicationDisplayName(title)
    theme.apply(app)
    return app


def _timers(widget, args, close) -> None:
    from PyQt6.QtCore import QTimer

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: QTimer.singleShot(0, close))
    if args.screenshot:
        out = Path(args.screenshot)

        def grab() -> None:
            out.parent.mkdir(parents=True, exist_ok=True)
            widget.grab().save(str(out))
            print(f"screenshot: {out}", flush=True)

        QTimer.singleShot(int(args.screenshot_after * 1000), grab)
    for spec in args.press or []:        # "map_tab.explore_button:8": click that button of the window after 8 s
        path, _, after = spec.rpartition(":")

        def press(path: str = path) -> None:
            target = widget
            for name in path.split("."):
                target = getattr(target, name)
            if target.isEnabled():
                target.click()
            else:
                print(f"press: {path} is disabled: {target.toolTip()}", flush=True)

        QTimer.singleShot(int(float(after) * 1000), press)
    for spec in args.fill or []:         # "map_tab.map_name=kitchen:6": put the text in that field after 6 s
        left, _, after = spec.rpartition(":")
        path, _, text = left.partition("=")

        def fill(path: str = path, text: str = text) -> None:
            target = widget
            for name in path.split("."):
                target = getattr(target, name)
            target.setText(text)

        QTimer.singleShot(int(float(after) * 1000), fill)
    if args.exit_after is not None:
        QTimer.singleShot(int(args.exit_after * 1000), close)


def choose(args) -> int:
    """No robot given: the New Connection dialog alone. Opening an entry starts its window and exits once
    that window is up; Cancel exits."""
    from robo import crash
    crash.install("console")
    from robo.console.new_connection import NewConnectionDialog

    app = _app("New Connection — robo-control")
    dlg = NewConnectionDialog(None)
    dlg.finished.connect(lambda _r: app.quit())
    dlg.show()
    dlg.raise_()
    dlg.activateWindow()
    _timers(dlg, args, dlg.reject)
    app.exec()
    crash.uninstall()
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m robo.console", description="One robot's console window.")
    ap.add_argument("--robot", help="robot id on the bus (none: choose in the New Connection dialog)")
    ap.add_argument("--description", help="the robot's robo/robot.json")
    ap.add_argument("--label", default=None, help="how other participants see this console")
    ap.add_argument("--screenshot", default=None, help="grab the window to this PNG")
    ap.add_argument("--screenshot-after", type=float, default=3.0)
    ap.add_argument("--exit-after", type=float, default=None, help="close the window after this many seconds")
    ap.add_argument("--press", action="append", metavar="WIDGET:S", help="screenshots and demos: click this widget "
                    "(an attribute path of the window, e.g. map_tab.explore_button) after S seconds")
    ap.add_argument("--fill", action="append", metavar="WIDGET=TEXT:S", help="screenshots and demos: put TEXT in this "
                    "field (e.g. map_tab.map_name=kitchen) after S seconds")
    ap.add_argument("--tab", choices=sorted(TABS), default="state")
    ap.add_argument("--size", default="1440x900")
    ap.add_argument("--new-connection", action="store_true", help="open the New Connection dialog at start")
    args = ap.parse_args(argv)
    if bool(args.robot) != bool(args.description):
        ap.error("--robot and --description go together")
    if not args.robot:
        return choose(args)

    from robo import crash
    crash.install("console", robot_id=args.robot)

    from robo import bus as busmod
    from robo import registry
    from robo.console.settings import Settings
    from robo.console.window import ConsoleWindow
    from robo.controller import RobotDescription

    description = RobotDescription.load(args.description)
    if description.id != args.robot:
        print(f"warning: description is for '{description.id}', not '{args.robot}'; using '{args.robot}'",
              file=sys.stderr)
        description.id = args.robot

    app = _app(f"{description.name} — robo-control")
    bus = busmod.Bus()
    label = args.label or f"console {getpass.getuser()}@{socket.gethostname().split('.')[0]}"
    win = ConsoleWindow(description, bus, label=label, settings=Settings(description.id))

    def on_crash() -> None:
        win.controller.stop("console crash", wait=True)
        win.controller.release()

    crash.set_on_crash(on_crash)
    crash.set_notify(lambda record: win.crash_reported.emit(record))

    w, h = (int(v) for v in args.size.lower().split("x"))
    win.resize(w, h)
    if args.tab == "map":
        win.show_map_tab(True)         # otherwise it joins when the robot publishes a pose or a map
    win.tabs.setCurrentWidget(getattr(win, TABS[args.tab]))
    win.show()
    win.raise_()
    win.activateWindow()

    # This machine's console registry: what the New Connection dialog marks as already open.
    record = registry.ConsoleRecord(pid=os.getpid(), ppid=os.getppid(), robot_id=description.id,
                                    namespace=busmod.namespace(), connect=list(bus.connect), scouting=bus.scouting,
                                    started=time.time())

    def attached(a: tuple) -> None:
        record.hostname, record.endpoints, record.simulated, record.attached = a[0], list(a[1]), a[2], a[3]
        try:
            registry.write(registry.CONSOLES, record)
        except OSError:
            pass

    try:
        registry.write(registry.CONSOLES, record)
    except OSError:
        pass
    win.attachment_changed.connect(attached)
    if args.new_connection:
        win.open_new_connection()
    _timers(win, args, win.close)

    try:
        code = app.exec()
    finally:
        registry.remove(record.path)
    win.shutdown()
    bus.close()
    crash.uninstall()
    return code


if __name__ == "__main__":
    from robo.console import app_bundle
    app_bundle.enter()
    sys.exit(main())

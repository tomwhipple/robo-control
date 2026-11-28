"""Open one robot's console window.

    python -m robo.console --robot rover --description PATH [--screenshot OUT.png --screenshot-after S]
                           [--exit-after S] [--tab state|history|events|setup]
"""
from __future__ import annotations

import argparse
import getpass
import os
import signal
import socket
import sys
from pathlib import Path

TABS = {"state": 0, "history": 1, "events": 2, "setup": 3}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m robo.console", description="One robot's console window.")
    ap.add_argument("--robot", required=True, help="robot id on the bus")
    ap.add_argument("--description", required=True, help="the robot's robo/robot.json")
    ap.add_argument("--label", default=None, help="how other participants see this console")
    ap.add_argument("--screenshot", default=None, help="grab the window to this PNG")
    ap.add_argument("--screenshot-after", type=float, default=3.0)
    ap.add_argument("--exit-after", type=float, default=None, help="close the window after this many seconds")
    ap.add_argument("--tab", choices=sorted(TABS), default="state")
    ap.add_argument("--size", default="1440x900")
    args = ap.parse_args(argv)

    from robo import crash
    crash.install("console", robot_id=args.robot)

    from PyQt6.QtCore import QTimer
    from PyQt6.QtWidgets import QApplication

    from robo import bus as busmod
    from robo.console import branding, theme
    from robo.console.connection import LOCAL, startup_connection
    from robo.console.settings import Settings
    from robo.console.simulator import Simulator
    from robo.console.window import ConsoleWindow
    from robo.controller import RobotDescription

    description = RobotDescription.load(args.description)
    if description.id != args.robot:
        print(f"warning: description is for '{description.id}', not '{args.robot}'; using '{args.robot}'",
              file=sys.stderr)
        description.id = args.robot

    app = QApplication(sys.argv[:1])
    branding.apply(app)
    app.setApplicationDisplayName(f"{description.name} — robo-control")
    theme.apply(app)
    settings = Settings(description.id)
    startup = startup_connection(settings)
    try:
        bus = busmod.Bus(connect=startup.connect, scouting=startup.scouting)
    except Exception as err:  # a saved host Zenoh rejects: fall back to the environment
        startup.note = f"saved robot host '{startup.text}' not used: {err}"
        startup.source, startup.text = LOCAL, ""
        bus = busmod.Bus()
    label = args.label or f"console {getpass.getuser()}@{socket.gethostname().split('.')[0]}"
    win = ConsoleWindow(description, bus, label=label, settings=settings, startup=startup,
                        simulator=Simulator(args.description, description.id))

    def on_crash() -> None:
        win.controller.stop("console crash", wait=True)
        win.controller.release()

    crash.set_on_crash(on_crash)
    crash.set_notify(lambda record: win.crash_reported.emit(record))

    w, h = (int(v) for v in args.size.lower().split("x"))
    win.resize(w, h)
    win.tabs.setCurrentIndex(TABS[args.tab])
    win.show()
    win.raise_()
    win.activateWindow()

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: QTimer.singleShot(0, win.close))

    if args.screenshot:
        out = Path(args.screenshot)

        def grab() -> None:
            out.parent.mkdir(parents=True, exist_ok=True)
            win.grab().save(str(out))
            print(f"screenshot: {out}", flush=True)

        QTimer.singleShot(int(args.screenshot_after * 1000), grab)
    if args.exit_after is not None:
        QTimer.singleShot(int(args.exit_after * 1000), win.close)

    code = app.exec()
    win.shutdown()
    bus.close()
    crash.uninstall()
    return code


if __name__ == "__main__":
    from robo.console import app_bundle
    app_bundle.enter()
    sys.exit(main())

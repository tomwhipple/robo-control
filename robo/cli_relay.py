"""A robot's own text command line on the bus (docs/interfaces.md §12): the biped's ESP32 CLI through its adapter.

    python -m robo.cli_relay [--robot biped] [--connect HOST] [--description PATH] [--listen]

A terminal for a person: it takes control of the robot as a human (`ROLE_HUMAN`; the adapter relays a line only
from a human holding control), keeps it with neutral `Intent`s at 20 Hz as every controller does, sends each line
typed on stdin as a `CliLine`, and prints what comes back on `cli/out`: `> line` for a line the adapter relayed,
the robot's lines as they are, and `! ...` for a refusal (`CLI_DENIED`) or a lost hold. End it with an end of file
(Ctrl-D) or Ctrl-C: like every controller it then sends Stop and releases control (docs/interfaces.md §2), so the
robot is benched. `--listen` takes nothing and sends nothing: it only prints `cli/out`, which anyone may read.

Taking control pre-empts whoever holds it (a person takes from anyone), the console included. A line typed here is
the robot's own CLI: `run` arms it and `bench` benches it as on its USB tether (the biped's pi/bipedd/README.md says
what that means for its adapter's arm level).

`CliClient` is the same without a terminal, for tests and tools: it sends lines and collects the output and the
refusals. `line_problem` is the adapter's rule for a line, so a client can refuse one before sending it.

Exit status: 0 done; 1 control was not granted or was lost; 64 the arguments are not usable.
"""
from __future__ import annotations

import argparse
import getpass
import os
import select
import socket
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable

import robo_v1_pb2 as pb
from robo import bus as robo_bus
from robo.endpoints import robot_endpoint

DENIED = "CLI_DENIED"
# Info.limits key: the robot has a command line on the bus, and how its adapter reaches it ("uart", "wifi", or
# "none (why)": the biped's bipedd).
PATH_LIMIT = "cli"
# Info.limits key: the longest line the robot's command line takes (the biped: 192, linkproto::kMaxCliLine).
MAX_LINE_LIMIT = "cli_max_line"
TICK_S = 0.05
USAGE = 64


def line_problem(text: str, max_len: int | None = None) -> str | None:
    """Why the adapter would refuse this line, or None: empty, longer than max_len (when known), or anything but
    printable ASCII (a control character, a line end, a byte above 126)."""
    if not text:
        return "an empty line"
    if max_len is not None and len(text) > max_len:
        return f"{len(text)} characters, more than the robot's {max_len}"
    bad = next((c for c in text if not " " <= c <= "~"), None)
    if bad is not None:
        return f"a character that is not printable ASCII ({ord(bad):#04x})"
    return None


def max_line(info: pb.Info | None) -> int | None:
    """The robot's line limit from its Info, or None when it does not say."""
    try:
        return int(info.limits[MAX_LINE_LIMIT]) if info is not None and MAX_LINE_LIMIT in info.limits else None
    except ValueError:
        return None


def cli_path(info: pb.Info | None) -> str | None:
    """How the robot's adapter reaches its command line (Info.limits `cli`), or None when it has no `cli` topic."""
    return info.limits[PATH_LIMIT] if info is not None and PATH_LIMIT in info.limits else None


def no_path(info: pb.Info | None) -> str | None:
    """Why the adapter has no way to the robot's command line now ("none (why)": the why, or "none"), else None."""
    p = cli_path(info)
    if p is None or not p.startswith("none"):
        return None
    why = p[len("none"):].strip()
    if why.startswith("(") and why.endswith(")"):
        why = why[1:-1].strip()
    return why or "none"


def parse_denial(text: str) -> tuple[str, int, str] | None:
    """A `CLI_DENIED` text, "<controller_id> line <line_seq>: <reason>", as (controller_id, line_seq, reason); None
    when it does not read so."""
    head, sep, reason = text.partition(": ")
    who, _, seq = head.rpartition(" line ")
    if not sep or not who or not seq.isdigit():
        return None
    return who, int(seq), reason


@dataclass
class Output:
    text: str
    input: bool
    controller_id: str
    line_seq: int


class CliClient:
    """Sends lines for one robot's command line as `controller_id` and collects `cli/out` and `CLI_DENIED`.

    `on_output(Output)` and `on_denied(text)` run on the bus's threads. Sending does not check control: the adapter
    does, and answers a refusal with `CLI_DENIED`. `keep=False` keeps no `outputs` and `denials` (the callbacks
    only), for a client that runs for hours and keeps its own bounded view (the console's command-line pane)."""

    def __init__(self, bus: robo_bus.Bus, robot_id: str, controller_id: str, *,
                 on_output: Callable[[Output], None] | None = None,
                 on_denied: Callable[[str], None] | None = None, keep: bool = True) -> None:
        self.bus = bus
        self.robot_id = robot_id
        self.controller_id = controller_id
        self._on_output = on_output
        self._on_denied = on_denied
        self._keep = keep
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        # The sender's own sequence, rising across runs as a MapCommand's request_id does.
        self._seq = time.time_ns() // 1000
        self.outputs: list[Output] = []
        self.denials: list[str] = []
        self.info: pb.Info | None = None
        bus.subscribe(robo_bus.cli_out_key(robot_id), self._out)
        bus.subscribe(robo_bus.robot_key(robot_id, "event"), self._event)
        bus.subscribe(robo_bus.robot_key(robot_id, "info"), self._info)

    def send(self, text: str) -> int:
        """Publish one line; returns its line_seq. ValueError when `line_problem` refuses it."""
        problem = line_problem(text, max_line(self.info))
        if problem:
            raise ValueError(problem)
        with self._lock:
            self._seq += 1
            seq = self._seq
        self.bus.publish(robo_bus.cli_in_key(self.robot_id),
                         pb.CliLine(controller_id=self.controller_id, line_seq=seq, text=text))
        return seq

    def wait_for(self, pred: Callable[[], bool], timeout: float) -> bool:
        """Wait until pred() (called under the client's lock) is true; False after timeout seconds."""
        with self._cond:
            return self._cond.wait_for(pred, timeout)

    def _out(self, _key: str, m: pb.CliOutput) -> None:
        o = Output(m.text, m.input, m.controller_id, m.line_seq)
        with self._cond:
            if self._keep:
                self.outputs.append(o)
            self._cond.notify_all()
        if self._on_output:
            self._on_output(o)

    def _event(self, _key: str, m: pb.Event) -> None:
        if m.code != DENIED:
            return
        with self._cond:
            if self._keep:
                self.denials.append(m.text)
            self._cond.notify_all()
        if self._on_denied:
            self._on_denied(m.text)

    def _info(self, _key: str, m: pb.Info) -> None:
        with self._cond:
            self.info = m


def _description(robot_id: str, path: str | None) -> Path | None:
    if path:
        return Path(path)
    from robo.robots import known_robots
    return next((r.description for r in known_robots() if r.id == robot_id and r.present), None)


def _print(text: str) -> None:
    print(text, flush=True)


def _show(o: Output) -> None:
    _print(f"> {o.text}" if o.input else o.text)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m robo.cli_relay", description=__doc__.split("\n\n")[0].strip())
    ap.add_argument("--robot", default="biped", help="the robot's id on the bus (default biped)")
    ap.add_argument("--connect", metavar="HOST", help="the robot's host or endpoint (biped.local, 192.168.2.31:7447); "
                                                      "default: find it by scouting")
    ap.add_argument("--description", metavar="PATH", help="the robot's robot.json (default: robots.json's repo)")
    ap.add_argument("--listen", action="store_true", help="only print the robot's command line; take nothing")
    ap.add_argument("--take-s", type=float, default=3.0, help="seconds to wait for control (default %(default)s)")
    args = ap.parse_args(argv)
    connect = None
    if args.connect:
        try:
            connect = [robot_endpoint(args.connect) or args.connect]
        except ValueError as err:
            print(f"cli_relay: --connect: {err}", file=sys.stderr)
            return USAGE
    desc_path = None if args.listen else _description(args.robot, args.description)
    if not args.listen and desc_path is None:
        print(f"cli_relay: no description for robot {args.robot}: pass --description PATH", file=sys.stderr)
        return USAGE
    bus = robo_bus.Bus(connect=connect) if connect else robo_bus.Bus()
    try:
        if args.listen:
            CliClient(bus, args.robot, "", on_output=_show)
            try:
                while True:
                    time.sleep(1.0)
            except KeyboardInterrupt:
                return 0
        return _terminal(bus, args.robot, desc_path, args.take_s)
    finally:
        bus.close()


def _terminal(bus: robo_bus.Bus, robot_id: str, desc_path: Path, take_s: float) -> int:
    from robo.controller import Controller, RobotDescription
    ctl = Controller(bus, RobotDescription.load(desc_path), role=pb.ROLE_HUMAN,
                     label=f"cli relay, {getpass.getuser()}@{socket.gethostname()}")
    cli = CliClient(bus, robot_id, ctl.id, on_output=_show, on_denied=lambda t: _print(f"! {t}"))
    done = threading.Event()

    def ticker() -> None:
        while not done.wait(TICK_S):
            ctl.tick()

    ctl.take()
    t = threading.Thread(target=ticker, name="cli-relay-tick", daemon=True)
    t.start()
    deadline = time.monotonic() + take_s
    while not ctl.holds_control and time.monotonic() < deadline:
        time.sleep(0.05)
    if not ctl.holds_control:
        _print(f"! control of {robot_id} was not granted within {take_s:g} s")
        done.set()
        ctl.release()
        return 1
    _print(f"holding control of {robot_id} as {ctl.id}; type CLI lines, Ctrl-D to stop and release")
    status = 0
    fd = sys.stdin.fileno()
    buf = b""
    try:
        while True:
            if not ctl.holds_control:
                _print("! control was lost (taken by someone else, expired, or the adapter restarted)")
                status = 1
                break
            if not select.select([fd], [], [], 0.2)[0]:
                continue
            chunk = os.read(fd, 4096)
            if not chunk:
                break
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode(errors="replace").rstrip("\r")
                if not line.strip():
                    continue
                try:
                    cli.send(line)
                except ValueError as err:
                    _print(f"! not sent: {err}")
    except KeyboardInterrupt:
        pass
    finally:
        done.set()
        t.join(1.0)
        ctl.shutdown("cli relay closed")
    return status


if __name__ == "__main__":
    sys.exit(main())

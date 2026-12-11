"""Run the wander behaviour against the rover's simulated stack and record what happened.

The real stack, as `make console ROBOT=rover` starts it minus the window: the MuJoCo twin with the
firmware core, and roverd, started by robo.launch on a private namespace with scouting off and a
private registry. The wander process finds the simulator through that registry, exactly as
`make wander` does. The twin's pose file is sampled at 10 Hz; notes, events and control state are read
off the bus.

    python -m robo.testing.wander_sim --start -2.0 2.0 135 --for 60 --png /tmp/path.png

Used by tests/test_wander_sim.py, and by hand for robustness runs (`--wander-arg`, `--twin-arg`).
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import subprocess
import sys
import threading
import time
import uuid
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable

import robo_v1_pb2 as pb
from robo import bus as busmod
from robo import launch, registry
from robo.testing import procs
from robo.testing.room import Room, path_length, plot
from robo.testing.wire import free_port


@dataclass
class WanderRun:
    start: tuple[float, float, float]
    run_dir: Path
    exit_code: int | None = None
    output: str = ""
    path: list[tuple[float, float, float, float]] = field(default_factory=list)   # t, x, y, yaw_deg
    wall: list[float] = field(default_factory=list)                              # time.time() of each
    notes: list[tuple[float, str]] = field(default_factory=list)
    events: list[tuple[float, str, str]] = field(default_factory=list)
    summary: dict[str, Any] = field(default_factory=dict)
    final_state: pb.State | None = None
    final_control: pb.ControlState | None = None
    controller_id: str = ""
    # Entries into the firmware's slow zone: a State whose range reads below slow_cm (Info.limits, the
    # firmware's Hello) while its applied wheels are net-forward, which is the condition of its cap.
    # Counted on the rising edge. The SLOWED flag is not what is counted: it shows only when the cap
    # bites, and the wander's speed is below the creep. The wander's own stop distances lie beyond the
    # zone, so a cruise should never enter it.
    slow_cm: float | None = None     # from Info.limits; None until an Info says
    slow_zone_entries: int = 0
    # The same, for what is ahead: the poses at which a State had the range inside the zone and the wheels
    # net-forward are kept, and metrics() counts the entries where an obstacle really is ahead of the body
    # within the zone (Room.ahead_m). A beam wide enough to read a wall beside the path holds the range
    # inside the zone without anything ahead; the firmware's cap reacts to that too, harmlessly.
    _zone_poses: list[tuple[bool, tuple[float, float, float]]] = field(default_factory=list)
    _in_zone: bool = False           # the last State seen was in the zone

    def count_notes(self, prefix: str) -> int:
        return sum(1 for _, n in self.notes if n.startswith(prefix))

    def count_events(self, code: str) -> int:
        return sum(1 for _, c, _ in self.events if c == code)

    def on_info(self, m: pb.Info) -> None:
        raw = m.limits.get("slow_cm")
        if not raw:
            return
        try:
            self.slow_cm = float(raw)
        except ValueError:
            print(f"wander_sim: Info.limits slow_cm {raw!r} is not a number; no slow zone is counted",
                  file=sys.stderr, flush=True)

    def in_slow_zone(self, m: pb.State) -> bool:
        rng = next((s for s in m.sensors if s.name == "range"), None)
        if self.slow_cm is None or rng is None or not rng.valid or not rng.value < self.slow_cm:
            return False
        return sum(a.applied for a in m.actuators if a.name in ("left_wheel", "right_wheel")) > 0

    def on_state(self, m: pb.State, pose: dict | None = None) -> None:
        """`pose`: the twin's pose read as this State arrived. Without it the last sample of the run loop is
        used, which a stalled loop leaves stale (a turning rover then counts at the wrong heading;
        robo-control#155)."""
        zone = self.in_slow_zone(m)
        if zone and not self._in_zone:
            self.slow_zone_entries += 1
        self._in_zone = zone
        if pose is not None:
            self._zone_poses.append((zone, (pose["x"], pose["y"], pose["yaw_deg"])))
        elif self.path:
            _, x, y, yaw = self.path[-1]
            self._zone_poses.append((zone, (x, y, yaw)))

    def slow_zone_ahead_entries(self, room: Room) -> int:
        """Entries into the slow zone with an obstacle ahead of the body inside it."""
        if self.slow_cm is None:
            return 0
        n, was = 0, False
        for zone, (x, y, yaw) in self._zone_poses:
            ahead = zone and room.ahead_m(x, y, yaw) * 100 < self.slow_cm
            n += ahead and not was
            was = ahead
        return n

    def metrics(self, room: Room) -> dict[str, Any]:
        xy = [(x, y) for _, x, y, _ in self.path]
        per: dict[str, float] = {}
        for x, y in xy:
            for name, gap in room.clearances(x, y).items():
                per[name] = min(per.get(name, 1e9), gap)
        visible = {b.name for b in room.obstacles if room.visible(b)}
        seen = {k: v for k, v in per.items() if k in visible}
        hidden = {k: v for k, v in per.items() if k not in visible}
        vis_name = min(seen, key=seen.get) if seen else ""
        return {
            "path_m": path_length(xy),
            "min_clearance_m": seen.get(vis_name, float("nan")), "nearest": vis_name,
            "min_clearance_hidden_m": min(hidden.values()) if hidden else float("nan"),
            "quadrants": sorted({room.quadrant(x, y) for x, y in xy} - {""}),
            "regions": sorted({room.region(x, y) for x, y in xy} - {""}),
            "states": {s: self.count_notes(s + ":") for s in ("SCAN", "TURN", "CRUISE", "ESCAPE", "WAIT")},
            "slow_cm": self.slow_cm, "slow_zone_entries": self.slow_zone_entries,
            "slow_zone_ahead_entries": self.slow_zone_ahead_entries(room),
        }


def _wait(cond: Callable[[], Any], timeout: float, what: str, proc: subprocess.Popen | None = None) -> Any:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = cond()
        if value:
            return value
        if proc is not None and proc.poll() is not None:
            raise RuntimeError(f"the launcher exited ({proc.returncode}) while waiting for {what}")
        time.sleep(0.05)
    raise RuntimeError(f"timed out waiting for {what}")


def read_pose(run_dir: Path) -> dict | None:
    for _ in range(10):
        try:
            return json.loads((run_dir / "pose.json").read_text())
        except (OSError, ValueError):
            time.sleep(0.01)
    return None


def run(start: tuple[float, float, float], duration: float, run_dir: Path, *, wander_args: list[str] = (),
        twin_args: list[str] = (), build: bool = False, sim_time: bool = False,
        during: Callable[[busmod.Bus, str, float, "WanderRun"], None] | None = None) -> WanderRun:
    """Start the stack at `start` (x, y, yaw_deg), run the wander for `duration` s, return the record.
    `sim_time`: `duration` is seconds of the twin's own clock (the `t` of its pose file), not of the wall's. The
    twin gives up simulated time it cannot keep up with (its max catch-up), so on a machine busy with other work
    a wall-clock minute holds less driving than on a quiet one, and a bound on the path that is right alone fails
    (robo-control#155: 1.6 m in 120 s against 2.5 m, three runs in three under starvation). The run then ends with
    a SIGTERM to the wander (motion zero, HOME, RELEASE, as at the end of `--for`) once the twin has run `duration`
    s, within a wall limit of four times that.
    `during(bus, namespace, elapsed_s, record)` is called about 10 times a second while it runs."""
    run_dir = Path(run_dir)
    run_dir.mkdir(parents=True, exist_ok=True)
    cfg = run_dir / "cfg"
    ns = "t_wander_" + uuid.uuid4().hex[:8]
    port = free_port()
    clean = {k: v for k, v in os.environ.items() if not k.startswith("ROBO_ZENOH_")}
    env = launch.stack_env(dict(clean, ROBO_NS=ns, ROBO_CONFIG_DIR=str(cfg), QT_QPA_PLATFORM="offscreen"))
    twin = ["--no-render", "--start", *(f"{v:g}" for v in start), *twin_args]
    cmd = [sys.executable, "-m", "robo.launch", "--robot", "rover", "--sim", "--core", "--no-console", "--no-logger",
           "--bus-port", str(port), "--run-dir", str(run_dir), "--extra", "twin=" + " ".join(twin)]
    if not build:
        cmd.append("--no-build")
    rec = WanderRun(start=start, run_dir=run_dir)
    launcher = procs.popen(cmd, env=env, cwd=launch.CHECKOUT, stdout=open(run_dir / "launch.out", "w"),
                           stderr=subprocess.STDOUT)
    b = None
    wander = None
    try:
        _wait(lambda: (run_dir / "pose.json").exists(), 120, "the twin", launcher)
        [sim] = _wait(lambda: registry.running_sims(cfg), 60, "the simulator record", launcher)
        b = busmod.Bus(connect=[sim.endpoint], scouting=False, listen=["tcp/127.0.0.1:0"])
        t0 = time.monotonic()
        last: dict[str, Any] = {}
        b.subscribe(f"{ns}/session/note",
                    lambda k, m: rec.notes.append((time.monotonic() - t0, m.text)) if m.author == "wander" else None)
        b.subscribe(f"{ns}/robot/rover/event",
                    lambda k, m: rec.events.append((time.monotonic() - t0, m.code, m.text)))
        def on_info(_key: str, m: pb.Info) -> None:
            last["info"] = m
            rec.on_info(m)

        b.subscribe(f"{ns}/robot/rover/info", on_info)

        def on_state(_key: str, m: pb.State) -> None:
            last["state"] = m
            rec.on_state(m, read_pose(run_dir) if rec.path else None)

        b.subscribe(f"{ns}/robot/rover/state", on_state)
        b.subscribe(f"{ns}/robot/rover/control/state", lambda k, m: last.__setitem__("control", m))
        _wait(lambda: last.get("info") is not None, 30, "an Info", launcher)   # the slow zone, from its limits
        _wait(lambda: last.get("state") is not None and last["state"].mode == "IDLE", 30, "an IDLE State")
        summary = run_dir / "summary.json"
        wenv = launch.stack_env(dict(clean, ROBO_CONFIG_DIR=str(cfg)))
        wenv.pop("ROBO_NS", None)
        wander = procs.popen(
            [sys.executable, "-m", "robo.autonomy.wander", "--robot", "rover", "--for",
             f"{duration * 4 + 60 if sim_time else duration:g}",
             "--summary", str(summary), "--trace", str(run_dir / "trace.jsonl"), *wander_args],
            env=wenv, cwd=launch.CHECKOUT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        out: list[str] = []
        reader = threading.Thread(target=lambda: out.extend(wander.stdout), daemon=True)
        reader.start()
        t0 = time.monotonic()
        deadline = t0 + (duration * 4 + 105 if sim_time else duration + 45)
        sim0: float | None = None
        ended = False
        while wander.poll() is None and time.monotonic() < deadline:
            p = read_pose(run_dir)
            if p is not None:
                rec.path.append((time.monotonic() - t0, p["x"], p["y"], p["yaw_deg"]))
                rec.wall.append(time.time())
                if sim_time and "t" in p:
                    sim0 = p["t"] if sim0 is None else sim0
                    if not ended and p["t"] - sim0 >= duration:
                        ended = True
                        wander.send_signal(signal.SIGTERM)       # "SIGTERM received": HOME, RELEASE, exit 0
            if during is not None:
                during(b, ns, time.monotonic() - t0, rec)
            c = last.get("control")
            if c is not None and c.holder_label == "wander":
                rec.controller_id = c.holder_id
            time.sleep(0.1)
        if wander.poll() is None:
            wander.send_signal(signal.SIGTERM)
            wander.wait(15)
        reader.join(5)
        rec.exit_code = wander.returncode
        rec.output = "".join(out)
        time.sleep(0.6)                        # one more State and ControlState after the release
        rec.final_state, rec.final_control = last.get("state"), last.get("control")
        if summary.exists():
            rec.summary = json.loads(summary.read_text())
        (run_dir / "path.json").write_text(json.dumps([[w, *p] for w, p in zip(rec.wall, rec.path)]))
        return rec
    finally:
        if wander is not None:
            procs.stop(wander, signal.SIGKILL, 0)
        if b is not None:
            b.close()
        procs.stop(launcher, signal.SIGTERM)   # not SIGINT: see robo/testing/procs.py


def report(rec: WanderRun, room: Room, png: Path | None, title: str) -> dict[str, Any]:
    m = rec.metrics(room)
    if png is not None:
        lines = [f"start ({rec.start[0]:+.2f}, {rec.start[1]:+.2f}) yaw {rec.start[2]:+.0f} deg",
                 f"path {m['path_m']:.2f} m in {rec.path[-1][0] if rec.path else 0:.0f} s",
                 f"min clearance {m['min_clearance_m'] * 100:.0f} cm ({m['nearest']})",
                 f"below-sensor crate: {m['min_clearance_hidden_m'] * 100:.0f} cm",
                 f"quadrants {' '.join(m['quadrants'])}; 3x3 regions {' '.join(m['regions'])}",
                 "states entered: " + ", ".join(f"{k} {v}" for k, v in m["states"].items() if v),
                 f"in the firmware's slow zone {m['slow_zone_entries']} times ({m['slow_zone_ahead_entries']} with something ahead)", f"exit code {rec.exit_code}"]
        plot(room, [(x, y, yaw) for _, x, y, yaw in rec.path], png, title, lines)
    return m


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Run the wander behaviour in the rover's simulation and report.")
    ap.add_argument("--start", nargs=3, type=float, default=[0, 0, 0], metavar=("X", "Y", "YAW_DEG"))
    ap.add_argument("--for", dest="duration", type=float, default=60)
    ap.add_argument("--run-dir", type=Path, default=None)
    ap.add_argument("--png", type=Path)
    ap.add_argument("--wander-arg", action="append", default=[], help="an argument for the wander (repeat)")
    ap.add_argument("--twin-arg", action="append", default=[], help="an argument for the twin (repeat)")
    args = ap.parse_args(argv)
    import tempfile
    run_dir = args.run_dir or Path(tempfile.mkdtemp(prefix="wander-sim-"))
    rec = run(tuple(args.start), args.duration, run_dir, wander_args=args.wander_arg, twin_args=args.twin_arg)
    room = Room.from_model(launch.robot_repo("rover") / "sim" / "rover.xml")
    m = report(rec, room, args.png, f"wander from {tuple(args.start)}")
    print(rec.output)
    print(json.dumps(m, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())

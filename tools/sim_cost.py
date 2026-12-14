"""What rendering simulators cost the lab server: CPU, frame rate and simulation speed of one, two, ... rover simulators
that have a console attached and their mapper running (docs/lab-server.md, "Simulator service").

    python -m tools.sim_cost [--sims 1 2] [--seconds 60] [--out FILE.json] [--extra mapper=--no-keyframes]

Starts a lab simulator service of its own (a private bus namespace, loopback, the unit's defaults: it renders), then for
each count N starts N rover simulators at once and, for `--seconds`, plays the console's part on each: reads both camera
streams (mast, overview) and sends Explore, so the rover drives, the camera sees new floor and the mapper works. Every
second it samples the CPU time of every process of the simulators (the twin, roverslam, roverd, the rest: from /proc),
the frames each stream delivered, and how fast each twin's simulated time ran against the wall clock (1.0 is real time;
below it the twin cannot keep up). It prints the means and writes every sample to --out. It stops everything it started.
It never touches `robo-*` services: its service is its own process.

CPU is in cores (1.0 = one core fully used). The machine's own load is printed with each result: other work running at the
same time (gates, training, other simulators) is in the machine's numbers, not in the simulators'.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import signal
import statistics
import subprocess
import sys
import threading
import time
import uuid
from pathlib import Path
from urllib.request import urlopen

import robo_v1_pb2 as pb
from robo import bus, labsim, mapcontrol
from robo.endpoints import reachable_url
from robo.testing import procs
from robo.testing.wire import free_port

REPO = Path(__file__).resolve().parents[1]
TICK = os.sysconf("SC_CLK_TCK")


def cpu_seconds(pid: int) -> float:
    try:
        fields = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
        return (int(fields[11]) + int(fields[12])) / TICK       # utime + stime
    except (OSError, IndexError, ValueError):
        return 0.0


def kind_of(cmdline: str) -> str:
    for name in ("rover_twin", "roverslam", "roverd"):
        if name in cmdline:
            return name
    return "other"


class Stream:
    """Counts the frames of one MJPEG stream."""

    def __init__(self, url: str) -> None:
        self.frames = 0
        self._stop = threading.Event()
        threading.Thread(target=self._run, args=(url,), daemon=True).start()

    def _run(self, url: str) -> None:
        while not self._stop.is_set():
            try:
                with urlopen(url, timeout=15) as resp:
                    while not self._stop.is_set():
                        length = 0
                        while True:
                            line = resp.readline()
                            if not line:
                                raise ConnectionError("stream ended")
                            if line.strip() == b"" and length:
                                break
                            if line.lower().startswith(b"content-length:"):
                                length = int(line.split(b":")[1])
                        if resp.read(length)[:2] == b"\xff\xd8":
                            self.frames += 1
            except Exception:  # noqa: BLE001 - a stream that is not there yet delivers no frames
                self._stop.wait(0.5)

    def close(self) -> None:
        self._stop.set()


def twin_time(path: Path) -> float:
    try:
        return float(json.loads(path.read_text())["t"])
    except (OSError, ValueError, KeyError):
        return float("nan")


def twin_xy(path: Path) -> tuple[float, float]:
    try:
        p = json.loads(path.read_text())
        return float(p["x"]), float(p["y"])
    except (OSError, ValueError, KeyError):
        return float("nan"), float("nan")


def measure(client: labsim.Client, n: int, seconds: float, ns_env: str) -> dict:
    sims = [client.start("rover", timeout_s=400) for _ in range(n)]
    buses, streams, controls = [], [], []
    try:
        for sim in sims:
            env = sim.bus_env()
            connect = env["ROBO_ZENOH_CONNECT"].split(",")
            b = bus.Bus(connect=connect, scouting=False, listen=["tcp/127.0.0.1:0"])
            buses.append(b)
            os.environ["ROBO_NS"] = sim.namespace
            info: list[pb.Info] = []
            b.subscribe(bus.robot_key("rover", "info"), lambda _k, m, info=info: info.append(m), pb.Info)
            mc = mapcontrol.MapControl(lambda c, b=b, ns=sim.namespace: b.publish(f"{ns}/robot/rover/map/command", c),
                                       requester="sim_cost")
            b.subscribe(bus.map_status_key("rover"), lambda _k, m, mc=mc: mc.apply_status(m), pb.MapStatus)
            controls.append(mc)
            deadline = time.monotonic() + 120
            while not info and time.monotonic() < deadline:
                time.sleep(0.2)
            cams = {k: Stream(reachable_url(v, connect)) for k, v in info[-1].cameras.items()}
            streams.append(cams)
        os.environ["ROBO_NS"] = ns_env
        for mc in controls:     # wait for each mapper, then Explore: the rover drives and the mapper works
            deadline = time.monotonic() + 240
            while not mc.present() and time.monotonic() < deadline:
                time.sleep(0.2)
            mc.explore(pb.ExploreLimits(time_limit_s=3600))
        time.sleep(15)          # let the runs get going and the first frames flow
        marked = {sim.id: [p for p, _ in procs.marked(sim.namespace, "ROBO_NS")] for sim in sims}
        samples = []
        last_cpu = {sim.id: {pid: cpu_seconds(pid) for pid in pids} for sim, pids in zip(sims, marked.values())}
        last_frames = [{k: s.frames for k, s in cams.items()} for cams in streams]
        last_t = [twin_time(Path(sim.run_dir) / "pose.json") for sim in sims]
        last_xy = [twin_xy(Path(sim.run_dir) / "pose.json") for sim in sims]
        last_wall = time.monotonic()
        for _ in range(int(seconds)):
            time.sleep(1.0)
            now = time.monotonic()
            dt = now - last_wall
            row = {"load1": os.getloadavg()[0], "sims": []}
            for i, sim in enumerate(sims):
                kinds: dict[str, float] = {}
                for pid, cmd in procs.marked(sim.namespace, "ROBO_NS"):
                    c = cpu_seconds(pid)
                    kinds[kind_of(cmd)] = kinds.get(kind_of(cmd), 0.0) + (c - last_cpu[sim.id].get(pid, c)) / dt
                    last_cpu[sim.id][pid] = c
                t = twin_time(Path(sim.run_dir) / "pose.json")
                fps = {k: (s.frames - last_frames[i][k]) / dt for k, s in streams[i].items()}
                last_frames[i] = {k: s.frames for k, s in streams[i].items()}
                xy = twin_xy(Path(sim.run_dir) / "pose.json")
                moved = math.hypot(xy[0] - last_xy[i][0], xy[1] - last_xy[i][1]) if xy[0] == xy[0] else 0.0
                last_xy[i] = xy if xy[0] == xy[0] else last_xy[i]
                row["sims"].append({"cpu": kinds, "fps": fps, "speed": (t - last_t[i]) / dt, "moved_m": moved,
                                    "exploring": controls[i].exploring})
                last_t[i] = t
            last_wall = now
            samples.append(row)
        return summarise(n, samples)
    finally:
        for cams in streams:
            for s in cams.values():
                s.close()
        for b in buses:
            b.close()
        os.environ["ROBO_NS"] = ns_env
        for sim in sims:
            try:
                client.stop(sim.id)
            except labsim.LabSimError as err:
                print(f"stop {sim.id}: {err}", file=sys.stderr)


def summarise(n: int, samples: list[dict]) -> dict:
    def mean(values: list[float]) -> float:
        values = [v for v in values if v == v]
        return round(statistics.fmean(values), 2) if values else float("nan")

    kinds = sorted({k for r in samples for s in r["sims"] for k in s["cpu"]})
    cams = sorted({k for r in samples for s in r["sims"] for k in s["fps"]})
    return {
        "simulators": n, "seconds": len(samples), "machine_load1_mean": mean([r["load1"] for r in samples]),
        "cores_per_simulator": {k: mean([s["cpu"].get(k, 0.0) for r in samples for s in r["sims"]]) for k in kinds},
        "cores_all_simulators": mean([sum(sum(s["cpu"].values()) for s in r["sims"]) for r in samples]),
        "frames_per_second": {k: mean([s["fps"].get(k, 0.0) for r in samples for s in r["sims"]]) for k in cams},
        "driven_m_per_simulator": round(sum(s["moved_m"] for r in samples for s in r["sims"]) / n, 2),
        "exploring_share": mean([1.0 if s["exploring"] else 0.0 for r in samples for s in r["sims"]]),
        "sim_speed_mean": mean([s["speed"] for r in samples for s in r["sims"]]),
        "sim_speed_min": round(min((s["speed"] for r in samples for s in r["sims"] if s["speed"] == s["speed"]), default=float("nan")), 2),
        "samples": samples,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--sims", type=int, nargs="+", default=[1, 2], help="the counts to measure, one after the other")
    ap.add_argument("--seconds", type=float, default=60)
    ap.add_argument("--out", type=Path)
    ap.add_argument("--extra", action="append", default=[], metavar="NAME=ARGS",
                    help="for a process of every simulator, as the service's --extra (mapper=--no-keyframes: the mapper "
                         "without keyframes, to compare)")
    args = ap.parse_args()
    port = free_port()
    ns = f"cost_{uuid.uuid4().hex[:8]}"
    os.environ.update(ROBO_NS=ns, ROBO_ZENOH_SCOUTING="0")
    os.environ.pop("ROBO_ZENOH_CONNECT", None)
    env = {**os.environ, "ROBO_ZENOH_LISTEN": f"tcp/127.0.0.1:{port}", "PYTHONPATH": f"{REPO}:{REPO}/build/gen/py"}
    env.pop("ROBO_ZENOH_CONNECT", None)
    os.environ.pop("ROBO_ZENOH_LISTEN", None)
    proc = procs.popen([sys.executable, "-m", "robo.labsim.service", "--loopback", "--no-build", "--no-logger",
                        "--max", str(max(args.sims)), "--start-timeout", "300",
                        *[a for e in args.extra for a in ("--extra", e)]], env=env, cwd=REPO)
    lab_bus = bus.Bus(connect=[f"tcp/127.0.0.1:{port}"], listen=["tcp/127.0.0.1:0"])
    client = labsim.Client(lab_bus, requester="sim_cost")
    results = []
    try:
        if client.service(60) is None:
            print("the simulator service did not come up", file=sys.stderr)
            return 1
        for n in args.sims:
            result = measure(client, n, args.seconds, ns)
            results.append(result)
            print(json.dumps({k: v for k, v in result.items() if k != "samples"}, indent=1), flush=True)
    finally:
        client.close()
        lab_bus.close()
        procs.stop(proc, signal.SIGTERM, 60)
    if args.out:
        args.out.write_text(json.dumps(results, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())

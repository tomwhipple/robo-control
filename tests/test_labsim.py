"""The lab simulator service (robo/labsim): start, list and stop on the wire, its cap, its refusal of a stack that
says it is real, and that nothing of a simulator outlives its stop or the service's.

The service runs as a process on a private bus (a test namespace, a loopback port, scouting off); its
simulators listen on loopback (--loopback). Asserted on the wire: its `lab/simulators` announcements, its
replies, and what a simulator's own bus says; and in the process table (/proc, or `ps` where there is none):
which processes are left.
"""
import json
import os
import signal
import subprocess
import sys
import threading
import time
import uuid
from pathlib import Path

import pytest

import robo_v1_pb2 as pb
from robo import bus, labsim, launch
from robo.controller import Controller, RobotDescription
from robo.testing.wire import free_port

REPO = Path(__file__).resolve().parents[1]
FAKE = REPO / "robo" / "testing" / "fake_rover.json"
ROVER = launch.robot_repo("rover")
pytestmark = pytest.mark.timeout(150)


def wait_until(cond, timeout: float, what: str):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = cond()
        if value:
            return value
        time.sleep(0.05)
    raise AssertionError(f"timed out waiting for {what}")


def _ps() -> list[tuple[int, str, str]]:
    """This user's processes as (pid, state, command line followed by environment), from `ps`: where there
    is no /proc (macOS). `e` appends each process's environment to its command."""
    out = subprocess.run(["ps", "eww", "-x", "-o", "pid=,stat=,command="], capture_output=True, text=True).stdout
    rows = []
    for line in out.splitlines():
        parts = line.split(None, 2)
        if len(parts) == 3 and parts[0].isdigit():
            rows.append((int(parts[0]), parts[1], parts[2]))
    return rows


def procs_of(namespace: str) -> list[int]:
    """Live processes of a simulator: every process of its stack runs with ROBO_NS = its namespace."""
    if not Path("/proc").is_dir():
        mark = f"ROBO_NS={namespace}"
        return [pid for pid, state, text in _ps() if "Z" not in state and mark in text.split()]
    mark = f"ROBO_NS={namespace}".encode()
    out = []
    for p in Path("/proc").iterdir():
        if not p.name.isdigit():
            continue
        try:
            env = (p / "environ").read_bytes().split(b"\0")
            state = next((ln for ln in (p / "status").read_text().splitlines() if ln.startswith("State:")), "")
        except OSError:
            continue
        if mark in env and "zombie" not in state:
            out.append(int(p.name))
    return out


def cmdline(pid: int) -> bytes:
    if not Path("/proc").is_dir():
        return next((text.encode() for p, _, text in _ps() if p == pid), b"")
    try:
        return Path(f"/proc/{pid}/cmdline").read_bytes()
    except OSError:
        return b""


def fake_repo(tmp_path: Path, *adapter_args: str) -> Path:
    """A robot repo holding the fake rover's description, whose simulated stack is the fake adapter."""
    d = json.loads(FAKE.read_text())
    d["launch"]["sim"][0]["cmd"] += list(adapter_args)
    repo = tmp_path / f"fake-{uuid.uuid4().hex[:6]}"
    (repo / "robo").mkdir(parents=True)
    (repo / "robo" / "robot.json").write_text(json.dumps(d))
    return repo


class Lab:
    """The service as a process on a private bus, and a client and an observer of its announcements."""

    def __init__(self, monkeypatch, tmp_path: Path, repo: Path, *args: str) -> None:
        self.tmp = tmp_path
        self.port = free_port()
        self.ns = f"t_{uuid.uuid4().hex[:10]}"
        monkeypatch.setenv("ROBO_NS", self.ns)
        monkeypatch.setenv("ROBO_ZENOH_SCOUTING", "0")
        monkeypatch.delenv("ROBO_ZENOH_LISTEN", raising=False)
        monkeypatch.delenv("ROBO_ZENOH_CONNECT", raising=False)
        env = {**os.environ, "ROBO_ZENOH_LISTEN": f"tcp/127.0.0.1:{self.port}",
               "PYTHONPATH": f"{REPO}:{REPO}/build/gen/py"}
        self.run_root = tmp_path / "runs"
        self.run_root.mkdir()
        self.proc = subprocess.Popen(
            [sys.executable, "-m", "robo.labsim.service", "--robot", f"rover={repo}", "--loopback", "--no-build",
             "--no-logger", "--run-root", str(self.run_root), "--start-timeout", "60", *args],
            env=env, cwd=REPO, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        self.lines: list[str] = []
        threading.Thread(target=lambda: self.lines.extend(self.proc.stdout), daemon=True).start()
        self.endpoint = f"tcp/127.0.0.1:{self.port}"
        self.bus = bus.Bus(connect=[self.endpoint], listen=["tcp/127.0.0.1:0"])
        self.client = labsim.Client(self.bus, requester="pytest")
        self._lock = threading.Lock()
        self.heard: list[tuple[float, pb.LabSimulators]] = []
        self.bus.subscribe(bus.lab_key(labsim.ANNOUNCE), self._on, pb.LabSimulators)
        assert self.client.service(30) is not None, "the service did not announce itself:\n" + "".join(self.lines)
        wait_until(lambda: self.heard, 5, "the observer to hear the service")

    def _on(self, _key: str, m: pb.LabSimulators) -> None:
        with self._lock:
            self.heard.append((time.monotonic(), m))

    def latest(self) -> pb.LabSimulators:
        with self._lock:
            return self.heard[-1][1]

    def listed(self) -> dict[str, pb.LabSimulator]:
        return {s.id: s for s in self.latest().simulators}

    def close(self) -> None:
        self.client.close()
        self.bus.close()
        if self.proc.poll() is None:
            self.proc.send_signal(signal.SIGTERM)
            try:
                self.proc.wait(40)
            except subprocess.TimeoutExpired:
                self.proc.kill()


@pytest.fixture
def lab_factory(monkeypatch, tmp_path):
    labs = []

    def make(repo: Path | None = None, *args: str) -> Lab:
        lab = Lab(monkeypatch, tmp_path, repo or fake_repo(tmp_path), *args)
        labs.append(lab)
        return lab

    yield make
    for lab in labs:
        lab.close()


def sim_bus(sim: labsim.Simulator) -> bus.Bus:
    """A session on the simulator's own bus, as a console window on it would open."""
    env = sim.bus_env()
    return bus.Bus(connect=env["ROBO_ZENOH_CONNECT"].split(","), scouting=False, listen=["tcp/127.0.0.1:0"])


def test_start_list_stop(lab_factory):
    lab = lab_factory()
    assert lab.latest().robots == ["rover"] and lab.latest().max_running == 3 and not lab.latest().simulators

    sim = lab.client.start("rover")
    assert sim.id == "rover-sim1" and sim.state == "running" and sim.simulated and sim.requester == "pytest"
    assert sim.namespace == f"{lab.ns}_labsim1", "a namespace of its own, never the lab's"
    assert sim.endpoints and all(e.startswith("tcp/127.0.0.1:") for e in sim.endpoints)
    listed = wait_until(lambda: lab.listed().get(sim.id), 1, "the simulator in the announcement")
    assert listed.state == pb.LAB_SIM_RUNNING and listed.simulated and listed.namespace == sim.namespace
    assert len(procs_of(sim.namespace)) >= 2, "its stack runs (the launcher and the adapter)"

    # A controller on the simulator's bus (its namespace, its endpoint) finds a simulated robot and drives it.
    b = sim_bus(sim)
    os.environ["ROBO_NS"] = sim.namespace  # the controller keys its topics by the environment's namespace
    try:
        c = Controller(b, RobotDescription.load(FAKE), label="lab test")
        wait_until(lambda: c.info is not None and c.state is not None, 15, "Info and State from the simulator")
        assert c.info.simulated and c.info.robot_id == "rover"
        c.take()
        wait_until(lambda: c.holds_control, 10, "control of the simulator")
        c.release()
    finally:
        os.environ["ROBO_NS"] = lab.ns
        b.close()

    t_stop = time.monotonic()
    stopped = lab.client.stop(sim.id)
    assert stopped.id == sim.id
    wait_until(lambda: sim.id not in lab.listed(), 3, "the entry gone from the announcement")
    assert time.monotonic() - t_stop < 20
    assert procs_of(sim.namespace) == [], "nothing of the simulator is left"
    assert not Path(sim.run_dir).exists(), "a cleanly stopped simulator leaves no run directory"
    with pytest.raises(labsim.LabSimError, match="no simulator 'rover-sim1'"):
        lab.client.stop(sim.id)


def test_refusals_and_the_cap(lab_factory):
    lab = lab_factory(None, "--max", "1")
    with pytest.raises(labsim.LabSimError, match="cannot simulate 'biped': it can start rover"):
        lab.client.start("biped")
    with pytest.raises(labsim.LabSimError, match="not a robot id"):
        lab.client.start("../rover")
    first = lab.client.start("rover")
    with pytest.raises(labsim.LabSimError, match=r"already runs 1 simulators \(at most 1\)"):
        lab.client.start("rover")
    assert list(lab.listed()) == [first.id]
    lab.client.stop(first.id)
    second = lab.client.start("rover")
    assert second.id == "rover-sim2" and second.namespace != first.namespace
    lab.client.stop(second.id)


def test_a_stack_that_says_it_is_real_is_never_listed(lab_factory, tmp_path):
    lab = lab_factory(fake_repo(tmp_path, "--claims-real"))
    with pytest.raises(labsim.LabSimError, match="does not say it is simulated"):
        lab.client.start("rover")
    assert all(not m.simulators or all(s.state == pb.LAB_SIM_STARTING for s in m.simulators)
               for _, m in lab.heard), "never announced as running"
    wait_until(lambda: not lab.latest().simulators, 3, "the empty list")
    assert procs_of(f"{lab.ns}_labsim1") == [], \
        "its processes are gone"
    runs = list(lab.run_root.iterdir())
    assert len(runs) == 1 and (runs[0] / "launch.log").exists(), "its logs are kept"


def test_a_stack_that_dies_is_removed(lab_factory):
    lab = lab_factory()
    sim = lab.client.start("rover")
    adapter = [p for p in procs_of(sim.namespace) if b"fake_adapter" in cmdline(p)]
    assert len(adapter) == 1
    os.kill(adapter[0], signal.SIGKILL)
    wait_until(lambda: sim.id not in lab.listed(), 10, "the dead simulator gone from the list")
    wait_until(lambda: procs_of(sim.namespace) == [], 10, "its other processes gone")


def test_stopping_the_service_stops_every_simulator(lab_factory):
    lab = lab_factory()
    sims = [lab.client.start("rover"), lab.client.start("rover")]
    assert all(procs_of(s.namespace) for s in sims)
    t0 = time.monotonic()
    lab.proc.send_signal(signal.SIGTERM)
    assert lab.proc.wait(40) == 0
    assert time.monotonic() - t0 < 30
    assert all(procs_of(s.namespace) == [] for s in sims), "no process of any simulator is left"
    wait_until(lambda: lab.heard and not lab.latest().simulators, 3, "a last, empty announcement")
    assert lab.client.service(0) is not None
    wait_until(lambda: lab.client.service(0) is None, labsim.ABSENT_AFTER_S + 2, "the client to call the service gone")
    assert any("stopped rover-sim1, rover-sim2" in ln for ln in lab.lines), "".join(lab.lines)


def test_console_endpoints_are_the_lan_and_the_tailnet(monkeypatch):
    from robo.labsim import service
    monkeypatch.setattr("robo.endpoints.local_ipv4_addresses", lambda: ["192.168.2.5"])
    info = ["tcp/192.168.2.5:4100", "tcp/172.17.0.1:4100", "tcp/192.168.32.1:4100", "tcp/100.105.166.4:4100",
            "tcp/100.105.166.4:7447"]
    assert service.console_endpoints(info, 4100, True) == ["tcp/192.168.2.5:4100", "tcp/100.105.166.4:4100"]
    assert service.console_endpoints(info, 4100, False) == ["tcp/127.0.0.1:4100"]


def test_cli(lab_factory, tmp_path):
    lab = lab_factory()
    env = {**os.environ, "PYTHONPATH": f"{REPO}:{REPO}/build/gen/py", "ROBO_ZENOH_CONNECT": lab.endpoint}

    def cli(*args: str, check: int = 0) -> str:
        out = subprocess.run([sys.executable, "-m", "robo.labsim", *args], env=env, cwd=REPO, capture_output=True,
                             text=True, timeout=90)
        assert out.returncode == check, out.stdout + out.stderr
        return out.stdout

    started = json.loads(cli("--json", "start", "rover"))
    assert started["state"] == "running" and started["simulated"] and started["namespace"] == f"{lab.ns}_labsim1"
    listing = json.loads(cli("--json", "list"))
    assert [s["id"] for s in listing["simulators"]] == ["rover-sim1"] and listing["robots"] == ["rover"]
    assert "rover-sim1" in cli("list")
    assert json.loads(cli("--json", "env", "rover-sim1")) == {
        "ROBO_NS": f"{lab.ns}_labsim1", "ROBO_ZENOH_SCOUTING": "0", "ROBO_ZENOH_CONNECT": started["endpoints"][0]}
    assert cli("stop", "rover-sim1").strip() == "rover-sim1: stopped"
    cli("stop", "rover-sim1", check=1)
    assert json.loads(cli("--json", "list"))["simulators"] == []
    # No service on a bus: exit 3, quickly.
    nobody = {**env, "ROBO_NS": "t_" + uuid.uuid4().hex[:10], "ROBO_ZENOH_CONNECT": f"tcp/127.0.0.1:{free_port()}"}
    out = subprocess.run([sys.executable, "-m", "robo.labsim", "--wait", "1", "list"], env=nobody, cwd=REPO,
                         capture_output=True, text=True, timeout=60)
    assert out.returncode == 3 and "no lab simulator service" in out.stderr


@pytest.mark.skipif(not (ROVER / "robo" / "robot.json").exists(), reason=f"no rover repo at {ROVER}")
def test_the_rover_simulated_on_the_lab_server(lab_factory):
    """The rover's real simulated stack (twin + roverd), started through the service and driven."""
    lab = lab_factory(ROVER, "--extra", "twin=--no-render")
    sim = lab.client.start("rover")
    assert sim.description_commit and sim.simulated
    b = sim_bus(sim)
    os.environ["ROBO_NS"] = sim.namespace
    try:
        c = Controller(b, RobotDescription.load(ROVER / "robo" / "robot.json"), label="lab test")
        wait_until(lambda: c.info is not None and c.state is not None, 30, "Info and State from roverd")
        assert c.info.simulated and c.info.hostname
        c.take()
        wait_until(lambda: c.holds_control, 10, "control of the simulated rover")
        pose = lambda: json.loads((Path(sim.run_dir) / "pose.json").read_text())  # noqa: E731
        x0 = pose()["x"]
        c.set_motion_engaged(False)
        c.tick()                      # neutral once since the take: motion arms
        c.set_motion_engaged(True)
        c.set_motion("linear", 0.4)
        deadline = time.monotonic() + 10
        while pose()["x"] - x0 < 0.1 and time.monotonic() < deadline:
            c.tick()
            time.sleep(0.05)
        assert pose()["x"] - x0 >= 0.1, "the simulated rover did not drive"
        c.shutdown("test done")
    finally:
        os.environ["ROBO_NS"] = lab.ns
        b.close()
    lab.client.stop(sim.id)
    wait_until(lambda: sim.id not in lab.listed(), 3, "the entry gone")
    assert procs_of(sim.namespace) == []

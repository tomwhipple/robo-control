"""New Connection's lab-server group: the lab simulator service's simulators listed, opened, started and stopped
from the dialog (robo/console/new_connection.py).

Against the real simulator service (`python -m robo.labsim.service`) as a process on a private bus (a test
namespace, a loopback port, scouting off), its simulators on loopback: the fake rover's stack, or a stack that
never comes up and so stays `starting`. The dialog's discovery session connects to the service's port. What a
window would be started with is asserted through the dialog's spawner seam; what the service was asked, in its
log.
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
from PyQt6.QtCore import Qt, QTimer
from PyQt6.QtWidgets import QApplication

from robo import bus as busmod
from robo import labsim, launch
from robo.console import new_connection as nc
from robo.robots import known_robots
from robo.testing.wire import free_port

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytestmark = pytest.mark.timeout(120)
FAKE = launch.CHECKOUT / "robo" / "testing" / "fake_rover.json"
PYTHONPATH = os.pathsep.join([str(launch.CHECKOUT), str(launch.CHECKOUT / "build" / "gen" / "py")])
BASE_ENV = {"PATH": "/usr/bin:/bin", "HOME": "/home/op", "QT_QPA_PLATFORM": "offscreen",
            "ROBO_NS": "t_window_ns", "ROBO_ZENOH_CONNECT": "tcp/10.9.9.9:7447", "ROBO_ZENOH_LISTEN": "tcp/127.0.0.1:0",
            "ROBO_ZENOH_SCOUTING": "0", "ROBO_ZENOH_MODE": "client", "ROBO_ROBOT_PATH_ROVER": "/repos/rover"}


def write_repo(base: Path, name: str, robot_id: str, robot_name: str, sim: list[dict] | None = None) -> Path:
    """A robot repo holding the fake rover's description under robot_id; `sim` replaces its simulated stack."""
    d = json.loads(FAKE.read_text())
    d.update(id=robot_id, name=robot_name)
    if sim is not None:
        d["launch"]["sim"] = sim
    repo = base / name
    (repo / "robo").mkdir(parents=True)
    (repo / "robo" / "robot.json").write_text(json.dumps(d))
    return repo


# An adapter that never opens its port: the service lists the simulator as starting until it is stopped (or the
# launcher gives up after 30 s).
NEVER_UP = [{"name": "adapter", "bus": "listen", "cmd": ["{python}", "-c", "import time; time.sleep(120)"]}]


@pytest.fixture
def repos(tmp_path):
    base = tmp_path / "repos"
    rover = write_repo(base, "rover-repo", "rover", "Rover")
    biped = write_repo(base, "biped-repo", "biped", "Biped", NEVER_UP)
    f = tmp_path / "robots.json"
    f.write_text(json.dumps({"rover": "rover-repo", "biped": "biped-repo"}))
    return {"rover": rover, "biped": biped, "known": known_robots(f, env={}, repos_base=base)}


class LabServer:
    """The simulator service as a process on a private bus, and an observer's client on that bus."""

    def __init__(self, monkeypatch, tmp_path: Path, robots: dict[str, Path], max_running: int = 3) -> None:
        self.ns = f"t_{uuid.uuid4().hex[:10]}"
        monkeypatch.setenv("ROBO_NS", self.ns)
        monkeypatch.setenv("ROBO_ZENOH_SCOUTING", "0")
        monkeypatch.delenv("ROBO_ZENOH_LISTEN", raising=False)
        monkeypatch.delenv("ROBO_ZENOH_CONNECT", raising=False)
        self.endpoint = f"tcp/127.0.0.1:{free_port()}"
        run_root = tmp_path / f"runs-{self.ns}"
        run_root.mkdir()
        env = {**os.environ, "ROBO_ZENOH_LISTEN": self.endpoint, "PYTHONPATH": PYTHONPATH,
               "ROBO_CONFIG_DIR": str(tmp_path / f"config-{self.ns}")}
        args = [a for rid, repo in robots.items() for a in ("--robot", f"{rid}={repo}")]
        self.proc = subprocess.Popen(
            [sys.executable, "-m", "robo.labsim.service", *args, "--max", str(max_running), "--loopback",
             "--no-build", "--no-logger", "--core", "--run-root", str(run_root), "--start-timeout", "60"],
            env=env, cwd=launch.CHECKOUT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        self.lines: list[str] = []
        threading.Thread(target=lambda: self.lines.extend(self.proc.stdout), daemon=True).start()
        self.bus = busmod.Bus(connect=[self.endpoint], scouting=False, listen=["tcp/127.0.0.1:0"])
        self.client = labsim.Client(self.bus, requester="pytest")
        assert self.client.service(30) is not None, "the service did not announce itself:\n" + "".join(self.lines)

    def listed(self) -> dict[str, labsim.Simulator]:
        svc = self.client.service(0)
        return {s.id: s for s in svc.simulators} if svc else {}

    def running(self, qtbot, sim_id: str) -> labsim.Simulator:
        """The simulator as the service lists it once it runs: the listing is published on its own, so it can still
        say "starting" when the reply to the start has already been acted on."""
        qtbot.waitUntil(lambda: getattr(self.listed().get(sim_id), "state", "") == "running", timeout=8000)
        return self.listed()[sim_id]

    def log(self, part: str) -> list[str]:
        return [ln.strip() for ln in list(self.lines) if part in ln]

    def start_in_background(self, robot_id: str) -> dict:
        out: dict = {}

        def run() -> None:
            try:
                out["sim"] = self.client.start(robot_id)
            except labsim.LabSimError as err:
                out["error"] = err

        threading.Thread(target=run, daemon=True).start()
        return out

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
    labs: list[LabServer] = []

    def make(robots: dict[str, Path], **kw) -> LabServer:
        lab = LabServer(monkeypatch, tmp_path, robots, **kw)
        labs.append(lab)
        return lab

    yield make
    for lab in labs:
        lab.close()


@pytest.fixture
def cfg(tmp_path):
    d = tmp_path / "cfg"
    d.mkdir()
    return d


class FakeChild:
    def __init__(self) -> None:
        self.pid = 4_100_000 + int(uuid.uuid4().int % 1000)

    def poll(self):
        return None

    def output(self) -> str:
        return ""


class Spawner:
    def __init__(self) -> None:
        self.jobs: list[nc.Launch] = []

    def __call__(self, job: nc.Launch):
        self.jobs.append(job)
        return FakeChild()


class Confirm:
    """The Stop simulator question's seam: records each question and gives `answer`."""

    def __init__(self, answer: bool = True) -> None:
        self.answer, self.questions = answer, []

    def __call__(self, question: str) -> bool:
        self.questions.append(question)
        return self.answer


def make_dialog(qtbot, known, cfg, endpoint: str, spawner=None, namespace: str | None = None, *, stop=None,
                confirm=None):
    disc = nc.Discovery(connect=[endpoint], scouting=False, enabled=True)
    dlg = nc.NewConnectionDialog(None, sources=nc.Sources(disc, config_base=cfg, period_s=0.1),
                                 spawner=spawner or Spawner(), known=known, namespace=namespace,
                                 base_env=dict(BASE_ENV), config_base=cfg, this_pid=-1, stop=stop,
                                 confirm=Confirm() if confirm is None else confirm)
    qtbot.addWidget(dlg)
    dlg.show()
    return dlg


def keys(dlg, group: str = nc.LAB) -> list[str]:
    g = dlg._groups[group]
    return [g.child(i).data(0, Qt.ItemDataRole.UserRole) or "" for i in range(g.childCount())]


def texts(dlg, col: int = 0, group: str = nc.LAB) -> list[str]:
    g = dlg._groups[group]
    return [g.child(i).text(col) for i in range(g.childCount())]


def tooltip(dlg, key: str) -> str:
    assert dlg._select(key)
    return dlg.tree.currentItem().toolTip(0)


def robo_env(env: dict) -> dict:
    return {k: v for k, v in env.items() if k.startswith("ROBO_")}


def lab_threads() -> list[threading.Thread]:
    return [t for t in threading.enumerate() if t.name.startswith("labsim-")]


# -- listing -------------------------------------------------------------------------------------------
def test_the_group_and_its_labels_follow_the_service(qtbot, repos, cfg, lab_factory):
    lab = lab_factory({"rover": repos["rover"]})
    sim = lab.client.start("rover")
    host = sim.host
    dlg = make_dialog(qtbot, repos["known"], cfg, lab.endpoint)
    qtbot.waitUntil(lambda: keys(dlg) == ["lab:rover-sim1", "labnew:rover"], timeout=8000)
    assert dlg._groups[nc.LAB].text(0) == f"LAB SERVER ({host})"
    assert texts(dlg) == [f"Rover (simulated on {host}) — rover-sim1", "+ New simulator on the lab server: Rover"]
    assert texts(dlg, 1)[0] == sim.endpoints[0].split("/", 1)[1]
    assert texts(dlg, 2)[0] == "running · by pytest"
    assert f"bus namespace {sim.namespace}" in tooltip(dlg, "lab:rover-sim1")
    assert keys(dlg, nc.ROBOTS) == [""]                               # not also a robot on the network
    dlg._select("lab:rover-sim1")
    assert dlg.open_btn.isEnabled() and dlg.stop_sim_btn.isVisible()
    dlg._select("labnew:rover")
    assert dlg.open_btn.isEnabled() and not dlg.stop_sim_btn.isVisible()

    lab.proc.send_signal(signal.SIGTERM)   # it stops its simulators, announces the empty list, and is gone
    qtbot.waitUntil(lambda: keys(dlg) == ["labnew:rover"], timeout=3000)
    t0 = time.monotonic()
    qtbot.waitUntil(lambda: keys(dlg) == ["labnew:"], timeout=int((labsim.ABSENT_AFTER_S + 3) * 1000))
    assert time.monotonic() - t0 > labsim.ABSENT_AFTER_S - 1.5     # silent for 3 s: no lab server
    assert dlg._groups[nc.LAB].text(0) == "LAB SERVER"
    assert texts(dlg) == ["+ New simulator on the lab server"] and texts(dlg, 2) == ["no lab server"]


def test_a_simulator_that_is_not_running_cannot_be_opened_and_stop_removes_it(qtbot, repos, cfg, lab_factory):
    lab = lab_factory({"biped": repos["biped"]})
    pending = lab.start_in_background("biped")
    spawner = Spawner()
    dlg = make_dialog(qtbot, repos["known"], cfg, lab.endpoint, spawner)
    qtbot.waitUntil(lambda: "lab:biped-sim1" in keys(dlg), timeout=8000)
    host = lab.listed()["biped-sim1"].host
    assert texts(dlg)[0] == f"Biped (simulated on {host}) — biped-sim1"
    assert texts(dlg, 2)[0] == "starting · by pytest"
    assert tooltip(dlg, "lab:biped-sim1").startswith("Not attachable: it is starting on the lab server")
    assert not dlg.open_btn.isEnabled() and dlg.status.text().startswith("Not attachable: it is starting")
    dlg.open_selected()
    assert spawner.jobs == []

    assert dlg.stop_sim_btn.isVisible() and dlg.stop_sim_btn.isEnabled()
    t0 = time.monotonic()
    qtbot.mouseClick(dlg.stop_sim_btn, Qt.MouseButton.LeftButton)
    assert time.monotonic() - t0 < 0.5                                 # asked off the GUI thread
    assert dlg.status.text() == f"Stopping biped-sim1 on the lab server ({host})…"
    qtbot.waitUntil(lambda: "lab:biped-sim1" not in keys(dlg), timeout=20000)
    qtbot.waitUntil(lambda: dlg.status.text() == f"biped-sim1 stopped on the lab server ({host})", timeout=5000)
    qtbot.waitUntil(lambda: "error" in pending, timeout=10000)
    assert "stopped while starting" in str(pending["error"])
    assert "biped-sim1" not in lab.listed() and spawner.jobs == []


# -- opening -------------------------------------------------------------------------------------------
def test_opening_a_lab_simulator_passes_its_bus_environment_and_stop_removes_it(qtbot, repos, cfg, lab_factory):
    lab = lab_factory({"rover": repos["rover"]})
    sim = lab.client.start("rover")
    spawner = Spawner()
    dlg = make_dialog(qtbot, repos["known"], cfg, lab.endpoint, spawner)
    qtbot.waitUntil(lambda: "lab:rover-sim1" in keys(dlg), timeout=8000)
    dlg._select("lab:rover-sim1")
    assert dlg.open_btn.isEnabled() and dlg.open_btn.isDefault()
    qtbot.mouseClick(dlg.open_btn, Qt.MouseButton.LeftButton)
    [job] = spawner.jobs
    assert job.argv == [sys.executable, "-m", "robo.console", "--robot", "rover", "--description",
                        str(repos["rover"].resolve() / "robo" / "robot.json")]
    # the window's ROBO_ZENOH_* dropped (no LISTEN, no MODE), the simulator's bus_env() added
    assert robo_env(job.env) == {**sim.bus_env(), "ROBO_ROBOT_PATH_ROVER": "/repos/rover"}
    assert sim.bus_env() == {"ROBO_NS": sim.namespace, "ROBO_ZENOH_SCOUTING": "0",
                             "ROBO_ZENOH_CONNECT": ",".join(sim.endpoints)}
    assert job.env["PYTHONPATH"] == PYTHONPATH and job.cwd == launch.CHECKOUT and not job.launcher
    assert dlg.status.text() == f"Opening the Rover simulator on {sim.host} in a new window…"

    # Stop, from the same entry: the entry goes with the next announcement
    assert dlg.stop_sim_btn.isEnabled()
    qtbot.mouseClick(dlg.stop_sim_btn, Qt.MouseButton.LeftButton)
    qtbot.waitUntil(lambda: "lab:rover-sim1" not in keys(dlg), timeout=30000)
    assert "rover-sim1" not in lab.listed()
    assert lab.log("stop 'rover-sim1' asked by") == [f"labsim: stop 'rover-sim1' asked by {nc.lab_requester()}"]
    assert len(spawner.jobs) == 1


# -- stopping asks first -------------------------------------------------------------------------------
def every_console(sim_id: str, host: str) -> str:
    return (f"Stop {sim_id} on {host}?\n\nA lab simulator is shared: stopping it stops it for every console "
            f"attached to it, on this machine and on any other.\n\n")


def test_stop_asks_first_and_declining_sends_no_stop(qtbot, repos, cfg, lab_factory):
    lab = lab_factory({"rover": repos["rover"]})
    sim = lab.client.start("rover")
    confirm = Confirm(answer=False)
    dlg = make_dialog(qtbot, repos["known"], cfg, lab.endpoint, confirm=confirm)
    qtbot.waitUntil(lambda: "lab:rover-sim1" in keys(dlg), timeout=8000)
    dlg._select("lab:rover-sim1")
    qtbot.mouseClick(dlg.stop_sim_btn, Qt.MouseButton.LeftButton)
    assert confirm.questions == [every_console("rover-sim1", sim.host) + "No console window on this machine is "
                                 "attached to it; consoles on other machines may be."]
    assert dlg.status.text() == f"Not stopped: rover-sim1 keeps running on the lab server ({sim.host})"
    assert lab_threads() == []
    qtbot.wait(int(labsim.ANNOUNCE_PERIOD_S * 2500))
    assert lab.listed()["rover-sim1"].state == "running"
    assert lab.log("stop 'rover-sim1'") == [] and lab.log("stopped") == []
    assert "lab:rover-sim1" in keys(dlg) and dlg.stop_sim_btn.isEnabled()

    confirm.answer = True                              # asked again, and this time yes: one stop request
    qtbot.mouseClick(dlg.stop_sim_btn, Qt.MouseButton.LeftButton)
    assert len(confirm.questions) == 2
    assert dlg.status.text() == f"Stopping rover-sim1 on the lab server ({sim.host})…"
    qtbot.waitUntil(lambda: "lab:rover-sim1" not in keys(dlg), timeout=30000)
    assert "rover-sim1" not in lab.listed()
    assert lab.log("stop 'rover-sim1' asked by") == [f"labsim: stop 'rover-sim1' asked by {nc.lab_requester()}"]


def test_the_question_counts_this_machines_windows_on_the_simulator(repos):
    sim = labsim.Simulator("rover-sim2", "rover", "Rover", "t_labsim2", ["tcp/10.0.0.5:7600", "tcp/100.64.0.5:7600"],
                           "running", "labbox", 0)

    def console(pid: int, ns: str, connect: list[str]):
        return nc.registry.ConsoleRecord(pid, 0, "rover", ns, connect, False, 0.0)

    on = [console(1, "t_labsim2", ["tcp/10.0.0.5:7600"]), console(2, "t_labsim2", ["tcp/100.64.0.5:7600"])]
    off = [console(3, "t_other", ["tcp/10.0.0.5:7600"]), console(4, "t_labsim2", ["tcp/10.0.0.6:7600"])]
    assert nc.stop_question(sim, on[:1] + off).endswith(
        "\n\n1 console window is attached to it on this machine; consoles on other machines may be too.")
    assert nc.stop_question(sim, on + off) == every_console("rover-sim2", "labbox") + (
        "2 console windows are attached to it on this machine; consoles on other machines may be too.")


def test_keys_while_the_question_is_up(qtbot, repos, cfg, lab_factory):
    """Opened from a window: Space sends STOP and answers nothing, Enter answers Cancel, Esc sends STOP and
    answers Cancel; the dialog stays open and no stop request is sent."""
    lab = lab_factory({"biped": repos["biped"]})
    lab.start_in_background("biped")
    stops: list[str] = []
    dlg = make_dialog(qtbot, repos["known"], cfg, lab.endpoint, stop=stops.append)
    dlg.confirm = dlg._confirm_stop                     # the real question, answered by keys
    qtbot.waitUntil(lambda: "lab:biped-sim1" in keys(dlg), timeout=8000)
    dlg._select("lab:biped-sim1")
    seen: list[tuple] = []

    def press(*keys_) -> None:
        box = dlg.confirm_box
        assert box is not None and box.isVisible()
        seen.append((box.text(), box.defaultButton().text(), box.escapeButton().text()))
        for k in keys_:
            qtbot.keyClick(QApplication.focusWidget() or box, k)
            if k == Qt.Key.Key_Space:
                assert dlg.confirm_box is box and box.isVisible()      # Space answered nothing

    QTimer.singleShot(300, lambda: press(Qt.Key.Key_Space, Qt.Key.Key_Return))
    dlg.stop_lab_selected()                            # returns once the question is answered
    assert stops == ["Space key (Stop simulator question)"] and dlg.confirm_box is None
    assert dlg.status.text().startswith("Not stopped: biped-sim1")

    QTimer.singleShot(300, lambda: press(Qt.Key.Key_Escape))
    dlg.stop_lab_selected()
    assert stops[1:] == ["Esc key (Stop simulator question)"]
    host = lab.listed()["biped-sim1"].host
    assert seen == [("Stop biped-sim1 on " + host + "?", "Cancel", "Cancel")] * 2
    assert dlg.isVisible() and dlg.status.text().startswith("Not stopped: biped-sim1")
    qtbot.wait(500)
    assert "biped-sim1" in lab.listed() and lab.log("stop 'biped-sim1'") == [] and lab_threads() == []


# -- starting ------------------------------------------------------------------------------------------
def test_new_simulator_is_disabled_without_a_service(qtbot, repos, cfg, monkeypatch):
    monkeypatch.setenv("ROBO_NS", f"t_{uuid.uuid4().hex[:10]}")
    dlg = make_dialog(qtbot, repos["known"], cfg, f"tcp/127.0.0.1:{free_port()}")    # nobody there
    assert keys(dlg) == ["labnew:"]
    qtbot.waitUntil(lambda: texts(dlg, 2) == ["no lab server"], timeout=int((nc.SEARCHING_S + 2) * 1000))
    assert dlg._groups[nc.LAB].text(0) == "LAB SERVER"
    assert tooltip(dlg, "labnew:") == (f"Cannot start: no lab simulator service answers in bus namespace "
                                       f"'{busmod.namespace()}' (none heard for 3 s)")
    assert not dlg.open_btn.isEnabled() and dlg.status.text().startswith("Cannot start: no lab simulator service")
    dlg.open_selected()
    assert lab_threads() == []


def test_new_simulator_is_disabled_at_max_running(qtbot, repos, cfg, lab_factory):
    lab = lab_factory({"biped": repos["biped"]}, max_running=1)
    lab.start_in_background("biped")                                  # a starting one counts
    qtbot.waitUntil(lambda: "biped-sim1" in lab.listed(), timeout=8000)
    dlg = make_dialog(qtbot, repos["known"], cfg, lab.endpoint)
    qtbot.waitUntil(lambda: keys(dlg) == ["lab:biped-sim1", "labnew:biped"], timeout=8000)
    why = "the lab server already runs 1 simulators (at most 1); stop one first"
    assert texts(dlg, 2)[1] == "lab server full"
    assert tooltip(dlg, "labnew:biped").startswith(f"Cannot start: {why}")
    assert not dlg.open_btn.isEnabled() and dlg.status.text() == f"Cannot start: {why}"
    dlg.open_selected()
    assert lab_threads() == [] and lab.log(f"asked by {nc.lab_requester()}") == []


def test_new_simulator_starts_off_the_gui_thread_then_opens(qtbot, repos, cfg, lab_factory):
    lab = lab_factory({"rover": repos["rover"]})
    spawner = Spawner()
    dlg = make_dialog(qtbot, repos["known"], cfg, lab.endpoint, spawner)
    qtbot.waitUntil(lambda: keys(dlg) == ["labnew:rover"], timeout=8000)
    host = dlg.lab_service.host
    dlg._select("labnew:rover")
    assert dlg.open_btn.isEnabled()
    t0 = time.monotonic()
    qtbot.mouseClick(dlg.open_btn, Qt.MouseButton.LeftButton)
    assert time.monotonic() - t0 < 0.5                                 # the GUI thread does not wait for it
    assert [t.name for t in lab_threads()] == ["labsim-start"]
    assert dlg.status.text().startswith(f"Starting a Rover simulator on the lab server ({host}): it builds")
    assert not dlg.open_btn.isEnabled()
    qtbot.waitUntil(lambda: len(spawner.jobs) == 1, timeout=60000)
    sim = lab.running(qtbot, "rover-sim1")
    assert sim.state == "running" and sim.requester == nc.lab_requester()
    assert sim.requester.endswith(" console") and "@" in sim.requester
    [job] = spawner.jobs
    assert job.argv[:5] == [sys.executable, "-m", "robo.console", "--robot", "rover"] and not job.launcher
    assert robo_env(job.env) == {**sim.bus_env(), "ROBO_ROBOT_PATH_ROVER": "/repos/rover"}
    assert dlg.status.text() == f"Opening the Rover simulator on {host} in a new window…"
    qtbot.waitUntil(lambda: lab_threads() == [], timeout=2000)


def test_a_refusal_is_shown_as_the_service_words_it(qtbot, repos, cfg, lab_factory, tmp_path):
    served = write_repo(tmp_path / "served", "rover-repo", "rover", "Rover")      # the lab server's copy
    lab = lab_factory({"rover": served})
    spawner = Spawner()
    dlg = make_dialog(qtbot, repos["known"], cfg, lab.endpoint, spawner)
    qtbot.waitUntil(lambda: keys(dlg) == ["labnew:rover"], timeout=8000)
    (served / "robo" / "robot.json").unlink()        # the service still lists it (it rereads every 10 s)
    dlg._select("labnew:rover")
    dlg.open_selected()
    qtbot.waitUntil(lambda: bool(lab.log("refused: ")) and not lab_threads(), timeout=10000)
    [line] = lab.log("refused: ")
    error = line.split("refused: ", 1)[1]
    assert error.startswith("the lab server cannot simulate 'rover'")
    qtbot.waitUntil(lambda: dlg.status.text() == error, timeout=2000)        # exactly as it came
    assert dlg.status.styleSheet() == f"color:{nc.theme.BAD};"
    assert dlg.open_btn.isEnabled() and spawner.jobs == []
    dlg.refresh()
    assert dlg.status.text() == error                                  # a refresh does not wipe it


# -- namespaces and closing ----------------------------------------------------------------------------
def test_a_dialog_in_another_namespace_lists_no_lab_simulators(qtbot, repos, cfg, lab_factory, monkeypatch):
    lab = lab_factory({"biped": repos["biped"]})
    lab.start_in_background("biped")
    qtbot.waitUntil(lambda: "biped-sim1" in lab.listed(), timeout=8000)
    mine = make_dialog(qtbot, repos["known"], cfg, lab.endpoint)
    qtbot.waitUntil(lambda: "lab:biped-sim1" in keys(mine), timeout=8000)

    monkeypatch.setenv("ROBO_NS", lab.ns + "_dev")                    # a development checkout's console
    other = make_dialog(qtbot, repos["known"], cfg, lab.endpoint)
    passed = make_dialog(qtbot, repos["known"], cfg, lab.endpoint, namespace=lab.ns + "_dev2")
    deadline = time.monotonic() + nc.SEARCHING_S + 1
    while time.monotonic() < deadline:
        qtbot.wait(200)
        assert keys(other) == ["labnew:"] and keys(passed) == ["labnew:"]
        assert other._groups[nc.LAB].text(0) == "LAB SERVER"
    assert texts(other, 2) == ["no lab server"] and texts(passed, 2) == ["other namespace"]
    assert "lab:biped-sim1" in keys(mine)


def test_closing_the_dialog_while_a_start_is_in_flight(qtbot, repos, cfg, lab_factory):
    lab = lab_factory({"biped": repos["biped"]})
    spawner = Spawner()
    dlg = make_dialog(qtbot, repos["known"], cfg, lab.endpoint, spawner)
    qtbot.waitUntil(lambda: keys(dlg) == ["labnew:biped"], timeout=8000)
    dlg._select("labnew:biped")
    dlg.open_selected()
    qtbot.waitUntil(lambda: "biped-sim1" in lab.listed(), timeout=8000)
    assert dlg.status.text().startswith("Starting a Biped simulator")
    dlg.reject()
    dlg.deleteLater()
    qtbot.wait(200)                                                    # the dialog is gone; the request is not
    lab.client.stop("biped-sim1")
    qtbot.waitUntil(lambda: lab_threads() == [], timeout=15000)
    qtbot.wait(300)                                                    # any queued result is delivered to nobody
    assert spawner.jobs == []


# -- the lab server's endpoint, multicast off ------------------------------------------------------------
# The service's bus has scouting off (LabServer) and so has the dialog's discovery session: the service is
# reached only through a configured endpoint, ROBO_LAB_SERVER or this machine's saved setting.
def lab_dialog(qtbot, known, cfg, spawner=None, confirm=None, env=None):
    disc = nc.Discovery(scouting=False, enabled=True)
    dlg = nc.NewConnectionDialog(None, sources=nc.Sources(disc, config_base=cfg, period_s=0.1, env=env),
                                 spawner=spawner or Spawner(), known=known, base_env=dict(BASE_ENV),
                                 config_base=cfg, this_pid=-1, confirm=confirm or Confirm())
    qtbot.addWidget(dlg)
    dlg.show()
    return dlg


def save_lab_server(cfg: Path, value: str) -> None:
    from robo.console.settings import Settings
    Settings.machine(cfg).set(nc.LAB_SERVER_KEY, value)


def ticking(qtbot):
    """A 50 ms timer on the GUI thread: its count shows the thread never stalled."""
    from PyQt6.QtCore import QTimer as _T
    count = [0]
    t = _T()
    t.timeout.connect(lambda: count.__setitem__(0, count[0] + 1))
    t.start(50)
    return t, count


def test_without_an_endpoint_the_service_is_not_found(qtbot, repos, cfg, lab_factory):
    lab = lab_factory({"rover": repos["rover"]})
    dlg = lab_dialog(qtbot, repos["known"], cfg)
    deadline = time.monotonic() + nc.SEARCHING_S + 1.5
    while time.monotonic() < deadline:
        qtbot.wait(200)
        assert keys(dlg) == ["labnew:"] and dlg._groups[nc.LAB].text(0) == "LAB SERVER"
    assert texts(dlg, 2) == ["no lab server"] and lab.client.service(0) is not None     # it runs, unreached
    assert keys(dlg, nc.ROBOTS) == [""] and texts(dlg, 0, nc.ROBOTS) == ["multicast scouting is off for discovery"]


@pytest.mark.parametrize("source", ["env", "saved"])
def test_listed_started_and_stopped_through_the_configured_endpoint(qtbot, repos, cfg, lab_factory, monkeypatch,
                                                                    source):
    lab = lab_factory({"rover": repos["rover"]})
    if source == "env":
        monkeypatch.setenv("ROBO_LAB_SERVER", lab.endpoint)
        how = "ROBO_LAB_SERVER"
    else:
        save_lab_server(cfg, lab.endpoint)
        how = "saved setting"
    spawner = Spawner()
    dlg = lab_dialog(qtbot, repos["known"], cfg, spawner)
    qtbot.waitUntil(lambda: keys(dlg) == ["labnew:rover"], timeout=8000)
    host = dlg.lab_service.host
    qtbot.waitUntil(lambda: dlg._groups[nc.LAB].text(0) == f"LAB SERVER ({host})  ·  through {lab.endpoint} ({how})",
                    timeout=3000)
    dlg._select("labnew:rover")
    dlg.open_selected()
    qtbot.waitUntil(lambda: len(spawner.jobs) == 1, timeout=60000)
    sim = lab.running(qtbot, "rover-sim1")
    assert sim.requester == nc.lab_requester()
    assert robo_env(spawner.jobs[0].env) == {**sim.bus_env(), "ROBO_ROBOT_PATH_ROVER": "/repos/rover"}
    qtbot.waitUntil(lambda: "lab:rover-sim1" in keys(dlg), timeout=5000)
    dlg._select("lab:rover-sim1")
    qtbot.mouseClick(dlg.stop_sim_btn, Qt.MouseButton.LeftButton)
    qtbot.waitUntil(lambda: "lab:rover-sim1" not in keys(dlg), timeout=30000)
    assert "rover-sim1" not in lab.listed()
    assert lab.log("stop 'rover-sim1' asked by") == [f"labsim: stop 'rover-sim1' asked by {nc.lab_requester()}"]


def test_the_environment_wins_over_the_saved_setting(qtbot, repos, cfg, lab_factory, monkeypatch):
    lab = lab_factory({"rover": repos["rover"]})
    dead = f"tcp/127.0.0.1:{free_port()}"
    save_lab_server(cfg, dead)
    monkeypatch.setenv("ROBO_LAB_SERVER", lab.endpoint)
    dlg = lab_dialog(qtbot, repos["known"], cfg)
    qtbot.waitUntil(lambda: keys(dlg) == ["labnew:rover"], timeout=8000)
    qtbot.waitUntil(lambda: dlg._groups[nc.LAB].text(0).endswith(f"through {lab.endpoint} (ROBO_LAB_SERVER)"),
                    timeout=3000)
    assert dlg.sources.discovery.lab_server.endpoints == (lab.endpoint,)
    cfg_json = dlg.sources.discovery._config()
    assert json.loads(cfg_json.get_json("connect/endpoints")) == [lab.endpoint]
    assert json.loads(cfg_json.get_json("listen/endpoints")) == []                  # still listen-free
    assert json.loads(cfg_json.get_json("scouting/multicast/enabled")) is False

    lab2 = lab_factory({"rover": repos["rover"]})                 # the saved one: answers, in another namespace
    save_lab_server(cfg, lab2.endpoint)
    qtbot.wait(1000)
    assert dlg.sources.discovery.lab_server.endpoints == (lab.endpoint,)
    # an empty ROBO_LAB_SERVER wins too: multicast only, whatever is saved
    assert nc.lab_server_setting({"ROBO_LAB_SERVER": ""}, cfg) == nc.LabServerSetting("", "ROBO_LAB_SERVER")
    assert nc.lab_server_setting({}, cfg).endpoints == (lab2.endpoint,)


def test_an_endpoint_that_does_not_answer_says_so_and_the_dialog_stays_responsive(qtbot, repos, cfg, monkeypatch):
    monkeypatch.setenv("ROBO_NS", f"t_{uuid.uuid4().hex[:10]}")
    dead = f"tcp/127.0.0.1:{free_port()}"
    monkeypatch.setenv("ROBO_LAB_SERVER", dead)
    timer, ticks = ticking(qtbot)
    t0 = time.monotonic()
    dlg = lab_dialog(qtbot, repos["known"], cfg)
    assert time.monotonic() - t0 < 1.0                               # the session opens on a thread
    assert texts(dlg, 2) == ["searching…"]
    qtbot.waitUntil(lambda: texts(dlg, 2) == [f"lab server {dead} does not answer"],
                    timeout=int((nc.SEARCHING_S + 3) * 1000))
    elapsed = time.monotonic() - t0
    assert ticks[0] > elapsed / 0.05 * 0.6                            # the GUI thread kept ticking
    assert tooltip(dlg, "labnew:") == (f"Cannot start: the lab server {dead} (ROBO_LAB_SERVER) does not answer, "
                                       f"and no lab simulator service was found (multicast scouting is off)")
    assert dlg._groups[nc.LAB].text(0) == "LAB SERVER" and not dlg.open_btn.isEnabled()
    dlg.open_selected()
    assert lab_threads() == []
    timer.stop()
    t1 = time.monotonic()
    dlg.reject()                                                      # closing does not wait for Zenoh either
    assert time.monotonic() - t1 < 0.5


def test_the_setting_changing_while_the_dialog_is_open(qtbot, repos, cfg, lab_factory):
    lab = lab_factory({"rover": repos["rover"]})
    timer, ticks = ticking(qtbot)
    dlg = lab_dialog(qtbot, repos["known"], cfg)
    first = dlg.sources.discovery
    qtbot.waitUntil(lambda: texts(dlg, 2) == ["no lab server"], timeout=int((nc.SEARCHING_S + 2) * 1000))
    t0, n0 = time.monotonic(), ticks[0]
    save_lab_server(cfg, lab.endpoint)                               # the Setup tab of any window saves it
    qtbot.waitUntil(lambda: keys(dlg) == ["labnew:rover"], timeout=8000)
    assert dlg.sources.discovery is not first and first._closed
    assert ticks[0] - n0 > (time.monotonic() - t0) / 0.05 * 0.6
    save_lab_server(cfg, "")                                          # back to multicast only
    qtbot.waitUntil(lambda: keys(dlg) == ["labnew:"], timeout=8000)
    timer.stop()


@pytest.mark.parametrize("value, why", [
    ("192.168.2.5:7449", "'192.168.2.5:7449' is not tcp/host:port"),
    ("tcp/192.168.2.5", "'tcp/192.168.2.5' is not tcp/host:port"),
    ("udp/192.168.2.5:7449", "'udp/192.168.2.5:7449' is not tcp/host:port"),
    ("tcp/192.168.2.5:74490", "'tcp/192.168.2.5:74490': '74490' is not a port (1-65535)"),
    ("tcp/192.168.2.5:7449,", "an empty item between commas"),
    ("tcp/lab server:7449", "'tcp/lab server:7449': no spaces: a hostname, an IP address, host:port or tcp/host:port"),
    ("tcp/300.1.1.1:7449", "'tcp/300.1.1.1:7449': '300.1.1.1' is not an IPv4 address"),
])
def test_lab_server_values_that_are_not_valid(value, why):
    with pytest.raises(ValueError) as err:
        nc.parse_lab_server(value)
    assert str(err.value) == why


def test_lab_server_values_that_are_valid():
    assert nc.parse_lab_server("") == [] and nc.parse_lab_server("  ") == []
    assert nc.parse_lab_server(" tcp/192.168.2.5:7449 , tcp/lab.tail1234.ts.net:7449,tcp/[fd7a::4]:7449") == [
        "tcp/192.168.2.5:7449", "tcp/lab.tail1234.ts.net:7449", "tcp/[fd7a::4]:7449"]
    assert nc.parse_lab_server("tcp/10.0.0.1:7449,tcp/10.0.0.1:7449") == ["tcp/10.0.0.1:7449"]
    assert "tcp/127.0.0.1:7449" in nc._link_addresses("tcp/localhost:7449")


@pytest.mark.parametrize("source", ["env", "saved"])
def test_a_malformed_value_is_shown_and_not_given_to_zenoh(qtbot, repos, cfg, monkeypatch, source):
    monkeypatch.setenv("ROBO_NS", f"t_{uuid.uuid4().hex[:10]}")
    bad = "192.168.2.5:7449"
    if source == "env":
        monkeypatch.setenv("ROBO_LAB_SERVER", bad)
        why = ("ROBO_LAB_SERVER is not valid: '192.168.2.5:7449' is not tcp/host:port. Give tcp/host:port, "
               "comma-separated (tcp/192.168.2.5:7449,tcp/192.168.2.5:7450).")
    else:
        (cfg / "console.json").write_text(json.dumps({"lab_server": bad}))      # edited by hand
        why = ("The saved Lab server setting is not valid: '192.168.2.5:7449' is not tcp/host:port. Give "
               "tcp/host:port, comma-separated (tcp/192.168.2.5:7449,tcp/192.168.2.5:7450).")
    dlg = lab_dialog(qtbot, repos["known"], cfg)
    assert keys(dlg) == [nc.LAB_SETTING, "labnew:"]
    assert texts(dlg) == ["Lab server setting not valid", "+ New simulator on the lab server"]
    assert texts(dlg, 1)[0] == bad and texts(dlg, 2)[0] == "not valid"
    assert tooltip(dlg, nc.LAB_SETTING).startswith(why + "\n")
    assert dlg.status.text() == why and not dlg.open_btn.isEnabled()
    disc = dlg.sources.discovery
    assert disc.lab_server.error == why and disc.lab_server.endpoints == ()
    assert json.loads(disc._config().get_json("connect/endpoints")) == []    # nothing of it reaches Zenoh
    qtbot.waitUntil(lambda: texts(dlg, 2)[1] == "no lab server", timeout=int((nc.SEARCHING_S + 2) * 1000))

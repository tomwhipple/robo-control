"""New Connection: what the dialog lists, how each entry opens (argv and environment), and the window it was
opened from, on the wire, while it is open (robo/console/new_connection.py)."""
import json
import os
import socket
import sys
import time
import uuid

import pytest
from PyQt6.QtCore import Qt

import robo_v1_pb2 as pb
from robo import bus as busmod
from robo import launch, registry
from robo.console import cameras
from robo.console import new_connection as nc
from robo.console.settings import Settings
from robo.console.usb_scan import UsbScanner
from robo.console.window import ConsoleWindow
from robo.robots import known_robots
from robo.testing import mjpeg_source
from robo.testing.fake_pad import FakePad, FakePadBackend
from robo.testing.patience import HARD_WAIT_MS
from robo.testing.wire import Wire, free_port

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytestmark = pytest.mark.timeout(90)
K = Qt.Key
CTRL = Qt.KeyboardModifier.ControlModifier     # the Command key on macOS
PYTHONPATH = os.pathsep.join([str(launch.CHECKOUT), str(launch.CHECKOUT / "build" / "gen" / "py")])


# -- fakes ---------------------------------------------------------------------------------------------
class FakeDiscovery:
    def __init__(self) -> None:
        self.found: list[nc.Discovered] = []
        self.error, self.searching, self.started, self.closed = "", False, False, False

    def start(self):
        self.started = True
        return self

    def robots(self):
        return list(self.found)

    def close(self) -> None:
        self.closed = True


class FakeChild:
    def __init__(self, pid: int | None = None, code: int | None = None, out: str = "") -> None:
        self.pid = pid if pid is not None else 4_000_000 + len(str(uuid.uuid4()))
        self.code, self.out = code, out

    def poll(self):
        return self.code

    def output(self) -> str:
        return self.out


class Spawner:
    """Records what would be started; every child is `make()`."""

    def __init__(self, make=lambda: FakeChild()) -> None:
        self.jobs: list[nc.Launch] = []
        self.make = make

    def __call__(self, job: nc.Launch):
        self.jobs.append(job)
        return self.make()


@pytest.fixture
def cfg(tmp_path):
    d = tmp_path / "cfg"
    d.mkdir()
    return d


@pytest.fixture
def robots(tmp_path):
    """robots.json with a robot that has a simulator, one that has none, and one whose repo has no
    description."""
    base = tmp_path / "repos"

    def repo(name: str, desc: dict | None) -> None:
        (base / name / "robo").mkdir(parents=True)
        if desc is not None:
            (base / name / "robo" / "robot.json").write_text(json.dumps(desc))

    repo("rover-repo", {"id": "rover", "name": "Rover", "kind": "diff_drive",
                        "launch": {"sim": [{"name": "twin", "cmd": ["true"]}], "real": []}})
    repo("biped-repo", {"id": "biped", "name": "Biped", "kind": "biped", "launch": {"real": []}})
    repo("ghost-repo", None)
    f = tmp_path / "robots.json"
    f.write_text(json.dumps({"rover": "rover-repo", "biped": "biped-repo", "ghost": "ghost-repo"}))
    return known_robots(f, env={}, repos_base=base)


@pytest.fixture
def listener():
    s = socket.socket()
    s.bind(("127.0.0.1", free_port()))
    s.listen()
    yield f"tcp/127.0.0.1:{s.getsockname()[1]}", s
    s.close()


NS = "t_newconn"
BASE_ENV = {"PATH": "/usr/bin:/bin", "HOME": "/home/op", "QT_QPA_PLATFORM": "offscreen",
            "ROBO_NS": "t_window_ns", "ROBO_ZENOH_CONNECT": "tcp/10.9.9.9:7447", "ROBO_ZENOH_LISTEN": "tcp/127.0.0.1:0",
            "ROBO_ZENOH_SCOUTING": "0", "ROBO_ZENOH_MODE": "client", "ROBO_ROBOT_PATH_ROVER": "/repos/rover"}


def make_dialog(qtbot, robots, cfg, *, discovery=None, spawner=None, stop=None, namespace=NS, base_env=None):
    dlg = nc.NewConnectionDialog(None, sources=nc.Sources(discovery or FakeDiscovery(), config_base=cfg,
                                                          period_s=0.1),
                                 spawner=spawner or Spawner(), known=robots, namespace=namespace, stop=stop,
                                 robot_name="Rover", base_env=dict(BASE_ENV if base_env is None else base_env),
                                 config_base=cfg, this_pid=-1)
    qtbot.addWidget(dlg)
    dlg.show()
    return dlg


def keys(dlg, group: str) -> list[str]:
    g = dlg._groups[group]
    return [g.child(i).data(0, Qt.ItemDataRole.UserRole) or "" for i in range(g.childCount())]


def texts(dlg, group: str, col: int = 0) -> list[str]:
    g = dlg._groups[group]
    return [g.child(i).text(col) for i in range(g.childCount())]


def robo_env(env: dict) -> dict:
    return {k: v for k, v in env.items() if k.startswith("ROBO_")}


def sim_record(robots, endpoint: str, ns: str = NS, pid: int | None = None) -> registry.SimRecord:
    return registry.SimRecord("rover", "Rover", ns, endpoint, pid or os.getpid(), "/tmp/run",
                              time.time(), str(robots[0].description))


# -- what is listed ------------------------------------------------------------------------------------
def test_lists_every_group(qtbot, robots, cfg, listener):
    endpoint, _ = listener
    disc = FakeDiscovery()
    disc.found = [nc.Discovered(NS, "rover", "diff_drive", "robot-a", ["tcp/192.168.2.31:7447"], False)]
    registry.write(registry.SIMS, sim_record(robots, endpoint), cfg)
    nc.remember_host("rover.local", "rover", cfg)
    dlg = make_dialog(qtbot, robots, cfg, discovery=disc)
    qtbot.waitUntil(lambda: keys(dlg, nc.SIMS) == [f"sim:{os.getpid()}"], timeout=3000)
    assert disc.started
    assert keys(dlg, nc.ROBOTS) == [f"robot:{NS}/rover@robot-a"]
    assert texts(dlg, nc.ROBOTS, 1) == ["robot-a · 192.168.2.31:7447"]
    assert texts(dlg, nc.NEW_SIM) == ["+ New simulator: Rover"]       # not the biped (no launch.sim), not ghost
    assert texts(dlg, nc.OTHER) == ["rover.local", "Other host…"]
    assert dlg._groups[nc.ROBOTS].text(0) == "ROBOTS ON THE NETWORK"
    dlg.reject()
    assert disc.closed                                                 # the discovery session goes with the dialog


def test_entries_appear_and_disappear_live(qtbot, robots, cfg, listener):
    endpoint, sock = listener
    disc = FakeDiscovery()
    dlg = make_dialog(qtbot, robots, cfg, discovery=disc)
    # The first look has to finish before there is anything to see (it says "searching..." until then); how soon
    # it does depends on the machine, so the test waits for the state, not for a moment (robo-control#155).
    qtbot.waitUntil(lambda: texts(dlg, nc.ROBOTS) == ["none found on the local network (multicast)"]
                    and texts(dlg, nc.SIMS) == ["none running on this machine"], timeout=HARD_WAIT_MS)
    disc.found = [nc.Discovered(NS, "rover", "diff_drive", "robot-a", [], True)]
    path = registry.write(registry.SIMS, sim_record(robots, endpoint), cfg)
    qtbot.waitUntil(lambda: keys(dlg, nc.ROBOTS) == [f"robot:{NS}/rover@robot-a"]
                    and keys(dlg, nc.SIMS) == [f"sim:{os.getpid()}"], timeout=HARD_WAIT_MS)
    assert texts(dlg, nc.ROBOTS, 2) == ["simulated"]
    disc.found = []
    sock.close()                                                       # the simulator's endpoint goes away
    qtbot.waitUntil(lambda: texts(dlg, nc.ROBOTS) == ["none found on the local network (multicast)"]
                    and texts(dlg, nc.SIMS) == ["none running on this machine"], timeout=HARD_WAIT_MS)
    assert not path.exists()                                           # a stale record is deleted


def test_not_attachable_entries_say_why(qtbot, robots, cfg, listener):
    endpoint, _ = listener
    disc = FakeDiscovery()
    disc.found = [nc.Discovered("t_other_ns", "rover", "diff_drive", "robot-b", [], False),
                  nc.Discovered(NS, "ghost", "", "robot-c", [], False),
                  nc.Discovered(NS, "drone", "", "robot-d", [], False)]
    registry.write(registry.SIMS, sim_record(robots, endpoint, ns="t_other_ns"), cfg)
    spawner = Spawner()
    dlg = make_dialog(qtbot, robots, cfg, discovery=disc, spawner=spawner)
    qtbot.waitUntil(lambda: len(keys(dlg, nc.SIMS)) == 1 and keys(dlg, nc.SIMS)[0].startswith("sim:"), timeout=3000)
    status = dict(zip(keys(dlg, nc.ROBOTS), texts(dlg, nc.ROBOTS, 2)))
    assert status == {f"robot:{NS}/drone@robot-d": "no description", f"robot:{NS}/ghost@robot-c": "no description",
                      "robot:t_other_ns/rover@robot-b": "other namespace: t_other_ns"}
    assert texts(dlg, nc.SIMS, 2) == ["other namespace: t_other_ns"]
    for key, why in ((f"robot:{NS}/drone@robot-d", "'drone' is not in robots.json"),
                     (f"robot:{NS}/ghost@robot-c", "no description at"),
                     ("robot:t_other_ns/rover@robot-b", f"this console works in '{NS}'"),
                     (keys(dlg, nc.SIMS)[0], "namespace 't_other_ns'")):
        assert dlg._select(key)
        assert not dlg.open_btn.isEnabled()
        assert dlg.status.text().startswith("Not attachable:") and why in dlg.status.text(), dlg.status.text()
        dlg.open_selected()
    assert spawner.jobs == []


def test_open_in_another_window_is_marked(qtbot, robots, cfg, listener):
    endpoint, _ = listener
    disc = FakeDiscovery()
    disc.found = [nc.Discovered(NS, "rover", "diff_drive", "robot-a", ["tcp/192.168.2.31:7447"], False)]
    registry.write(registry.SIMS, sim_record(robots, endpoint), cfg)
    registry.write(registry.CONSOLES, registry.ConsoleRecord(os.getpid(), 1, "rover", NS, [endpoint], False,
                                                             time.time()), cfg)
    me = os.getppid()     # alive: stands for a second console, attached by multicast to robot-a
    registry.write(registry.CONSOLES, registry.ConsoleRecord(me, 1, "rover", NS, [], True, time.time(),
                                                             hostname="robot-a"), cfg)
    dlg = make_dialog(qtbot, robots, cfg, discovery=disc)
    qtbot.waitUntil(lambda: "open in another window" in "".join(texts(dlg, nc.SIMS, 2)), timeout=3000)
    assert texts(dlg, nc.ROBOTS, 2) == ["open in another window"]
    dlg._select(keys(dlg, nc.SIMS)[0])
    assert dlg.open_btn.isEnabled()                                  # a second, observing window is allowed


# -- how each entry opens ------------------------------------------------------------------------------
@pytest.mark.parametrize("kind", ["robot", "sim", "new_sim", "other", "recent"])
def test_open_builds_the_command_and_environment(qtbot, robots, cfg, listener, kind):
    endpoint, _ = listener
    disc = FakeDiscovery()
    disc.found = [nc.Discovered(NS, "rover", "diff_drive", "robot-a", ["tcp/192.168.2.31:7447"], False)]
    registry.write(registry.SIMS, sim_record(robots, endpoint, ns="t_sim_ns"), cfg)
    nc.remember_host("10.0.0.7:7500", "rover", cfg)
    spawner = Spawner()
    dlg = make_dialog(qtbot, robots, cfg, discovery=disc, spawner=spawner,
                      namespace="t_sim_ns" if kind == "sim" else NS)
    qtbot.waitUntil(lambda: keys(dlg, nc.SIMS)[0].startswith("sim:"), timeout=3000)
    desc = str(robots[0].description)
    console = [sys.executable, "-m", "robo.console", "--robot", "rover", "--description", desc]
    passthrough = {"ROBO_ROBOT_PATH_ROVER": "/repos/rover"}
    if kind == "robot":
        dlg._select(f"robot:{NS}/rover@robot-a")
        want = (console, {"ROBO_NS": NS, "ROBO_ZENOH_SCOUTING": "1"})
    elif kind == "sim":
        dlg._select(f"sim:{os.getpid()}")
        want = (console, {"ROBO_NS": "t_sim_ns", "ROBO_ZENOH_SCOUTING": "0", "ROBO_ZENOH_CONNECT": endpoint,
                          "ROBO_ZENOH_LISTEN": "tcp/127.0.0.1:0"})
    elif kind == "new_sim":
        dlg._select("new:rover")
        want = ([sys.executable, "-m", "robo.launch", "--robot", "rover", "--sim"], {"ROBO_NS": NS})
    elif kind == "other":
        dlg.host.setFocus()
        qtbot.keyClicks(dlg.host, "rover.local:9000")
        assert dlg.selected().key == nc.OTHER_KEY                    # typing selects "Other host…"
        want = (console, {"ROBO_NS": NS, "ROBO_ZENOH_SCOUTING": "0", "ROBO_ZENOH_CONNECT": "tcp/rover.local:9000"})
    else:
        dlg._select("recent:10.0.0.7:7500|rover")
        assert dlg.host.text() == "10.0.0.7:7500"
        want = (console, {"ROBO_NS": NS, "ROBO_ZENOH_SCOUTING": "0", "ROBO_ZENOH_CONNECT": "tcp/10.0.0.7:7500"})
    assert dlg.open_btn.isEnabled() and dlg.open_btn.isDefault()
    qtbot.mouseClick(dlg.open_btn, Qt.MouseButton.LeftButton)
    assert len(spawner.jobs) == 1
    job = spawner.jobs[0]
    assert job.argv == want[0]
    assert robo_env(job.env) == dict(want[1], **passthrough)
    assert job.env["PYTHONPATH"] == PYTHONPATH and job.cwd == launch.CHECKOUT
    assert job.env["PATH"] == BASE_ENV["PATH"] and job.env["QT_QPA_PLATFORM"] == "offscreen"
    assert job.launcher == (kind == "new_sim")
    assert not dlg.open_btn.isEnabled() and dlg.isVisible()          # waiting for the new window
    if kind == "other":
        assert nc.recent_hosts(cfg)[0] == {"host": "rover.local:9000", "robot": "rover"}


@pytest.mark.parametrize("text,message", [
    ("", "Type a hostname"), ("rover pi", "no spaces"), ("fd00::1", "brackets"), ("rover.local:99999", "not a port"),
    ("http://rover", "unknown protocol"), ("a_b", "not a hostname")])
def test_hand_typed_hosts_are_validated(qtbot, robots, cfg, text, message):
    spawner = Spawner()
    dlg = make_dialog(qtbot, robots, cfg, spawner=spawner)
    dlg._select(nc.OTHER_KEY)
    dlg.host.setText(text)
    dlg._update_buttons()
    assert not dlg.open_btn.isEnabled()
    dlg.open_selected()
    assert message in dlg.status.text() and spawner.jobs == []
    dlg.host.setText("rover.local")
    dlg._update_buttons()
    assert dlg.open_btn.isEnabled() and dlg.status.text() == ""


def test_double_click_and_enter_open(qtbot, robots, cfg):
    spawner = Spawner(lambda: FakeChild(code=1, out="no"))            # fails at once: Open is back
    dlg = make_dialog(qtbot, robots, cfg, spawner=spawner)
    dlg._select("new:rover")
    item = dlg.tree.currentItem()
    rect = dlg.tree.visualItemRect(item)
    qtbot.mouseClick(dlg.tree.viewport(), Qt.MouseButton.LeftButton, pos=rect.center())   # Qt 6's DClick alone
    qtbot.mouseDClick(dlg.tree.viewport(), Qt.MouseButton.LeftButton, pos=rect.center())  # has no press
    qtbot.waitUntil(lambda: len(spawner.jobs) == 1, timeout=2000)
    qtbot.waitUntil(dlg.open_btn.isEnabled, timeout=2000)
    dlg.tree.setFocus()
    qtbot.keyClick(dlg.tree, K.Key_Return)
    qtbot.waitUntil(lambda: len(spawner.jobs) == 2, timeout=2000)


def test_the_new_window_coming_up_closes_the_dialog(qtbot, robots, cfg, listener):
    child = FakeChild(pid=os.getpid())
    dlg = make_dialog(qtbot, robots, cfg, spawner=Spawner(lambda: child))
    dlg._select("new:rover")
    opened = []
    dlg.opened.connect(opened.append)
    dlg.open_selected()
    assert dlg.status.text().startswith("Starting a new Rover simulator")
    registry.write(registry.SIMS, sim_record(robots, listener[0], pid=child.pid), cfg)
    qtbot.waitUntil(lambda: "the stack is running" in dlg.status.text(), timeout=2000)
    # the launcher's console registers: its parent is the launcher
    registry.write(registry.CONSOLES, registry.ConsoleRecord(os.getppid(), child.pid, "rover", NS, [], False,
                                                             time.time()), cfg)
    qtbot.waitUntil(lambda: not dlg.isVisible(), timeout=2000)
    assert dlg.result() == dlg.DialogCode.Accepted and opened and opened[0].state == nc.OPEN


def test_a_failed_start_says_why_and_the_dialog_stays(qtbot, robots, cfg):
    spawner = Spawner(lambda: FakeChild(code=1, out="building…\nlaunch failed: adapter exited with code 1:\nno port"))
    dlg = make_dialog(qtbot, robots, cfg, spawner=spawner)
    dlg._select("new:rover")
    dlg.open_selected()
    qtbot.waitUntil(lambda: dlg.status.text().startswith("Could not open a new Rover simulator"), timeout=2000)
    assert "adapter exited with code 1" in dlg.status.text() and dlg.isVisible() and dlg.open_btn.isEnabled()


def test_spawn_starts_a_detached_child_and_keeps_its_output(tmp_path):
    job = nc.Launch([sys.executable, "-c", "import os, sys; print('sid', os.getsid(0) == os.getpid()); sys.exit(3)"],
                    dict(os.environ), tmp_path, False, "a test")
    child = nc.spawn(job)
    deadline = time.monotonic() + 10
    while child.poll() is None and time.monotonic() < deadline:
        time.sleep(0.05)
    assert child.poll() == 3 and child.output() == "sid True"        # its own session


# -- discovery -----------------------------------------------------------------------------------------
def test_discovery_lists_a_robot_from_its_info_and_never_publishes(monkeypatch):
    wire = Wire(monkeypatch, hostname="robot-a").start()
    monitor = wire.bus()
    heard: list[str] = []
    monitor.subscribe(f"{wire.ns}/**", lambda k, m: heard.append(k))
    t = [1000.0]
    disc = nc.Discovery(connect=[wire.endpoint], scouting=False, enabled=True, clock=lambda: t[0])
    try:
        disc.start()
        deadline = time.monotonic() + 15
        while not disc.robots() and time.monotonic() < deadline:
            time.sleep(0.05)
        [d] = disc.robots()
        assert (d.namespace, d.robot_id, d.kind, d.hostname, d.simulated) == (wire.ns, "rover", "diff_drive",
                                                                              "robot-a", True)
        assert wire.endpoint in d.endpoints
        time.sleep(1.0)
        assert wire.adapter.received == []                             # no command of any kind
        topics = {tp for k in heard if not busmod.host_of_clock_topic(tp := busmod.topic_of(k)[1])}
        assert topics <= {"info", "state", "event", "control/state"}, topics   # only the adapter's own
    finally:
        disc.close()
        wire.close()
    t[0] += nc.INFO_STALE_S + 1
    assert disc.robots() == []                                         # not heard from: gone


def test_discovery_off_says_so():
    disc = nc.Discovery(enabled=False).start()
    assert disc.robots() == [] and "ROBO_DISCOVERY=0" in disc.error and not disc.searching
    disc.close()


# -- the window it was opened from, on the wire --------------------------------------------------------
@pytest.fixture
def wire(monkeypatch):
    w = Wire(monkeypatch, hostname="robot-a").start()
    yield w
    w.close()


@pytest.fixture
def console(qtbot, wire, robots, cfg):
    pads = FakePadBackend()
    spawner = Spawner()

    def factory(win):
        return nc.NewConnectionDialog(win, sources=nc.Sources(FakeDiscovery(), config_base=cfg), spawner=spawner,
                                      known=robots, stop=win.stop, robot_name=win.d.name, config_base=cfg)

    win = ConsoleWindow(wire.description, wire.bus(), label="test console", pad_backend=pads,
                        settings=Settings("rover", cfg), usb_scanner=UsbScanner(enabled=False),
                        new_connection=factory)
    win.pads, win.spawner = pads, spawner
    win.show()
    win.activateWindow()
    qtbot.waitUntil(win.isActiveWindow, timeout=3000)
    qtbot.waitUntil(lambda: win.controller.control_state is not None and win._state is not None, timeout=8000)
    yield win
    win.shutdown()
    win.deleteLater()


def from_me(wire, win, topic: str, since: float = 0.0) -> list:
    cid = win.controller.id
    return [r for r in wire.adapter.received if r.topic == topic and r.t >= since
            and getattr(r.msg, "controller_id", getattr(r.msg, "sender_id", None)) == cid]


def last_linear(wire, win) -> float | None:
    rs = from_me(wire, win, "cmd/intent")
    return rs[-1].msg.channels["linear"] if rs else None


def dialog_open(win) -> bool:
    return win.new_connection_dialog is not None and win.new_connection_dialog.isVisible()


def test_cmd_n_opens_the_dialog_from_every_tab(qtbot, wire, console):
    for i in range(console.tabs.count()):
        console.tabs.setCurrentIndex(i)
        console.activateWindow()
        qtbot.waitUntil(console.isActiveWindow, timeout=3000)
        qtbot.keyClick(console, K.Key_N, CTRL)
        qtbot.waitUntil(lambda: dialog_open(console), timeout=2000)
        console.new_connection_dialog.reject()
        qtbot.waitUntil(lambda: console.new_connection_dialog is None, timeout=2000)
    # also while typing in a text field (the Events tab's note line), as everywhere on the platform
    console.tabs.setCurrentWidget(console.events_tab)
    console.activateWindow()
    qtbot.waitUntil(console.isActiveWindow, timeout=3000)
    field = console.events_tab.note
    field.setFocus()
    qtbot.waitUntil(field.hasFocus, timeout=1000)
    qtbot.keyClick(field, K.Key_N, CTRL)
    qtbot.waitUntil(lambda: dialog_open(console), timeout=2000)
    assert field.text() == ""                                          # not typed as text, not a driving key
    assert from_me(wire, console, "cmd/stop") == [] and from_me(wire, console, "control/request") == []


def test_the_setup_button_and_the_menu_open_the_same_dialog(qtbot, console):
    console.tabs.setCurrentWidget(console.setup_tab)
    qtbot.mouseClick(console.setup_tab.connection.new_btn, Qt.MouseButton.LeftButton)
    qtbot.waitUntil(lambda: dialog_open(console), timeout=2000)
    first = console.new_connection_dialog
    console.new_connection_action.trigger()                            # one dialog per window: raised again
    assert console.new_connection_dialog is first
    assert [a.text() for a in console.menuBar().actions()] == ["&File", "&Edit"]
    assert [a.text() for a in console.menuBar().actions()[0].menu().actions() if a.text()] == [
        "New Connection…", "Lab Cameras", "Close Window"]


def cameras_open(win) -> bool:
    return win.lab_cameras_window is not None and win.lab_cameras_window.isVisible()


def test_cmd_l_opens_the_lab_cameras_window_and_sends_nothing(qtbot, wire, console, tmp_path, monkeypatch):
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path / "settings"))
    src = mjpeg_source.MjpegSource(mjpeg_source.test_pattern("bench")).start()
    try:
        cameras.save_cameras({"bench": src.url})
        console.tabs.setCurrentWidget(console.events_tab)
        console.events_tab.note.setFocus()                             # from a text field too
        qtbot.waitUntil(console.events_tab.note.hasFocus, timeout=1000)
        qtbot.keyClick(console.events_tab.note, K.Key_L, CTRL)
        qtbot.waitUntil(lambda: cameras_open(console), timeout=2000)
        first = console.lab_cameras_window
        assert list(first.views) == ["bench"] and console.events_tab.note.text() == ""
        qtbot.waitUntil(lambda: first.views["bench"].image is not None, timeout=10000)
        console.lab_cameras_action.trigger()                           # one window per console: raised again
        assert console.lab_cameras_window is first
        first.close()                                                  # closed: gone, and opens afresh
        qtbot.waitUntil(lambda: console.lab_cameras_window is None, timeout=2000)
        console.lab_cameras_action.trigger()
        qtbot.waitUntil(lambda: cameras_open(console), timeout=2000)
        assert console.lab_cameras_window is not first
        assert from_me(wire, console, "cmd/stop") == [] and from_me(wire, console, "control/request") == []
        second = console.lab_cameras_window
        console.close()                                                # the console takes its cameras with it
        qtbot.waitUntil(lambda: not second.isVisible(), timeout=2000)
    finally:
        src.close()


def intents_gap(rs) -> float:
    ts = [r.t for r in rs]
    return max((b - a for a, b in zip(ts, ts[1:])), default=0.0)


def test_opening_the_dialog_while_driving_sends_no_stop_or_release_and_intents_keep_their_cadence(
        qtbot, wire, console):
    pad = console.pads.plug(FakePad("p1", "Test Pad"))
    assert console.binding.bind(console.binding.pads()[0]) is None
    console.take_control()
    qtbot.waitUntil(lambda: console.controller.holds_control, timeout=3000)
    qtbot.wait(120)
    pad.move("lefty", -1.0)                                            # the stick drives
    qtbot.waitUntil(lambda: (last_linear(wire, console) or 0) > 0, timeout=3000)
    t0 = time.monotonic()
    n_requests = len(from_me(wire, console, "control/request"))
    qtbot.keyClick(console, K.Key_N, CTRL)
    qtbot.waitUntil(lambda: dialog_open(console), timeout=2000)
    qtbot.wait(1500)
    during = from_me(wire, console, "cmd/intent", t0)
    assert len(during) >= 24, len(during)                              # ~20 Hz over 1.5 s
    assert intents_gap(during) < 0.25, intents_gap(during)
    assert during[-1].msg.channels["linear"] > 0                       # the pad keeps driving, as when unfocused
    assert from_me(wire, console, "cmd/stop", t0) == []
    assert len(from_me(wire, console, "control/request")) == n_requests
    assert wire.adapter.holder_id == console.controller.id and not wire.adapter.stopped

    t1 = time.monotonic()
    qtbot.mouseClick(console.new_connection_dialog.cancel_btn, Qt.MouseButton.LeftButton)   # closing: nothing
    qtbot.waitUntil(lambda: console.new_connection_dialog is None, timeout=2000)
    qtbot.wait(500)
    assert from_me(wire, console, "cmd/stop", t1) == [] and len(from_me(wire, console, "control/request")) == n_requests
    assert len(from_me(wire, console, "cmd/intent", t1)) >= 7 and console.controller.holds_control


def test_a_held_key_is_released_when_the_dialog_takes_focus(qtbot, wire, console):
    console.take_control()
    qtbot.waitUntil(lambda: console.controller.holds_control, timeout=3000)
    qtbot.waitUntil(lambda: console.controller.armed, timeout=3000)
    qtbot.keyPress(console, K.Key_W)
    qtbot.waitUntil(lambda: (last_linear(wire, console) or 0) > 0, timeout=3000)
    t0 = time.monotonic()
    qtbot.keyClick(console, K.Key_N, CTRL)
    qtbot.waitUntil(lambda: dialog_open(console), timeout=2000)
    qtbot.waitUntil(lambda: not console.isActiveWindow(), timeout=2000)
    qtbot.waitUntil(lambda: last_linear(wire, console) == 0, timeout=2000)
    qtbot.wait(300)
    assert from_me(wire, console, "cmd/stop", t0) == [] and from_me(wire, console, "control/request", t0) == []
    assert intents_gap(from_me(wire, console, "cmd/intent", t0)) < 0.25


def test_stop_works_while_the_dialog_is_open(qtbot, wire, console):
    console.take_control()
    qtbot.waitUntil(lambda: console.controller.holds_control, timeout=3000)
    console.open_new_connection()
    dlg = console.new_connection_dialog
    qtbot.waitUntil(dlg.isVisible, timeout=2000)

    def stops_since(t):
        return len(from_me(wire, console, "cmd/stop", t))

    # the window's STOP button
    t = time.monotonic()
    qtbot.mouseClick(console.bar.stop, Qt.MouseButton.LeftButton)
    qtbot.waitUntil(lambda: stops_since(t) == 3, timeout=2000)
    assert dialog_open(console)
    # Space in the dialog, outside a text field
    t = time.monotonic()
    dlg.tree.setFocus()
    qtbot.keyClick(dlg.tree, K.Key_Space)
    qtbot.waitUntil(lambda: stops_since(t) == 3, timeout=2000)
    assert dialog_open(console)
    # Space while typing a host is a space
    t = time.monotonic()
    dlg.host.setFocus()
    qtbot.keyClick(dlg.host, K.Key_Space)
    qtbot.wait(300)
    assert stops_since(t) == 0
    # the window's own keys, with the dialog still open
    console.activateWindow()
    qtbot.waitUntil(console.isActiveWindow, timeout=2000)
    t = time.monotonic()
    qtbot.keyClick(console, K.Key_Space)
    qtbot.waitUntil(lambda: stops_since(t) == 3, timeout=2000)
    assert dialog_open(console)
    # Esc in the dialog: STOP, and the dialog closes
    dlg.activateWindow()
    t = time.monotonic()
    qtbot.keyClick(dlg.tree, K.Key_Escape)
    qtbot.waitUntil(lambda: stops_since(t) == 3, timeout=2000)
    qtbot.waitUntil(lambda: console.new_connection_dialog is None, timeout=2000)
    assert wire.adapter.stopped and console.controller.wants_control   # stopped, not released
    assert [r.msg.action for r in from_me(wire, console, "control/request")] == [pb.ControlRequest.ACTION_TAKE]


def test_opening_another_window_leaves_this_one_alone(qtbot, wire, console, robots, cfg):
    console.take_control()
    qtbot.waitUntil(lambda: console.controller.holds_control, timeout=3000)
    console.open_new_connection()
    dlg = console.new_connection_dialog
    dlg._select("new:rover")
    t0 = time.monotonic()
    dlg.open_selected()
    assert len(console.spawner.jobs) == 1
    dlg.reject()                                                       # still starting: the window shows it
    qtbot.waitUntil(lambda: console.open_notice.isVisible(), timeout=2000)
    assert console.open_notice.label.text().startswith("Starting a new Rover simulator")
    qtbot.wait(500)
    assert from_me(wire, console, "cmd/stop", t0) == [] and from_me(wire, console, "control/request", t0) == []
    assert console.controller.holds_control and wire.adapter.holder_id == console.controller.id


def test_a_start_that_fails_after_the_dialog_closed_shows_in_the_window(qtbot, wire, console):
    child = FakeChild()
    console.spawner.make = lambda: child
    console.open_new_connection()
    dlg = console.new_connection_dialog
    dlg._select("new:rover")
    dlg.open_selected()
    dlg.reject()
    child.code, child.out = 2, "`make robo-control` failed in /repos/rover"
    qtbot.waitUntil(lambda: console.open_failed_notice.isVisible(), timeout=2000)
    assert "make robo-control` failed" in console.open_failed_notice.label.text()
    assert not console.open_notice.isVisible()

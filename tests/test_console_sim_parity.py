"""A simulated robot's console says what it waits for (robo-control#153): the Map tab is there from the start for a robot
with a mapper and says "no mapper heard" or "mapper up, no map yet"; an empty camera pane says why."""
from __future__ import annotations

from pathlib import Path

import pytest

import robo_v1_pb2 as pb
from robo import bus as busmod
from robo import labsim, registry
from robo.console import camera_why
from robo.console.camera import CameraView
from robo.console.new_connection import lab_launch, sim_launch
from robo.console.settings import Settings
from robo.console.tabs.map import MapTab
from robo.console.usb_scan import UsbScanner
from robo.console.window import ConsoleWindow
from robo.robots import KnownRobot
from robo.testing.fake_pad import FakePadBackend
from robo.testing.wire import Wire
from tests.test_schematic import description


# -- which robots have a mapper ---------------------------------------------------------------------------------------

def test_a_diff_drive_robot_has_a_mapper_unless_its_description_says_otherwise():
    d = description()
    assert d.kind == "diff_drive" and d.has_mapper
    d.raw["mapper"] = False
    assert not d.has_mapper


def test_a_robot_of_another_kind_has_a_mapper_only_when_its_description_says_so():
    d = description()
    d.kind = "biped"
    assert not d.has_mapper
    d.raw["mapper"] = True
    assert d.has_mapper


# -- the words -----------------------------------------------------------------------------------------------------

def test_the_words_for_a_camera_without_a_picture():
    why = camera_why.why_no_picture
    assert why("no signal (connection refused), retrying", heard=False, simulated=True, no_render=False) == "the robot is not heard"
    assert "without rendering" in why("no signal (connection refused), retrying", heard=True, simulated=True, no_render=True)
    assert "without rendering" in why("connecting", heard=True, simulated=True, no_render=True)
    assert "simulator's camera stream does not answer" in why("no signal (URLError), retrying", heard=True, simulated=True,
                                                               no_render=False)
    assert "camera service on mira does not answer" in why("no signal (URLError), retrying", heard=True, simulated=False,
                                                            no_render=False, host="mira")
    assert why("connecting", heard=True, simulated=False, no_render=False) == ""
    assert "waiting for the first picture" in why("live", heard=True, simulated=False, no_render=False)
    assert "no cameras" in camera_why.why_no_cameras(heard=True, simulated=False, no_render=False)
    assert "without rendering" in camera_why.why_no_cameras(heard=True, simulated=True, no_render=True)


def test_the_environment_says_the_simulator_does_not_render():
    assert camera_why.no_render_from_env({"ROBO_SIM_NO_RENDER": "1"})
    assert not camera_why.no_render_from_env({})
    assert camera_why.no_render_env(True) == {"ROBO_SIM_NO_RENDER": "1"} and camera_why.no_render_env(False) == {}


# -- the launch record and the lab service say it --------------------------------------------------------------------------

def _record(no_render: bool) -> registry.SimRecord:
    return registry.SimRecord(robot_id="rover", name="Rover", namespace="robo_x", endpoint="tcp/127.0.0.1:1", pid=1,
                              run_dir="/tmp/x", started=0.0, description="/tmp/robot.json", no_render=no_render)


def test_a_simulator_started_without_rendering_opens_its_console_with_the_word(tmp_path):
    assert sim_launch(_record(True), {}).env["ROBO_SIM_NO_RENDER"] == "1"
    assert "ROBO_SIM_NO_RENDER" not in sim_launch(_record(False), {"ROBO_SIM_NO_RENDER": "1"}).env
    registry.write(registry.SIMS, _record(True), tmp_path)
    assert registry.read(registry.SIMS, registry.SimRecord, tmp_path)[0].no_render


def test_a_lab_simulator_without_rendering_opens_its_console_with_the_word():
    robot = KnownRobot(id="rover", repo=Path("/tmp"), description=Path("/tmp/robot.json"), name="Rover",
                       kind="diff_drive", present=True, has_sim=True)
    for no_render in (True, False):
        sim = labsim.Simulator.from_pb(pb.LabSimulator(id="rover-sim1", robot_id="rover", name="Rover", namespace="robo_labsim1",
                                                       endpoints=["tcp/h:1"], state=pb.LAB_SIM_RUNNING, host="h",
                                                       no_render=no_render))
        assert sim.no_render is no_render
        assert ("ROBO_SIM_NO_RENDER" in lab_launch(sim, robot, {}).env) is no_render


# -- the Map tab ---------------------------------------------------------------------------------------------------

def test_the_map_tab_says_what_it_waits_for(qtbot):
    now = [0.0]
    tab = MapTab(description(), clock=lambda: now[0])
    qtbot.addWidget(tab)
    assert tab.canvas.waiting == "no mapper heard"
    tab.show_status(pb.MapStatus())
    assert tab.canvas.waiting == "mapper up, no map yet"
    now[0] = 60.0                                   # the mapper has been silent for a minute
    tab.tick()
    assert tab.canvas.waiting == "no mapper heard"


def test_the_map_tab_of_a_simulator_whose_mapper_was_left_out_says_it_is_not_available_here(qtbot, monkeypatch):
    """A Mac's local simulator runs without roverslam (built on Linux only): the tab says so, not "no mapper heard"."""
    why = "roverslam is not built here: no /x/build/roverslam/roverslam"
    monkeypatch.setenv("ROBO_SIM_LEFT_OUT", '{"mapper": "' + why + '"}')
    tab = MapTab(description())
    qtbot.addWidget(tab)
    assert tab.canvas.waiting == f"mapper not available on this machine ({why})"
    assert tab.mapper_status.text() == f"mapper: not available on this machine ({why})"
    tab.show_status(pb.MapStatus())                  # a mapper heard after all wins
    assert tab.canvas.waiting == "mapper up, no map yet"
    monkeypatch.delenv("ROBO_SIM_LEFT_OUT")
    other = MapTab(description())
    qtbot.addWidget(other)
    assert other.canvas.waiting == "no mapper heard"


def test_a_simulator_with_a_process_left_out_opens_its_console_with_the_word(tmp_path):
    rec = _record(False)
    rec.left_out = {"mapper": "roverslam is not built here"}
    env = sim_launch(rec, {"ROBO_SIM_LEFT_OUT": '{"twin": "stale"}'}).env
    assert camera_why.left_out_from_env(env) == {"mapper": "roverslam is not built here"}
    assert "ROBO_SIM_LEFT_OUT" not in sim_launch(_record(False), {"ROBO_SIM_LEFT_OUT": '{"twin": "stale"}'}).env
    registry.write(registry.SIMS, rec, tmp_path)
    assert registry.read(registry.SIMS, registry.SimRecord, tmp_path)[0].left_out == rec.left_out
    assert camera_why.left_out_from_env({"ROBO_SIM_LEFT_OUT": "not json"}) == {}


class Rig:
    """A fake adapter whose camera nothing serves (port 1) and the console windows opened on it. Every window is handed
    to qtbot.addWidget and shut down before the wire closes."""

    def __init__(self, qtbot, tmp_path, monkeypatch) -> None:
        self.qtbot, self.tmp_path, self.mp = qtbot, tmp_path, monkeypatch
        self.wire: Wire | None = None
        self.windows: list[ConsoleWindow] = []

    def open(self, *, no_render: bool = False, simulated: bool = True) -> ConsoleWindow:
        self.wire = Wire(self.mp, cameras={"mast": "http://127.0.0.1:1/mast.mjpg"}, simulated=simulated).start()
        self.mp.setenv("ROBO_CONFIG_DIR", str(self.tmp_path / "cfg"))
        if no_render:
            self.mp.setenv("ROBO_SIM_NO_RENDER", "1")
        else:
            self.mp.delenv("ROBO_SIM_NO_RENDER", raising=False)
        win = ConsoleWindow(self.wire.description, self.wire.bus(), label="test console", pad_backend=FakePadBackend(),
                            settings=Settings("rover", self.tmp_path / "cfg"), usb_scanner=UsbScanner(enabled=False))
        self.qtbot.addWidget(win)
        self.windows.append(win)
        win.show()
        self.qtbot.waitUntil(lambda: win._info is not None and win._state is not None, timeout=10000)
        return win

    def close(self) -> None:
        for win in self.windows:
            win.shutdown()
        if self.wire is not None:
            self.wire.close()


@pytest.fixture
def rig(qtbot, tmp_path, monkeypatch):
    r = Rig(qtbot, tmp_path, monkeypatch)
    yield r
    r.close()


def test_the_window_has_the_map_tab_before_any_pose_and_says_no_mapper_heard(qtbot, rig):
    win = rig.open()
    assert win.tabs.indexOf(win.map_tab) == 1 and win.tabs.tabText(1) == "Map"
    assert win.map_tab.canvas.waiting == "no mapper heard"
    rig.wire.adapter_bus.publish(busmod.map_status_key(rig.wire.description.id), pb.MapStatus())
    qtbot.waitUntil(lambda: win.map_tab.canvas.waiting == "mapper up, no map yet", timeout=10000)


def test_a_camera_pane_of_a_simulator_without_rendering_says_so(qtbot, rig):
    win = rig.open(no_render=True)
    view = win.state_tab.perception.views["mast"]
    qtbot.waitUntil(lambda: "without rendering" in view.reason, timeout=10000)
    assert view.image is None


def test_a_camera_pane_with_a_refused_stream_says_the_simulator_does_not_answer(qtbot, rig):
    win = rig.open()
    view = win.state_tab.perception.views["mast"]
    qtbot.waitUntil(lambda: "connection refused" in view.status and "does not answer" in view.reason, timeout=15000)


def test_a_real_robots_camera_pane_names_its_service(qtbot, rig):
    win = rig.open(simulated=False)
    view = win.state_tab.perception.views["mast"]
    qtbot.waitUntil(lambda: "camera service" in view.reason, timeout=15000)


def test_a_camera_view_shows_its_reason(qtbot):
    view = CameraView("mast")
    qtbot.addWidget(view)
    view.resize(320, 240)
    view.set_reason("the simulator was started without rendering")
    assert view.reason.startswith("the simulator")
    assert not view.grab().isNull()

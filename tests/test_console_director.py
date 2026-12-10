"""The Map tab's instruction to the explore director (robo-control#122): the row (text field, Set goal, Add hint, Clear),
what the director holds as DirectorState says it, when the row is enabled, and the window's wiring to the bus. Offscreen."""
from __future__ import annotations

import os

import pytest

from PyQt6.QtWidgets import QTabWidget, QWidget

import robo_v1_pb2 as pb
from robo import bus as busmod
from robo import directorcontrol
from robo.console.settings import Settings
from robo.console.tabs.map import MapTab
from robo.console.usb_scan import UsbScanner
from robo.console.window import ConsoleWindow
from robo.director.service import Director, Settings as DirectorSettings
from robo.testing.director_stub import StubOllama
from robo.testing.fake_pad import FakePadBackend
from robo.testing.wire import Wire
from tests.test_schematic import description

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytestmark = pytest.mark.timeout(90)

FREE = pb.ControlState(holder_id="")
EXTERNAL = pb.DIRECTOR_EXTERNAL


class Clock:
    def __init__(self) -> None:
        self.t = 100.0

    def __call__(self) -> float:
        return self.t


@pytest.fixture
def clock() -> Clock:
    return Clock()


@pytest.fixture
def tab(qtbot, clock):
    t = MapTab(description(range_on="pan", range_sensor_x_m=0.02, pan_zero_deg=0, mast_x_m=0.08), clock=clock)
    qtbot.addWidget(t)
    t.resize(1180, 640)
    t.show()
    t.director.sender = "console tw@mac"
    return t


def state(**kw) -> pb.DirectorState:
    return pb.DirectorState(director="qwen4@mac", model="qwen4", map_id="m1", **kw)


def select_external(tab) -> None:
    tab.director_combo.setCurrentIndex(tab.director_combo.findData(EXTERNAL))


def ready(tab, **kw) -> list[pb.DirectorInstruction]:
    """External selected and a director heard; returns the list the sent instructions go to."""
    sent: list[pb.DirectorInstruction] = []
    tab.instruction_requested.connect(sent.append)
    select_external(tab)
    tab.show_director(state(**kw))
    return sent


def row() -> tuple[str, ...]:
    return ("instruction_edit", "set_goal_button", "add_hint_button", "clear_goal_button")


# -- when the row works ------------------------------------------------------------------------------------
def test_the_selector_shows_the_runs_director_while_a_run_is_active_and_the_free_choice_when_idle(tab):
    idle = pb.MapStatus(map_id="m1", explore_state=pb.EXPLORE_IDLE)
    tab.show_status(idle)
    select_external(tab)                                    # idle: a free choice for the next Explore, remembered
    assert tab.director_combo.isEnabled() and tab.director_combo.currentData() == EXTERNAL
    tab.show_status(pb.MapStatus(map_id="m1", explore_state=pb.EXPLORE_EXPLORING, director=pb.DIRECTOR_ONBOARD))
    assert tab.director_combo.currentData() == pb.DIRECTOR_ONBOARD, "the run's director, not the free choice"
    assert not tab.director_combo.isEnabled()
    assert "the run in progress uses the on-board director" in tab.director_combo.toolTip()
    tab.show_status(pb.MapStatus(map_id="m1", explore_state=pb.EXPLORE_EXPLORING, director=EXTERNAL))
    assert tab.director_combo.currentData() == EXTERNAL and not tab.director_combo.isEnabled()
    assert tab.director_combo.toolTip() == ("the run in progress uses the external director; "
                                            "this choice applies to the next Explore")
    tab.show_status(pb.MapStatus(map_id="m1", explore_state=pb.EXPLORE_ENDED, director=EXTERNAL))
    assert tab.director_combo.isEnabled() and tab.director_combo.currentData() == EXTERNAL     # the remembered choice
    tab.director_combo.setCurrentIndex(tab.director_combo.findData(pb.DIRECTOR_ONBOARD))
    tab.show_status(pb.MapStatus(map_id="m1", explore_state=pb.EXPLORE_EXPLORING, director=EXTERNAL))
    assert tab.director_combo.currentData() == EXTERNAL
    tab.show_status(idle)
    assert tab.director_combo.currentData() == pb.DIRECTOR_ONBOARD, "the choice made while idle is kept after the run"


def test_the_row_is_off_with_on_board_selected_and_says_why(tab):
    tab.show_director(state())
    tab.instruction_edit.setText("find the bedroom")
    assert tab.director_combo.currentData() == pb.DIRECTOR_ONBOARD
    assert not any(getattr(tab, n).isEnabled() for n in row())
    assert "External" in tab.set_goal_button.toolTip() and "Not now" in tab.instruction_edit.toolTip()
    assert tab.instruction_edit.text() == "find the bedroom", "what was typed is kept"


def test_the_row_is_off_with_no_director_heard_and_the_line_is_greyed(tab, clock):
    select_external(tab)
    tab.instruction_edit.setText("find the bedroom")
    assert not any(getattr(tab, n).isEnabled() for n in row())
    assert tab.director_goal.fullText() == "no director heard" and "no director heard" in tab.set_goal_button.toolTip()
    assert tab.director_goal.styleSheet() == f"color:{directorcolour('dim')};"
    assert not tab.director_hints.isVisible()
    tab.show_director(state())
    assert all(getattr(tab, n).isEnabled() for n in row())
    assert tab.director_goal.fullText() == "no goal"
    clock.t += directorcontrol.STATE_STALE_S + 1            # the director went quiet
    tab.tick()
    assert tab.director_goal.fullText() == "no director heard" and not tab.set_goal_button.isEnabled()
    tab.show_director(state())
    assert tab.set_goal_button.isEnabled()


def directorcolour(name: str) -> str:
    from robo.console import theme
    return {"dim": theme.DIM, "muted": theme.MUTED}[name]


def test_the_buttons_need_text_but_clear_does_not(tab):
    ready(tab)
    assert tab.clear_goal_button.isEnabled()
    assert not tab.set_goal_button.isEnabled() and not tab.add_hint_button.isEnabled()
    tab.instruction_edit.setText("   \n ")
    assert not tab.set_goal_button.isEnabled(), "blank is no text"
    tab.instruction_edit.setText("x")
    assert tab.set_goal_button.isEnabled() and tab.add_hint_button.isEnabled()


def test_a_run_with_an_external_director_enables_the_row_whatever_the_selector_says(tab):
    tab.show_director(state())
    tab.set_control_context(True, FREE, False)
    tab.instruction_edit.setText("x")
    assert not tab.set_goal_button.isEnabled()
    tab.show_status(pb.MapStatus(map_id="m1", explore_state=pb.EXPLORE_EXPLORING, director=EXTERNAL,
                                 limits=pb.ExploreLimits(director=EXTERNAL, time_limit_s=300)))
    assert tab.director_combo.currentData() == EXTERNAL and not tab.director_combo.isEnabled(), "the selector shows the run's"
    assert tab.set_goal_button.isEnabled()


def test_the_selector_goes_out_in_the_explore_command(tab):
    cmds: list[pb.MapCommand] = []
    tab.command_requested.connect(cmds.append)
    tab.set_control_context(True, FREE, False)
    tab.show_status(pb.MapStatus(map_id="m1", explore_state=pb.EXPLORE_IDLE))
    tab.explore_button.click()
    assert cmds[-1].kind == pb.MAP_COMMAND_EXPLORE and cmds[-1].limits.director == pb.DIRECTOR_ONBOARD
    tab.show_status(pb.MapStatus(map_id="m1", explore_state=pb.EXPLORE_IDLE, reply_to=cmds[-1].request_id,
                                 reply_accepted=True, reply_text="started"))
    select_external(tab)
    tab.explore_button.click()
    assert cmds[-1].limits.director == EXTERNAL


# -- sending ------------------------------------------------------------------------------------------------
def test_each_kind_is_sent_with_its_text_the_sender_and_a_rising_id(tab):
    sent = ready(tab)
    tab.instruction_edit.setText("Find the bedroom. Try exploring through the door.")
    tab.set_goal_button.click()
    tab.instruction_edit.setText("the hallway has different carpet")
    tab.add_hint_button.click()
    tab.clear_goal_button.click()
    assert [(m.kind, m.text) for m in sent] == [
        (pb.INSTRUCTION_GOAL, "Find the bedroom. Try exploring through the door."),
        (pb.INSTRUCTION_HINT, "the hallway has different carpet"), (pb.INSTRUCTION_CLEAR, "")]
    assert {m.sender for m in sent} == {"console tw@mac"}
    ids = [m.instruction_id for m in sent]
    assert ids == sorted(ids) and len(set(ids)) == 3 and ids[0] > 0
    assert tab.instruction_edit.text() == "", "sent text leaves the field"
    assert "sent clear" in tab.instruction_note.fullText()


def test_sent_says_so_until_the_director_says_it_holds_it(tab):
    ready(tab)
    tab.instruction_edit.setText("the doorway")
    tab.add_hint_button.click()
    assert "sent hint" in tab.instruction_note.fullText() and tab.instruction_note.isVisible()
    tab.show_director(state())                                          # the next heartbeat: nothing taken yet
    assert "sent hint" in tab.instruction_note.fullText()
    tab.show_director(state(last_instruction="hint from console tw@mac, 12:01:07"))
    assert not tab.instruction_note.isVisible()


def test_enter_sets_the_goal_when_there_is_none_else_adds_a_hint(tab):
    sent = ready(tab)
    tab.instruction_edit.setText("Find the bedroom.")
    tab.instruction_edit.returnPressed.emit()
    assert [(m.kind, m.text) for m in sent] == [(pb.INSTRUCTION_GOAL, "Find the bedroom.")]
    tab.show_director(state(goal="Find the bedroom.", goal_source=pb.GOAL_SOURCE_CONSOLE, goal_sender="console tw@mac"))
    tab.instruction_edit.setText("the hallway has different carpet")
    tab.instruction_edit.returnPressed.emit()
    assert [(m.kind, m.text) for m in sent][-1] == (pb.INSTRUCTION_HINT, "the hallway has different carpet")
    tab.show_director(state(goal="from the file", goal_source=pb.GOAL_SOURCE_FILE))      # a goal from any source counts
    tab.instruction_edit.setText("another")
    tab.instruction_edit.returnPressed.emit()
    assert sent[-1].kind == pb.INSTRUCTION_HINT
    tab.instruction_edit.returnPressed.emit()                           # an empty field sends nothing
    assert len(sent) == 3


def test_a_disabled_row_sends_nothing_even_on_enter(tab):
    sent: list = []
    tab.instruction_requested.connect(sent.append)
    tab.instruction_edit.setText("x")
    tab.instruction_edit.returnPressed.emit()
    tab.show_director(state())
    tab.instruction_edit.returnPressed.emit()                           # still On-board
    assert sent == [] and tab.instruction_edit.text() == "x"


def test_a_long_text_is_sent_whole_and_the_note_says_what_the_director_will_use(tab):
    sent = ready(tab)
    tab.instruction_edit.setText("word " * 120)                         # 599 characters
    note = tab.instruction_note.fullText()
    assert tab.instruction_note.isVisible()
    assert note == "a hint keeps the first 200 of 599 characters, a goal the first 400"
    tab.set_goal_button.click()
    assert len(sent[0].text) == 599 and sent[0].kind == pb.INSTRUCTION_GOAL, "the director cuts it, and logs that it did"
    tab.instruction_edit.setText("w" * 300)
    assert tab.instruction_note.fullText() == "a hint keeps the first 200 of 300 characters"
    tab.instruction_edit.setText("short")
    assert "keeps the first" not in tab.instruction_note.fullText()      # only what was sent (the goal) is still said


def test_the_long_text_and_the_long_state_do_not_widen_the_tab(qtbot, tab):
    ready(tab, goal="g" * 400, goal_source=pb.GOAL_SOURCE_CONSOLE, goal_sender="console tw@mac",
          hints=[pb.DirectorHint(text="h" * 200, sender="console tw@mac") for _ in range(6)])
    tab.instruction_edit.setText("t" * 5000)
    before = tab.minimumSizeHint()
    tab.resize(1180, 640)
    tab.layout().activate()
    assert tab.minimumSizeHint() == before and tab.minimumSizeHint().width() < 1180
    for lab in (tab.director_goal, tab.director_hints, tab.director_choice, tab.instruction_note):
        assert lab.geometry().right() <= tab.width()
    assert tab.director_goal.toolTip().startswith("goal (console, console tw@mac): ggg")


# -- what the director holds --------------------------------------------------------------------------------
def test_the_goal_its_source_and_the_hints_are_shown(tab):
    ready(tab, goal="Find the bedroom. Try exploring through the door.", goal_source=pb.GOAL_SOURCE_CONSOLE,
          goal_sender="console tw@mac", fallback_goal="Explore the lab", fallback_source=pb.GOAL_SOURCE_FILE,
          hints=[pb.DirectorHint(text="the hallway has different carpet", sender="console tw@mac"),
                 pb.DirectorHint(text="the doorway, not the door: the door stands open at 90 degrees", sender="tom@mira maprun")])
    goal = tab.director_goal.toolTip()
    assert goal.startswith("goal (console, console tw@mac): Find the bedroom. Try exploring through the door.")
    assert "Clear returns to the file goal: Explore the lab" in goal
    hints = tab.director_hints.toolTip()
    assert tab.director_hints.isVisible() and hints.startswith("hints (2), newest last: (1) the hallway has different carpet")
    assert "(2) the doorway, not the door" in hints and "[tom@mira maprun]" in hints
    tab.show_director(state(goal="Explore the lab", goal_source=pb.GOAL_SOURCE_FILE))
    assert tab.director_goal.toolTip() == "goal (file): Explore the lab" and not tab.director_hints.isVisible()
    tab.show_director(state(goal="argument goal", goal_source=pb.GOAL_SOURCE_ARGUMENT))
    assert tab.director_goal.toolTip() == "goal (argument): argument goal"
    tab.show_director(state())
    assert tab.director_goal.toolTip() == "no goal"


def test_the_last_choice_and_its_reason_come_from_the_map_status_in_one_place(tab):
    tab.set_control_context(True, FREE, False)
    tab.show_director(state())
    tab.show_status(pb.MapStatus(map_id="m1", explore_state=pb.EXPLORE_IDLE))
    assert not tab.director_choice.isVisible(), "on-board and no choice: nothing to say"
    select_external(tab)
    assert not tab.director_choice.isVisible(), "the selector is a wish for the next run, not what the robot reports"
    tab.show_status(pb.MapStatus(map_id="m1", explore_state=pb.EXPLORE_EXPLORING, director=EXTERNAL,
                                 limits=pb.ExploreLimits(director=EXTERNAL, time_limit_s=300)))
    assert tab.director_choice.isVisible() and tab.director_choice.fullText() == "director: external, no choice yet"
    tab.show_status(pb.MapStatus(map_id="m1", explore_state=pb.EXPLORE_EXPLORING, director=EXTERNAL,
                                 limits=pb.ExploreLimits(director=EXTERNAL, time_limit_s=300),
                                 last_choice_source=pb.CHOICE_DIRECTOR, last_choice_decision_id=7, last_choice_candidate_id=7,
                                 last_choice_reason="the open doorway leads to a room not yet seen"))
    assert tab.director_choice.fullText() == ("director: external, last choice: director (decision 7, candidate 7): "
                                              "the open doorway leads to a room not yet seen")
    assert "the open doorway" not in tab.mapper_status.text(), "the reason is shown once, in the director's block"
    tab.show_status(pb.MapStatus(map_id="m1", explore_state=pb.EXPLORE_EXPLORING, director=EXTERNAL,
                                 limits=pb.ExploreLimits(director=EXTERNAL, time_limit_s=300),
                                 last_choice_source=pb.CHOICE_ONBOARD_LATE, last_choice_reason="no choice within wait_s"))
    assert "on-board because late" in tab.director_choice.fullText()


def test_the_text_survives_switching_tabs(qtbot, tab):
    tabs = QTabWidget()
    tabs.addTab(QWidget(), "Current state")
    tabs.addTab(tab, "Map")
    tabs.show()
    try:
        tabs.setCurrentWidget(tab)
        select_external(tab)
        tab.show_director(state())
        tab.instruction_edit.setText("a half-typed hint")
        tabs.setCurrentIndex(0)
        assert not tab.isVisible()
        tabs.setCurrentWidget(tab)
        assert tab.instruction_edit.text() == "a half-typed hint" and tab.add_hint_button.isEnabled()
    finally:
        tabs.removeTab(1)                  # the tab belongs to the fixture, which closes it
        tab.setParent(None)
        tabs.close()


# -- in the window, against a real director ----------------------------------------------------------------
@pytest.fixture
def wire(monkeypatch):
    w = Wire(monkeypatch).start()
    yield w
    w.close()


def test_the_window_sends_instructions_to_a_director_and_shows_what_it_holds(qtbot, wire, tmp_path, monkeypatch):
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path / "cfg"))
    stub = StubOllama()
    director = Director(wire.bus(), DirectorSettings(host=stub.url, picture=False)).start()
    win = ConsoleWindow(wire.description, wire.bus(), label="console tw@mac", pad_backend=FakePadBackend(),
                        settings=Settings("rover", tmp_path / "cfg"), usb_scanner=UsbScanner(enabled=False))
    robot = wire.bus()
    seen: list[pb.DirectorInstruction] = []
    robot.subscribe(busmod.map_instruction_key(wire.description.id), lambda _k, m: seen.append(m), pb.DirectorInstruction)
    try:
        win.show()
        qtbot.waitUntil(lambda: win._state is not None, timeout=10000)
        t = win.map_tab
        win.show_map_tab(True)
        win.tabs.setCurrentWidget(t)
        select_external(t)
        robot.publish(busmod.map_status_key(wire.description.id), pb.MapStatus(map_id="m1"))   # the director hears a mapper
        qtbot.waitUntil(lambda: t.director.heard(), timeout=10000)
        t.instruction_edit.setText("Find the bedroom. Try exploring through the door.")
        t.set_goal_button.click()
        qtbot.waitUntil(lambda: t.director.state.goal.startswith("Find the bedroom"), timeout=10000)
        assert t.director.state.goal_sender == "console tw@mac" and seen[0].sender == "console tw@mac"
        t.instruction_edit.setText("the hallway has different carpet")
        t.instruction_edit.returnPressed.emit()                           # a goal is held: Enter adds a hint
        qtbot.waitUntil(lambda: len(t.director.state.hints) == 1, timeout=10000)
        assert "hints (1)" in t.director_hints.toolTip() and "goal (console, console tw@mac)" in t.director_goal.toolTip()
        assert not t.instruction_note.isVisible() or "sent" not in t.instruction_note.fullText()
        t.clear_goal_button.click()
        qtbot.waitUntil(lambda: not t.director.state.goal and not t.director.state.hints, timeout=10000)
        assert [m.kind for m in seen] == [pb.INSTRUCTION_GOAL, pb.INSTRUCTION_HINT, pb.INSTRUCTION_CLEAR]
    finally:
        win.shutdown()
        director.stop()
        stub.close()
        win.deleteLater()

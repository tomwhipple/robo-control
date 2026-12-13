"""The Map tab's question to the director (robo-control#173, docs/director.md "Questions"): the row (view selector, text,
Ask), when it works, what it sends, the answers listed under it (any asker's, each once, newest first), and the window's
wiring to a real director with a stand-in model and a simulated lab camera. Offscreen."""
from __future__ import annotations

import os
import time

import pytest

import robo_v1_pb2 as pb
from robo import bus as busmod
from robo import egress
from robo.console.settings import Settings
from robo.console.tabs.map import ANSWERS_KEPT, MapTab
from robo.console.usb_scan import UsbScanner
from robo.console.window import ConsoleWindow
from robo.director import questions
from robo.director.service import Director, Settings as DirectorSettings
from robo.testing.director_stub import StubOllama
from robo.testing.fake_pad import FakePadBackend
from robo.testing.mjpeg_source import MjpegSource
from robo.testing.mjpeg_source import test_pattern as pattern       # not as test_*: pytest would collect it
from robo.testing.wire import Wire
from tests.test_schematic import description

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytestmark = pytest.mark.timeout(90)
ANSWER = "The door ahead stands open; the rover is about a metre from it."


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


def heard(tab) -> list[pb.DirectorQuestion]:
    asked: list[pb.DirectorQuestion] = []
    tab.question_requested.connect(asked.append)
    tab.show_director(pb.DirectorState(director="qwen4@mac", model="qwen4", map_id="m1"))
    return asked


def answer(qid: int, sender: str = "console tw@mac", ok: bool = True, text: str = ANSWER, **kw) -> pb.DirectorAnswer:
    return pb.DirectorAnswer(question_id=qid, sender=sender, question=f"question {qid}", ok=ok, text=text if ok else "",
                             director="qwen4@mac", model="qwen4", seconds=6.2, **kw)


def test_the_row_is_off_until_a_director_is_heard_and_says_why(tab, clock):
    tab.question_edit.setText("Is the door open?")
    assert not tab.ask_button.isEnabled() and not tab.question_edit.isEnabled()
    assert "no director heard" in tab.ask_button.toolTip()
    heard(tab)
    assert tab.question_edit.isEnabled() and tab.ask_button.isEnabled()
    clock.t += 30                                            # the director falls silent
    tab.show_status(pb.MapStatus(map_id="m1"))
    assert not tab.ask_button.isEnabled()


def test_on_board_selected_does_not_matter_a_question_is_not_part_of_a_run(tab):
    heard(tab)
    assert tab.director_combo.currentData() == pb.DIRECTOR_ONBOARD
    tab.question_edit.setText("Is the door open?")
    assert tab.ask_button.isEnabled() and not tab.set_goal_button.isEnabled()


def test_ask_sends_the_text_the_views_the_sender_and_a_rising_id_and_lists_it_as_waiting(tab):
    asked = heard(tab)
    assert not tab.ask_button.isEnabled(), "no text: nothing to ask"
    tab.question_edit.setText("  Is the rover on the home\ntriangle?  ")
    tab.ask_button.click()
    tab.question_view.setCurrentIndex(tab.question_view.findText("lab cameras"))
    tab.question_edit.setText("Is the door open?")
    tab.question_edit.returnPressed.emit()                    # Enter asks too
    assert [q.text for q in asked] == ["Is the rover on the home triangle?", "Is the door open?"]
    assert list(asked[0].views) == [] and list(asked[1].views) == [pb.ASK_VIEW_LAB]
    assert all(q.sender == "console tw@mac" for q in asked) and asked[1].question_id > asked[0].question_id
    assert tab.question_edit.text() == ""
    assert tab.answers_view.isVisible()
    assert tab.answers_text().splitlines() == ["Q: Is the door open?  (asking the director...)",
                                               "Q: Is the rover on the home triangle?  (asking the director...)"]


def test_an_answer_is_listed_once_newest_first_with_what_it_is_not(tab):
    asked = heard(tab)
    tab.question_edit.setText("Is the door open?")
    tab.ask_button.click()
    q = asked[0]
    a = answer(q.question_id, measured=["pose (the robot's own estimate, 0.1 s old): x 1.00 m"],
               frames=[pb.DirectorFrame(view=pb.ASK_VIEW_LAB, name="emeet", time_ns=time.time_ns(), time_source="receipt",
                                        sent=True)])
    tab.show_answer(a)
    tab.show_answer(a)                                        # the reply and the published copy: shown once
    lines = tab.answers_text().splitlines()
    assert lines[0] == "Q: question %d" % q.question_id
    assert lines[1] == f"  answer (qwen4@mac, 6.2 s): {ANSWER}"
    assert lines[2].startswith("  pictures: lab emeet ") and lines[3].startswith("  measured: pose")
    assert lines[4] == "  " + questions.NOT_A_MEASUREMENT and len(lines) == 5, "the waiting line is gone"
    tab.show_answer(answer(7, sender="tw@mira maprun", ok=False, error="pictures not sent: a cloud model"))
    lines = tab.answers_text().splitlines()
    assert lines[0] == "Q [tw@mira maprun]: question 7" and lines[1].startswith("  no answer (qwen4@mac, 6.2 s): pictures not sent")
    for i in range(20):
        tab.show_answer(answer(100 + i))
    assert tab.answers_text().count("\nQ") + 1 == ANSWERS_KEPT


def test_the_answers_box_does_not_widen_the_tab(qtbot, tab):
    heard(tab)
    tab.show_answer(answer(1, text="x" * 3000, measured=["m" * 900]))
    before = tab.minimumSizeHint()
    tab.question_edit.setText("q" * 5000)
    tab.resize(1180, 640)
    tab.layout().activate()
    assert tab.minimumSizeHint() == before and tab.minimumSizeHint().width() < 1180
    assert tab.answers_view.geometry().right() <= tab.width()


# -- in the window, against a real director ----------------------------------------------------------------
@pytest.fixture
def wire(monkeypatch):
    w = Wire(monkeypatch).start()
    yield w
    w.close()


def test_the_window_asks_a_director_and_lists_its_answer(qtbot, wire, tmp_path, monkeypatch):
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path / "cfg"))
    monkeypatch.setenv(egress.APPROVED_ENV, str(tmp_path / "approved"))
    egress.forget_verdicts()
    stub = StubOllama(lambda body: ANSWER)
    lab = MjpegSource(pattern("lab (simulated)"), fps=10).start()
    director = Director(wire.bus(), DirectorSettings(host=stub.url, picture=False, lab_cameras={"lab-sim": lab.url},
                                                     lab_cameras_file=False)).start()
    win = ConsoleWindow(wire.description, wire.bus(), label="console tw@mac", pad_backend=FakePadBackend(),
                        settings=Settings("rover", tmp_path / "cfg"), usb_scanner=UsbScanner(enabled=False))
    robot = wire.bus()
    try:
        win.show()
        qtbot.waitUntil(lambda: win._state is not None, timeout=10000)
        t = win.map_tab
        win.show_map_tab(True)
        win.tabs.setCurrentWidget(t)
        robot.publish(busmod.map_status_key(wire.description.id), pb.MapStatus(map_id="m1"))   # the director hears a mapper
        qtbot.waitUntil(lambda: t.director.heard(), timeout=10000)
        t.question_view.setCurrentIndex(t.question_view.findText("lab cameras"))
        t.question_edit.setText("Is the door open?")
        t.ask_button.click()
        qtbot.waitUntil(lambda: ANSWER in t.answers_text(), timeout=20000)
        text = t.answers_text()
        assert text.startswith("Q: Is the door open?\n  answer (qwen4:35b-a3b-nvfp4@127.0.0.1, ") and "lab lab-sim" in text
        assert "asking the director" not in text and text.count("Q: Is the door open?") == 1
        assert len(stub.chats) == 1 and len(stub.chats[0]["messages"][1]["images"]) == 1
    finally:
        win.shutdown()
        director.stop()
        stub.close()
        lab.close()
        win.deleteLater()

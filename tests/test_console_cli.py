"""The console's Command line tab (docs/interfaces.md §12, robo-control#133): shown for a robot whose adapter offers
the `cli` topic (robo/testing/fake_biped.py, bipedd's stand-in) and never for the rover; its input on only while
this console holds control as a person with no stop latched; the robot's lines and a refusal under its line.
Through the real bipedd: tests/test_console_cli_biped.py."""
import os

import pytest
from PyQt6.QtCore import Qt, QTimer

import robo_v1_pb2 as pb
from robo import cli_relay
from robo.console.settings import Settings
from robo.console.tabs import cli as cli_tab
from robo.console.tabs.cli import input_state
from robo.console.usb_scan import UsbScanner
from robo.console.window import ConsoleWindow
from robo.controller import Controller
from robo.testing.fake_biped import DEFAULT_DESCRIPTION as BIPED, FakeBiped
from robo.testing.fake_pad import FakePadBackend
from robo.testing.wire import Wire

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytestmark = pytest.mark.timeout(60)
K = Qt.Key


def _info(path: str | None) -> pb.Info:
    info = pb.Info(robot_id="biped")
    if path is not None:
        info.limits.update(cli=path, cli_max_line="192")
    return info


def _cs(holder: str = "", role: int = pb.ROLE_HUMAN, label: str = "", stopped: bool = False) -> pb.ControlState:
    return pb.ControlState(holder_id=holder, holder_role=role if holder else pb.ROLE_UNSPECIFIED,
                           holder_label=label, stopped=stopped)


def test_input_state_says_why_the_input_is_off():
    me, uart = "human-me", _info("uart")
    assert input_state(uart, _cs(me), True, me, pb.ROLE_HUMAN) == (True, "")
    assert input_state(_info("wifi"), _cs(me), True, me, pb.ROLE_HUMAN) == (True, "")
    off = {
        "no cli": input_state(_info(None), _cs(me), True, me, pb.ROLE_HUMAN),
        "no path": input_state(_info("none (udp: no Wi-Fi CLI key (wcli_key_file in /etc/biped.conf))"), _cs(me),
                               True, me, pb.ROLE_HUMAN),
        "unknown": input_state(uart, None, False, me, pb.ROLE_HUMAN),
        "free": input_state(uart, _cs(), False, me, pb.ROLE_HUMAN),
        "agent": input_state(uart, _cs("agent-1", pb.ROLE_AGENT, "explorer"), False, me, pb.ROLE_HUMAN),
        "person": input_state(uart, _cs("human-2", label="Tom's laptop"), False, me, pb.ROLE_HUMAN),
        "stopped": input_state(uart, _cs(me, stopped=True), True, me, pb.ROLE_HUMAN),
        "as agent": input_state(uart, _cs(me, pb.ROLE_AGENT), True, me, pb.ROLE_AGENT),
    }
    assert not any(enabled for enabled, _ in off.values())
    why = {k: w for k, (_, w) in off.items()}
    assert "has not said it has a command line" in why["no cli"]
    assert why["no path"] == ("The robot's adapter has no way to its command line: "
                              "udp: no Wi-Fi CLI key (wcli_key_file in /etc/biped.conf).")
    assert "No control state" in why["unknown"]
    assert why["free"].startswith("Nobody holds control") and "(T)" in why["free"]
    assert "agent (explorer)" in why["agent"] and "only a person" in why["agent"]
    assert why["person"].startswith("Tom's laptop holds control")
    assert why["stopped"].startswith("A stop is latched")
    assert "as an agent" in why["as agent"]


def test_denial_text_and_path_helpers():
    assert cli_relay.parse_denial("human-ab12 line 1765: a stop is latched: take control again first") == \
        ("human-ab12", 1765, "a stop is latched: take control again first")
    assert cli_relay.parse_denial("anonymous line 0: does not hold control") == ("anonymous", 0, "does not hold control")
    assert cli_relay.parse_denial("something else") is None
    assert cli_relay.no_path(_info("uart")) is None and cli_relay.no_path(_info(None)) is None
    assert cli_relay.no_path(_info("none (no board)")) == "no board"
    assert cli_relay.cli_path(_info("wifi")) == "wifi" and cli_relay.cli_path(None) is None


# -- the console against the fake biped ------------------------------------------------------------------------------

@pytest.fixture
def wire(monkeypatch):
    w = Wire(monkeypatch, BIPED, adapter_cls=FakeBiped).start()
    yield w
    w.close()


def _open(qtbot, wire, tmp_path, robot: str) -> ConsoleWindow:
    win = ConsoleWindow(wire.description, wire.bus(), label="test console", pad_backend=FakePadBackend(),
                        settings=Settings(robot, tmp_path / "cfg"), usb_scanner=UsbScanner(enabled=False))
    win.show()
    win.activateWindow()
    qtbot.waitUntil(win.isActiveWindow, timeout=3000)
    qtbot.waitUntil(lambda: win.controller.control_state is not None and win._info is not None, timeout=8000)
    return win


@pytest.fixture
def console(qtbot, wire, tmp_path, monkeypatch):
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path / "cfg"))
    win = _open(qtbot, wire, tmp_path, "biped")
    qtbot.waitUntil(lambda: win.tabs.indexOf(win.cli_tab) >= 0, timeout=3000)
    win.tabs.setCurrentWidget(win.cli_tab)
    yield win
    win.shutdown()
    win.close()
    win.deleteLater()


def take(qtbot, win):
    win.take_control()
    qtbot.waitUntil(lambda: win.controller.holds_control, timeout=3000)
    qtbot.waitUntil(lambda: win.cli_tab.line.isEnabled(), timeout=2000)


def type_line(qtbot, win, text: str) -> None:
    line = win.cli_tab.line
    line.setFocus()
    qtbot.waitUntil(line.hasFocus, timeout=1000)
    qtbot.keyClicks(line, text)
    qtbot.keyClick(line, K.Key_Return)


def test_the_tab_joins_for_the_biped_and_never_for_the_rover(qtbot, tmp_path, monkeypatch, console):
    tabs = [console.tabs.tabText(i) for i in range(console.tabs.count())]
    assert tabs.index("Command line") == tabs.index("History") - 1
    assert "over the board's header UART" in console.cli_tab.header.text()
    assert "lines up to 192 characters" in console.cli_tab.header.text()

    rover = Wire(monkeypatch).start()
    try:
        win = _open(qtbot, rover, tmp_path, "rover")
        try:
            qtbot.wait(300)
            assert win.tabs.indexOf(win.cli_tab) < 0
            assert win.cli_tab.client is None, "no subscription to a command line the rover does not have"
        finally:
            win.shutdown()
            win.close()
    finally:
        rover.close()


def test_typed_line_and_its_reply_scroll_in_the_pane(qtbot, wire, console):
    tab = console.cli_tab
    qtbot.waitUntil(lambda: tab.reason.text().startswith("Nobody holds control"), timeout=2000)
    assert not tab.line.isEnabled() and not tab.send_button.isEnabled()
    take(qtbot, console)
    assert "Enter sends" in tab.reason.text()
    type_line(qtbot, console, "tether")
    qtbot.waitUntil(lambda: any(t.startswith("tether: commander yes") for t in tab.lines()), timeout=3000)
    assert tab.lines()[:2] == ["> tether", tab.lines()[1]] and tab.lines()[1].startswith("tether: commander yes")
    got = wire.adapter.cli_received
    assert [(m.controller_id, m.text) for m in got] == [(console.controller.id, "tether")]
    type_line(qtbot, console, "stat")
    qtbot.waitUntil(lambda: len(tab.lines()) == 4, timeout=3000)
    assert tab.lines()[2:] == ["> stat", "? (try `help`)"], "the adapter's echo of this window's line is not doubled"
    assert tab.line.text() == ""
    # Up and Down walk what was typed; Down past the newest gives back the draft.
    tab.line.setText("dra")
    qtbot.keyClick(tab.line, K.Key_Up)
    assert tab.line.text() == "stat"
    qtbot.keyClick(tab.line, K.Key_Up)
    assert tab.line.text() == "tether"
    qtbot.keyClick(tab.line, K.Key_Up)
    assert tab.line.text() == "tether"
    qtbot.keyClick(tab.line, K.Key_Down)
    qtbot.keyClick(tab.line, K.Key_Down)
    assert tab.line.text() == "dra"
    assert not wire.adapter.stopped, "typing in the pane drives nothing"


def test_a_refusal_shows_under_its_line(qtbot, wire, console):
    tab = console.cli_tab
    take(qtbot, console)
    type_line(qtbot, console, "run")
    qtbot.waitUntil(lambda: any("! refused" in t for t in tab.lines()), timeout=3000)
    lines = tab.lines()
    i = lines.index("> run")
    assert lines[i + 1].startswith("  ! refused: `run` is not relayed")
    # A refusal that comes after other lines still goes under its own line.
    seq = next(iter(tab._mine))
    tab._show_output(cli_relay.Output("boot: link up", False, "", 0))
    tab._show_denied(f"{console.controller.id} line {seq}: more than 10 lines in 1000 ms")
    lines = tab.lines()
    assert lines[i:i + 3] == ["> run", "  ! refused: more than 10 lines in 1000 ms", lines[i + 2]]
    assert lines[-1] == "boot: link up"
    # Another sender's refusal is the Events tab's, not this pane's.
    n = len(lines)
    tab._show_denied("human-other line 5: does not hold control")
    assert len(tab.lines()) == n
    # A line the adapter would refuse anyway is not sent: it says why under it.
    type_line(qtbot, console, "x" * 193)
    qtbot.waitUntil(lambda: tab.lines()[-1].startswith("  ! not sent: 193 characters"), timeout=2000)
    qtbot.wait(200)
    assert [m.text for m in wire.adapter.cli_received] == ["run"]


def test_input_off_while_stopped_or_an_agent_holds_control(qtbot, wire, console):
    tab = console.cli_tab
    take(qtbot, console)
    console.stop("test")
    qtbot.waitUntil(lambda: not tab.line.isEnabled(), timeout=3000)
    assert tab.reason.text().startswith("A stop is latched") and tab.line.toolTip() == tab.reason.text()
    # A Stop goes out three times 50 ms apart (docs/interfaces.md), the repeats on a thread; the first one's
    # ControlState disables the line. A repeat the adapter handles after the re-take latches the stop again, and the
    # line stays off for good (robo-control#155: once in 9 gates, beside another). So, as tests/test_controller.py does,
    # the adapter has all three before the take.
    qtbot.waitUntil(lambda: len([s for s in wire.adapter.messages("cmd/stop")
                                 if s.sender_id == console.controller.id]) == 3, timeout=3000)
    take(qtbot, console)
    console.release_control()
    qtbot.waitUntil(lambda: tab.reason.text().startswith("Nobody holds control"), timeout=3000)
    agent = Controller(wire.bus(), wire.description, role=pb.ROLE_AGENT, label="explorer")
    ticker = QTimer()
    ticker.timeout.connect(agent.tick)
    ticker.start(50)
    try:
        agent.take()
        qtbot.waitUntil(lambda: "agent (explorer)" in tab.reason.text(), timeout=3000)
        assert not tab.line.isEnabled() and not tab.send_button.isEnabled()
    finally:
        ticker.stop()
        agent.release()


def test_input_off_when_the_adapter_has_no_way_to_the_board(qtbot, wire, console):
    wire.adapter.cli_path = "none (no board)"
    tab = console.cli_tab
    console.take_control()     # the Info that says so comes within a second
    qtbot.waitUntil(lambda: console.controller.holds_control, timeout=3000)
    qtbot.waitUntil(lambda: tab.reason.text().endswith("command line: no board."), timeout=3000)
    assert not tab.line.isEnabled()
    assert "no way to it now" in tab.header.text()


def test_the_transcript_is_bounded(qtbot, console):
    tab = console.cli_tab
    for i in range(cli_tab.MAX_LINES + 50):
        tab._show_output(cli_relay.Output(f"line {i}", False, "", 0))
    lines = tab.lines()
    assert len(lines) == cli_tab.MAX_LINES
    assert lines[-1] == f"line {cli_tab.MAX_LINES + 49}" and lines[0] == "line 50"

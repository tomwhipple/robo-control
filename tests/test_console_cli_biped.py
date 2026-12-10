"""The console's Command line tab through the REAL bipedd (built against this checkout, as tests/test_launch_biped.py
builds it) and the biped's link twin on the board's UART0 (link/link_twin.py --pty: a pseudo-terminal, no serial
port; its stand-in CLI knows `tether`): a person takes control, types `tether`, and the board's answer scrolls in the
pane (robo-control#133).

It needs the biped's checkout to have robo/robot.json and a bipedd with the `cli` topic (biped-robot PR 400); without
either it skips, saying which."""
import os
import subprocess
import sys
import uuid

import pytest
from PyQt6.QtCore import Qt

from robo import bus, robot_lock
from robo.console.settings import Settings
from robo.console.usb_scan import UsbScanner
from robo.console.window import ConsoleWindow
from robo.controller import RobotDescription
from robo.testing import procs
from robo.testing.fake_pad import FakePadBackend
from robo.testing.wire import free_port
from test_launch_biped import BIPED, DESCRIPTION, build_bipedd, wait_until

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytestmark = [
    pytest.mark.timeout(240),
    pytest.mark.skipif(not DESCRIPTION.exists(),
                       reason=f"the biped checkout {BIPED} has no robo/robot.json, so no bipedd to start "
                              "(ROBO_ROBOT_PATH_BIPED=<checkout> names one that has it)"),
]


@pytest.fixture
def stack(tmp_path, monkeypatch):
    """The link twin on a pseudo-terminal and bipedd on it, on a namespace and loopback port of their own."""
    build_bipedd()
    bipedd = robot_lock.build_dir("biped") / "bipedd" / "bipedd"
    uart = tmp_path / "board.pty"
    ready = tmp_path / "twin.ready"
    port = free_port()
    ns = "t_cli_biped_" + uuid.uuid4().hex[:8]
    conf = tmp_path / "biped.conf"
    conf.write_text("")
    (tmp_path / "run").mkdir()
    twin_log = open(tmp_path / "twin.log", "wb")
    d_log = open(tmp_path / "bipedd.log", "wb")
    twin = procs.popen([sys.executable, str(BIPED / "link" / "link_twin.py"), "--pty", str(uart), "--power",
                        "--quiet", "--ready-file", str(ready)], cwd=BIPED, stdout=twin_log, stderr=subprocess.STDOUT)
    d = None
    try:
        wait_until(lambda: ready.exists() or twin.poll() is not None, 20, "the twin's ready file")
        assert twin.poll() is None, (tmp_path / "twin.log").read_text()[-2000:]
        env = dict(os.environ, ROBO_NS=ns, ROBO_ZENOH_SCOUTING="0", ROBO_ZENOH_LISTEN=f"tcp/127.0.0.1:{port}",
                   BIPED_CONF=str(conf), RUNTIME_DIRECTORY=str(tmp_path / "run"))
        env.pop("ROBO_ZENOH_CONNECT", None)
        d = procs.popen([str(bipedd), "--board-uart", str(uart), "--robot-id", "biped", "--simulated",
                         "--description-commit", "test"], env=env, stdout=subprocess.DEVNULL, stderr=d_log)
        monkeypatch.setenv("ROBO_NS", ns)
        monkeypatch.setenv("ROBO_ZENOH_SCOUTING", "0")
        monkeypatch.setenv("ROBO_ZENOH_CONNECT", f"tcp/127.0.0.1:{port}")
        monkeypatch.setenv("ROBO_ZENOH_LISTEN", "tcp/127.0.0.1:0")
        monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path / "cfg"))
        yield d, tmp_path / "bipedd.log"
    finally:
        if d is not None:
            procs.stop(d)
        procs.stop(twin)
        twin_log.close()
        d_log.close()


def test_typed_tether_gets_its_reply_in_the_pane(qtbot, stack, tmp_path):
    d, log = stack
    desc = RobotDescription.load(DESCRIPTION)
    b = bus.Bus()
    win = ConsoleWindow(desc, b, label="cli pane test", pad_backend=FakePadBackend(),
                        settings=Settings("biped", tmp_path / "cfg"), usb_scanner=UsbScanner(enabled=False))
    try:
        win.show()
        try:
            qtbot.waitUntil(lambda: win._info is not None or d.poll() is not None, timeout=30000)
        except Exception:
            raise AssertionError(f"no Info from bipedd: {log.read_text()[-2000:]}") from None
        assert d.poll() is None, log.read_text()[-2000:]
        if "cli" not in win._info.limits:
            pytest.skip(f"the biped's bipedd in {BIPED} has no `cli` topic (biped-robot PR 400 is not in that checkout)")
        assert win._info.limits["cli"] == "uart", dict(win._info.limits)
        tab = win.cli_tab
        qtbot.waitUntil(lambda: win.tabs.indexOf(tab) >= 0, timeout=3000)
        win.tabs.setCurrentWidget(tab)
        assert "over the board's header UART" in tab.header.text()
        qtbot.waitUntil(lambda: tab.reason.text().startswith("Nobody holds control"), timeout=5000)
        assert not tab.line.isEnabled()

        win.take_control()
        qtbot.waitUntil(lambda: win.controller.holds_control, timeout=5000)
        qtbot.waitUntil(tab.line.isEnabled, timeout=3000)
        # The board beacons once it has a commander: until then bipedd refuses a line (NO_LINK).
        qtbot.waitUntil(lambda: win._state is not None and win._state.mode == "BENCH", timeout=15000)
        tab.line.setFocus()
        qtbot.keyClicks(tab.line, "tether")
        qtbot.keyClick(tab.line, Qt.Key.Key_Return)
        try:
            qtbot.waitUntil(lambda: any(t.startswith("tether: commander yes") for t in tab.lines()), timeout=10000)
        except Exception:
            raise AssertionError(f"no reply in the pane: {tab.lines()}; bipedd: {log.read_text()[-2000:]}") from None
        lines = tab.lines()
        i = lines.index("> tether")
        assert lines.count("> tether") == 1, lines
        assert any(t.startswith("tether: commander yes") for t in lines[i + 1:]), lines

        # A stop latches: the input goes off and says why.
        win.stop("test")
        qtbot.waitUntil(lambda: tab.reason.text().startswith("A stop is latched"), timeout=5000)
        assert not tab.line.isEnabled()
        win.release_control()
        wait_until(lambda: win.controller.control_state.holder_id == "", 5, "the release")
    finally:
        win.shutdown()
        win.close()
        b.close()

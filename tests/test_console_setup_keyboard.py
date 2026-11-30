"""The Setup tab's KEYBOARD panel at the console's minimum window size (#58): the key table and its caption
do not overlap, and every row is in the panel or reachable by scrolling."""
import os

import pytest
from PyQt6.QtCore import QPoint, QRect

from robo.console.settings import Settings
from robo.console.usb_scan import UsbScanner
from robo.console.window import ConsoleWindow
from robo.testing.fake_pad import FakePadBackend
from robo.testing.wire import Wire

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytestmark = pytest.mark.timeout(60)


@pytest.fixture
def minimum_console(qtbot, monkeypatch, tmp_path):
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path / "cfg"))
    wire = Wire(monkeypatch).start()
    win = ConsoleWindow(wire.description, wire.bus(), label="test console", pad_backend=FakePadBackend(),
                        settings=Settings("rover", tmp_path / "cfg"), usb_scanner=UsbScanner(enabled=False))
    win.show()
    win.tabs.setCurrentWidget(win.setup_tab)
    win.resize(win.minimumSize())
    qtbot.waitUntil(lambda: win.size() == win.minimumSize(), timeout=3000)
    qtbot.wait(100)
    yield win
    win.shutdown()
    win.deleteLater()
    wire.close()


def _rect_in(widget, ancestor) -> QRect:
    return QRect(widget.mapTo(ancestor, QPoint(0, 0)), widget.size())


def test_keyboard_table_and_caption_do_not_overlap_at_the_minimum_size(minimum_console):
    tab = minimum_console.setup_tab
    if os.environ.get("SHOT58"):
        tab.grab().save(os.environ["SHOT58"])
    panel, table, caption = tab.keys_panel, tab.keys_table, tab.keys_caption
    assert minimum_console.size() == minimum_console.minimumSize()
    cap = _rect_in(caption, tab)
    box = _rect_in(table, tab)
    assert not cap.intersects(box), f"caption {cap} is drawn over the table {box}"
    pan = _rect_in(panel, tab)
    assert pan.contains(cap), f"caption {cap} leaves the panel {pan}"
    # every row is wholly visible in the table's viewport, or the table scrolls to reach it
    vp = table.viewport()
    last = table.rowCount() - 1
    row_h = table.rowViewportPosition(last) + table.rowHeight(last)
    scrollable = table.verticalScrollBar().maximum() > 0
    assert row_h <= vp.height() or scrollable, "the last row is cut off with no way to reach it"
    assert pan.contains(box), f"table {box} leaves the panel {pan}"
    for r in range(table.rowCount()):
        row = QRect(0, table.rowViewportPosition(r), vp.width(), table.rowHeight(r))
        row = row.intersected(vp.rect()).translated(vp.mapTo(tab, QPoint(0, 0)))   # the part in view
        assert not cap.intersects(row), f"row {r} runs under the caption"


def test_nothing_in_the_right_column_is_squeezed_below_its_minimum(minimum_console):
    tab = minimum_console.setup_tab
    for w in (tab.connection, tab.keys_panel):
        assert w.height() >= w.minimumSizeHint().height(), f"{w.__class__.__name__} is squeezed: {w.height()} < {w.minimumSizeHint().height()}"

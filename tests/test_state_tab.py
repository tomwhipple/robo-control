"""The current-state tables keep their column headers still while a reading changes."""
from __future__ import annotations

import os

import robo_v1_pb2 as pb
from robo.console.tabs.state import StateTab
from tests.test_schematic import description, state

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")


def _geometry(tab: StateTab):
    out = []
    for t in (tab.actuators, tab.sensors):
        hh = t.horizontalHeader()
        out.append([(hh.sectionPosition(c), hh.sectionSize(c)) for c in range(t.columnCount())])
    return out


def test_column_headers_do_not_move_when_range_flips_between_a_number_and_no_echo(qtbot):
    tab = StateTab(description())
    qtbot.addWidget(tab)
    tab.resize(1200, 700)
    tab.show()
    qtbot.wait(50)
    seen = []
    for cm in (None, 123.0, None, 8.0, 400.0, None):
        tab.show_state(state(0, cm))
        qtbot.wait(20)
        seen.append(_geometry(tab))
    assert all(g == seen[0] for g in seen[1:])


def test_no_name_is_elided_at_the_default_size(qtbot):
    tab = StateTab(description())
    qtbot.addWidget(tab)
    tab.resize(1200, 700)
    tab.show()
    qtbot.wait(50)
    for t in (tab.actuators, tab.sensors):
        fm = t.fontMetrics()
        for r in range(t.rowCount()):
            text = t.item(r, 0).text()
            assert fm.horizontalAdvance(text) + 8 <= t.columnWidth(0), text

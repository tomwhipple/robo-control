"""A Map tab is freed the moment its last name goes, never later by the cyclic garbage collector.

The failure (gates of 2026-12-11, two of three on one morning): "RuntimeError: wrapped C/C++ object of type MapCanvas has been
deleted" out of `MapCanvas.paintEvent`, then "Fatal Python error: Segmentation fault", in pytest-qt's `_process_events` after a
test. Cause: connecting a lambda that captures `self` to a signal of a child widget of `self` makes a reference cycle (PyQt keeps
the lambda alive on the sender), so a test's tab outlived the test, with its paint still queued. The cyclic collector then freed
it at whatever allocation next crossed its threshold, which in a paint that builds thousands of points is inside the paint:
the canvas's C++ object went while `paintEvent` was running, and the rest of the paint drew on a dead widget. It depends on timing
(when the collector happens to run), so most gates passed. The tab now connects bound methods, which hold no reference to it.
"""
from __future__ import annotations

import gc
import os
import weakref

import pytest
from PyQt6.QtWidgets import QApplication

import robo_v1_pb2 as pb
from robo.console.tabs.map import MapTab
from robo.testing.slam_fake import FakeSlam
from tests.test_schematic import description

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytestmark = pytest.mark.timeout(120)
T0 = 1_700_000_000_000_000_000


def make(feed: bool = False) -> MapTab:
    t = MapTab(description(range_on="pan", range_sensor_x_m=0.02, pan_zero_deg=0, mast_x_m=0.08))
    t.resize(900, 600)
    t.show()
    if feed:
        for _, msg, _ in FakeSlam(robot="rover").messages(12.0, T0):
            {pb.PoseEstimate: t.show_pose, pb.MapTiles: t.show_tiles, pb.MapStations: t.show_stations,
             pb.Keyframe: t.show_keyframe, pb.MapObjects: t.show_objects}[type(msg)](msg)
        t.show_status(pb.MapStatus(map_id="room-1", explore_state=pb.EXPLORE_EXPLORING, home_phase="approach", home_map=True))
    return t


@pytest.fixture
def no_collector():
    """With the cyclic collector off, only reference counting can free anything: what is alive afterwards is in a cycle."""
    gc.collect()
    gc.disable()
    try:
        yield
    finally:
        gc.enable()


@pytest.mark.parametrize("fed", [False, True])
def test_a_tab_is_freed_when_its_last_name_goes(qtbot, no_collector, fed):
    t = make(fed)
    alive = weakref.ref(t)
    canvas = weakref.ref(t.canvas)
    del t
    assert alive() is None and canvas() is None, "the tab is in a reference cycle: only the cyclic collector will free it"


def test_a_collection_in_the_middle_of_a_paint_never_finds_a_tab_to_free(qtbot):
    """What the gates did by chance: a tab dropped with its paint queued, and the collector running during that paint (30 rounds)."""
    app = QApplication.instance()
    old = gc.get_threshold()
    try:
        for _ in range(30):
            t = make(True)
            for k in range(1500):                          # a long path: the paint allocates thousands of objects
                t.show_pose(pb.PoseEstimate(map_id="room-1", map_pose=pb.Pose2D(x_m=0.06 * k % 3.0, y_m=0.06 * (k // 50)),
                                            state=pb.POSE_TRACKING))
            t.canvas.update()
            del t
            gc.set_threshold(50)
            app.processEvents()
            gc.set_threshold(*old)
    finally:
        gc.set_threshold(*old)

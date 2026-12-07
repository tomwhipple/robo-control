"""The Setup tab's pad hint, the USB listing parser, the pad drawing and its settings."""
import os

import pytest
from PyQt6.QtCore import QRectF
from PyQt6.QtGui import QImage

from robo.console.gamepad import FACE_CAPS, LABEL_SETS, PadSnapshot, axis_labels, button_labels
from robo.console.pad_view import GEOMETRY, H, LAYOUTS, LEGEND_Y, W, PadView, body_path
from robo.console.settings import Settings
from robo.console.usb_scan import (HINT_TEXT, UsbDevice, UsbScanner, pad_hint, parse_ioreg,
                                   unreadable_controllers)

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

IOREG_WITH_XINPUT = """+-o Root  <class IORegistryEntry, id 0x100000100, retain 44>
  +-o AppleT8142USBXHCI@02000000  <class AppleT8142USBXHCI, id 0x1000004db, registered, matched, active>
  | +-o USB2.0 Hub@02100000  <class IOUSBHostDevice, id 0x101467b0b, registered, matched, active>
  | | |   {
  | | |     "bDeviceClass" = 9
  | | |     "USB Product Name" = "USB2.0 Hub"
  | | |     "idVendor" = 8457
  | | |     "idProduct" = 10263
  | | |   }
  | | +-o Controller@02113000  <class IOUSBHostDevice, id 0x101f11f4c, registered, matched, active>
  | | |   {
  | | |     "idProduct" = 654
  | | |     "bDeviceClass" = 255
  | | |     "USB Product Name" = "Controller"
  | | |     "idVendor" = 1118
  | | |   }
  | | +-o Controller@02113000  <class IOUSBHostInterface, id 0x101f11f5d, registered, matched, active>
  | | |   {
  | | |     "bInterfaceClass" = 255
  | | |   }
"""
IOREG_WITHOUT = """+-o Root  <class IORegistryEntry, id 0x100000100, retain 44>
  | +-o Anker USB-C Hub Device@02150000  <class IOUSBHostDevice, id 0x101467c47, registered, matched>
  |       "bDeviceClass" = 17
  |       "USB Product Name" = "Anker USB-C Hub Device"
  |       "idVendor" = 10522
  |       "idProduct" = 33669
  | +-o mWave@02111000  <class IOUSBHostDevice, id 0x101467b48, registered, matched>
  |       "idProduct" = 4097
  |       "bDeviceClass" = 239
  |       "USB Product Name" = "mWave"
  |       "idVendor" = 10730
"""


def test_parse_ioreg_finds_the_xinput_pad():
    devs = parse_ioreg(IOREG_WITH_XINPUT)
    assert UsbDevice(0x045E, 0x028E, "Controller", 255) in devs
    assert len(devs) == 2                              # the interface node is not a device
    assert unreadable_controllers(devs) == [UsbDevice(0x045E, 0x028E, "Controller", 255)]


def test_parse_ioreg_without_a_pad():
    devs = parse_ioreg(IOREG_WITHOUT)
    assert [d.name for d in devs] == ["Anker USB-C Hub Device", "mWave"]
    assert unreadable_controllers(devs) == []
    assert parse_ioreg("") == []


@pytest.mark.parametrize("dev,expected", [
    (UsbDevice(0x045E, 0x0719, "Xbox 360 Wireless Receiver", 255), True),
    (UsbDevice(0x045E, 0x0291, "Receiver", 255), True),
    (UsbDevice(0x1234, 1, "Some Gamepad", 255), True),
    (UsbDevice(0x1234, 1, "Some Gamepad", 0), False),         # not vendor-specific
    (UsbDevice(0x1234, 1, "Camera", 255), False),
])
def test_unreadable_identities(dev, expected):
    assert bool(unreadable_controllers([dev])) is expected


def test_hint_only_when_unreadable_device_and_no_sdl_pad():
    devs = parse_ioreg(IOREG_WITH_XINPUT)
    assert pad_hint(devs, 0) == HINT_TEXT
    assert pad_hint(devs, 1) is None
    assert pad_hint(parse_ioreg(IOREG_WITHOUT), 0) is None


def test_scanner_runs_a_command_and_parses_it(qtbot, tmp_path):
    out = tmp_path / "listing.txt"
    out.write_text(IOREG_WITH_XINPUT)
    scanner = UsbScanner(program="/bin/cat", args=[str(out)])
    with qtbot.waitSignal(scanner.scanned, timeout=3000) as sig:
        scanner.scan()
    assert UsbDevice(0x045E, 0x028E, "Controller", 255) in sig.args[0]
    missing = UsbScanner(program="/nonexistent/ioreg")
    missing.scan()                                            # tolerated: no signal, no exception
    qtbot.wait(200)
    assert missing.devices == []
    assert not UsbScanner(enabled=False).available


def test_setup_tab_shows_hint_and_explicit_empty_state(qtbot, tmp_path, monkeypatch, request):
    from robo.console.pad_binding import PadBinding
    from robo.console.gamepad import PadMapping
    from robo.console.tabs.setup import SetupTab
    from robo.controller import Controller, RobotDescription
    from robo.testing.fake_adapter import DEFAULT_DESCRIPTION
    from robo.testing.fake_pad import FakePad, FakePadBackend
    from robo import bus as busmod

    monkeypatch.setenv("ROBO_ZENOH_SCOUTING", "0")
    desc = RobotDescription.load(DEFAULT_DESCRIPTION)
    backend = FakePadBackend()
    binding = PadBinding(backend, Settings("rover", tmp_path), "rover", lock_dir=tmp_path)
    bus = busmod.Bus()
    request.addfinalizer(bus.close)       # an open session's subscriber threads keep Python from exiting
    tab = SetupTab(binding, PadMapping(), 0.6, Controller(bus, desc, subscribe=False),
                   usb_scanner=UsbScanner(enabled=False))
    qtbot.addWidget(tab)
    tab.show()
    tab.refresh_pads()
    assert not tab.hint.isVisible()
    assert tab.pad_list.item(0).text() == "No game controller detected."
    tab.set_usb_devices(parse_ioreg(IOREG_WITH_XINPUT))
    tab.refresh_pads()
    assert tab.hint.isVisible() and "Xbox 360 (XInput)" in tab.hint.label.text()
    backend.plug(FakePad("p1", "Test Pad"))
    tab.refresh_pads()
    assert not tab.hint.isVisible()
    assert tab.pad_list.item(0).text().startswith("Test Pad")


# -- the pad drawing ---------------------------------------------------------------------------------
@pytest.mark.parametrize("layout", list(LAYOUTS))
@pytest.mark.parametrize("labels", list(LABEL_SETS))
def test_pad_view_paints_in_every_look(qtbot, layout, labels):
    v = PadView(layout, labels)
    qtbot.addWidget(v)
    v.resize(400, 260)
    v.highlight = {"rightshoulder": "#3ddc84", "b": "#ff5555"}
    v.role_names = {"rightshoulder": "pan", "b": "STOP"}
    v.show_snapshot(PadSnapshot({"leftx": 0.5, "lefty": -1.0, "rightx": 0, "righty": 0,
                                 "lefttrigger": 0.7, "righttrigger": 1.0}, {"a": True, "leftstick": True}))
    img = QImage(400, 260, QImage.Format.Format_ARGB32)
    v.render(img)
    assert not img.isNull()


def test_a_paint_with_nothing_to_paint_on_draws_nothing(qtbot):
    v = PadView()
    qtbot.addWidget(v)
    v.paintEvent(None)         # called by hand, outside a paint: the painter never becomes active (#103)


def test_pressed_button_is_drawn_where_its_position_is_in_both_layouts(qtbot):
    for layout in LAYOUTS:
        v = PadView(layout, "xbox")
        qtbot.addWidget(v)
        v.resize(700, v.height())
        k = min(v.width() / W, v.height() / H)
        ox, oy = (v.width() - W * k) / 2, (v.height() - H * k) / 2
        rects = v.button_rects()
        before = QImage(v.size(), QImage.Format.Format_ARGB32)
        v.render(before)
        for name in ("a", "b", "x", "y", "dpleft", "start", "leftshoulder", "guide"):
            v.show_snapshot(PadSnapshot({}, {name: True}))
            img = QImage(v.size(), QImage.Format.Format_ARGB32)
            v.render(img)
            r = rects[name]
            xs = range(int(ox + r.left() * k), int(ox + r.right() * k))
            ys = range(int(oy + r.top() * k), int(oy + r.bottom() * k))
            changed = sum(img.pixel(x, y) != before.pixel(x, y) for x in xs for y in ys)
            assert changed > 0.3 * len(xs) * len(ys), (layout, name)
            others = [n for n in ("a", "b", "x", "y") if n != name and n in rects]
            for o in others:
                c = rects[o].center()
                px, py = int(ox + c.x() * k), int(oy + c.y() * k)
                assert img.pixel(px, py) == before.pixel(px, py), (layout, name, o)
    xbox, sym = PadView("xbox"), PadView("symmetric")
    qtbot.addWidget(xbox)               # owned by the test run, not left to Python's collector
    qtbot.addWidget(sym)
    assert xbox.button_rects()["a"] != sym.button_rects()["a"]          # same SDL name, different place
    assert GEOMETRY["xbox"]["leftstick"][1] < GEOMETRY["xbox"]["dpad"][1]   # left stick above the d-pad
    sym_g = GEOMETRY["symmetric"]
    assert sym_g["leftstick"][1] == sym_g["rightstick"][1] > sym_g["dpad"][1]  # sticks side by side, low


@pytest.mark.parametrize("layout", list(LAYOUTS))
def test_controls_sit_on_the_body_and_the_drawing_fits(qtbot, layout):
    body = body_path(layout)
    frame = QRectF(0, 0, W, LEGEND_Y)
    assert frame.contains(body.boundingRect())
    v = PadView(layout)
    qtbot.addWidget(v)
    rects = v.button_rects()
    for name, r in rects.items():
        assert frame.contains(r), name
        if name not in ("leftshoulder", "rightshoulder"):           # the bumpers sit on the top edge
            assert body.contains(r), name
    for w, h in ((W, v.minimumHeight()), (700, 330)):               # squeezed, and as the Setup tab sizes it
        v.resize(w, h)
        assert min(w / W, h / H) >= 0.84, (w, h)                    # never drawn smaller than 85 %
        img = QImage(w, h, QImage.Format.Format_ARGB32)
        v.render(img)
        assert not img.isNull()


def test_labels_are_text_only():
    assert button_labels("xbox")["b"] == "east face (B)"
    assert button_labels("nintendo")["b"] == "east face (A)"
    assert button_labels("playstation")["b"] == "east face (○)"
    assert FACE_CAPS["nintendo"]["a"] == "B" and axis_labels("nintendo")["lefttrigger"].endswith("(ZL)")


def test_look_settings_round_trip_and_relabel_the_dropdowns(qtbot, tmp_path, monkeypatch):
    from robo.console.window import ConsoleWindow
    from robo.testing.fake_adapter import DEFAULT_DESCRIPTION
    from robo.testing.fake_pad import FakePadBackend
    from robo.controller import Controller, RobotDescription
    from robo import bus as busmod

    # Its own namespace, off the network: closing the window publishes Stop.
    monkeypatch.setenv("ROBO_NS", "t_pad_look")
    monkeypatch.setenv("ROBO_ZENOH_SCOUTING", "0")
    monkeypatch.delenv("ROBO_ZENOH_CONNECT", raising=False)
    desc = RobotDescription.load(DEFAULT_DESCRIPTION)
    settings = Settings("rover", tmp_path)
    bus = busmod.Bus()
    win = ConsoleWindow(desc, bus, pad_backend=FakePadBackend(), settings=settings,
                        usb_scanner=UsbScanner(enabled=False))
    qtbot.addWidget(win)
    try:
        tab = win.setup_tab
        assert (tab.pad_view.layout_name, tab.pad_view.labels) == ("xbox", "xbox")
        assert tab.combos["stop"].currentText() == "east face (B)"
        tab.layout_pick.setCurrentIndex(tab.layout_pick.findData("symmetric"))
        tab.labels_pick.setCurrentIndex(tab.labels_pick.findData("nintendo"))
        assert tab.combos["stop"].currentText() == "east face (A)"
        assert tab.combos["stop"].currentData() == "b"            # mapping is positional and unchanged
        assert win.mapping.stop == "b"
        again = Settings("rover", tmp_path)
        assert (again.get("pad_layout"), again.get("pad_labels")) == ("symmetric", "nintendo")
    finally:
        win.shutdown()
        bus.close()

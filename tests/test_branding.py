"""The application icon and name: loaded from the SVG resource and shared by every window."""
import os

from PyQt6.QtCore import QSize
from PyQt6.QtWidgets import QApplication, QWidget

from robo.console import branding

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")


def test_icon_resource_exists_and_renders():
    app = QApplication.instance() or QApplication([])
    assert branding.ICON_PATH.is_file()
    icon = branding.icon()
    assert not icon.isNull()
    for size in (16, 32, 256):
        pm = icon.pixmap(QSize(size, size))
        assert not pm.isNull() and pm.width() > 0
        assert pm.toImage().pixelColor(size // 2, size // 2).alpha() > 0  # drawn, not blank
    assert app is not None


def test_apply_sets_application_icon_and_name_for_every_window():
    app = QApplication.instance() or QApplication([])
    branding.apply(app)
    assert not app.windowIcon().isNull()
    assert app.applicationName() == branding.APP_NAME
    assert not QWidget().windowIcon().isNull()  # a window that sets nothing inherits it


def test_set_process_name_is_harmless_off_macos():
    branding.set_process_name()

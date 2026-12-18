"""The widgets a test registers live until its teardown (tests/conftest.py, `qtbot`)."""
import gc
import weakref

from PyQt6.QtWidgets import QWidget


def test_a_registered_widget_outlives_the_tests_own_reference(qtbot):
    w = QWidget()
    w.itself = w                    # a reference cycle, as the console's tabs have: only the garbage collector frees it
    qtbot.addWidget(w)
    ref = weakref.ref(w)
    del w
    gc.collect()
    assert ref() is not None, "collected while its window may still be painted"

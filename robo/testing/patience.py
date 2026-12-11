"""pytest plugin: the time a test gives the machine is a failure path, never a measurement (robo-control#155).

Gates run beside other gates on the lab server, and a test then takes three or four times as long as alone. A
wait for a condition ends the moment the condition holds, so a long limit costs nothing when all is well; a limit
that is too short fails a test that was only slow. This plugin (tests/conftest.py loads it):

* gives every `qtbot.waitUntil` at least HARD_WAIT_S (the tests pass 1 to 3 s, which is ample alone);
* multiplies every `@pytest.mark.timeout(n)` by PATIENCE (default 4), so a test that is four times slower
  than alone is still inside its own limit. A test that hangs still fails: the limit is only longer.

Tests with a wait of their own say `HARD_WAIT_S` (or HARD_WAIT_MS for Qt) instead of a few seconds: the wait is
for a state to arrive (a line printed, a state published, a link up), and this is how long they give up.
`ROBO_TEST_PATIENCE=1` restores the limits as written.
"""
from __future__ import annotations

import os

import pytest

HARD_WAIT_S = 30.0
HARD_WAIT_MS = int(HARD_WAIT_S * 1000)
PATIENCE = float(os.environ.get("ROBO_TEST_PATIENCE", "4"))


def pytest_configure(config: pytest.Config) -> None:
    try:
        from pytestqt.qtbot import QtBot
    except ImportError:                       # no pytest-qt in this environment: no Qt tests either
        return
    if getattr(QtBot.waitUntil, "_patient", False):
        return
    original = QtBot.waitUntil

    def wait_until(self, callback, *, timeout: int = 5000):
        return original(self, callback, timeout=max(timeout, HARD_WAIT_MS))

    wait_until._patient = True                # type: ignore[attr-defined]
    wait_until.__doc__ = original.__doc__
    QtBot.waitUntil = wait_until              # type: ignore[method-assign]


@pytest.hookimpl(trylast=True)
def pytest_collection_modifyitems(config: pytest.Config, items: list[pytest.Item]) -> None:
    if PATIENCE == 1:
        return
    for item in items:
        marker = item.get_closest_marker("timeout")
        if marker is not None and marker.args and isinstance(marker.args[0], (int, float)):
            item.add_marker(pytest.mark.timeout(marker.args[0] * PATIENCE, **marker.kwargs), append=False)

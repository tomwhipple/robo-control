"""pytest plugin: the run fails if a process it started is still alive when it ends (tests/conftest.py loads it;
elsewhere `-p robo.testing.leakcheck`).

Before any test starts, the run's controller (the xdist controller, or the one process) puts
`ROBO_TEST_RUN=<new id>` in its environment; xdist workers and every process a test starts inherit it. When the
session ends (after xdist's workers are gone) any live process carrying this run's id is reported, killed, and
fails the run. Another run's processes carry another id, so gates running side by side do not trip each other.
"""
from __future__ import annotations

import os
import uuid

import pytest

from robo.testing import procs

GRACE_S = 10.0  # a process mid-exit when the last test ends gets this long


def _is_worker(config: pytest.Config) -> bool:
    return hasattr(config, "workerinput")


def pytest_configure(config: pytest.Config) -> None:
    if not _is_worker(config):
        os.environ[procs.RUN_VAR] = f"{uuid.uuid4().hex[:12]}-{os.getpid()}"


@pytest.hookimpl(wrapper=True)
def pytest_sessionfinish(session: pytest.Session, exitstatus: int):
    result = yield  # every other sessionfinish first: xdist stops its workers there
    if _is_worker(session.config) or procs.RUN_VAR not in os.environ:
        return result
    left = procs.reap(os.environ[procs.RUN_VAR], GRACE_S)
    if left:
        lines = [f"{len(left)} process(es) started by this test run were still alive at its end "
                 f"({procs.RUN_VAR}={os.environ[procs.RUN_VAR]}); killed them:"]
        lines += [f"  pid {pid}: {cmd[:300]}" for pid, cmd in left]
        lines.append("A test must stop everything it starts (robo.testing.procs.popen/stop/run), on failure too.")
        tr = session.config.pluginmanager.get_plugin("terminalreporter")
        if tr is not None:
            tr.ensure_newline()
            tr.write_sep("=", "processes left running", red=True)
            for line in lines:
                tr.write_line(line, red=True)
        else:
            print("\n".join(lines))
        session.exitstatus = pytest.ExitCode.TESTS_FAILED
    return result

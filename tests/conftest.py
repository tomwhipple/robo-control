"""pytest wiring for tests/ (`make pytest` runs them under pytest-xdist: PYTEST_WORKERS).

Nothing a test does may reach the owner's real settings (nor the simulator and console registries kept
there, robo/registry.py), crash records, recordings or temp files:
the defaults below point them at a directory of this process, and a test that wants its own sets
them itself (tmp_path). Ports come from robo.testing.wire.free_port, which draws from a slice of
its own per xdist worker.
"""
import os
import tempfile
from pathlib import Path

import pytest

from robo.testing import slowfirst

# One thread per numeric library in each test process (robo-control#155). Every xdist worker and every process a
# test starts otherwise opens a pool as wide as the machine (32 threads on the lab server: OpenBLAS, OpenCV),
# whose threads spin while they wait: a worker measured 159 threads, and the suite burned 1845 CPU seconds
# where one thread per worker would do it in a third of that. Eight workers already fill their share of the
# machine; wider pools only take cores from the other workers and from the other gates. Set before numpy is imported.
for _var in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS",
             "VECLIB_MAXIMUM_THREADS", "OPENCV_FOR_THREADS_NUM"):
    os.environ.setdefault(_var, "1")
try:
    import cv2
    cv2.setNumThreads(1)
except ImportError:
    pass

_scratch = tempfile.mkdtemp(prefix="robo-pytest-")
os.environ.setdefault("ROBO_CONFIG_DIR", os.path.join(_scratch, "config"))
os.environ.setdefault("ROBO_CRASH_DIR", os.path.join(_scratch, "crashes"))
os.environ.setdefault("ROBO_SESSIONS_DIR", os.path.join(_scratch, "sessions"))
# The operator's approvals for camera pictures (robo/egress.py) are never read by a test: a file of this process, absent.
os.environ["ROBO_IMAGE_EGRESS_APPROVED_FILE"] = os.path.join(_scratch, "config", "image-egress-approved")
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
# The New Connection dialog's multicast discovery stays off the network: tests reach fake adapters by endpoint.
os.environ["ROBO_DISCOVERY"] = "0"
# The console's fallback to the lab server's keyframe mirror stays off the network (http://mira:7453 by default).
os.environ["ROBO_KEYFRAME_MIRROR"] = ""
# A lab server endpoint of the operator's environment is never connected to.
for _var in ("ROBO_LAB_SERVER", "ROBO_DISCOVERY_SCOUTING"):
    os.environ.pop(_var, None)
tempfile.tempdir = os.path.join(_scratch, "tmp")
os.makedirs(tempfile.tempdir, exist_ok=True)
os.environ["TMPDIR"] = tempfile.tempdir


def pytest_unconfigure(config):
    import shutil
    shutil.rmtree(_scratch, ignore_errors=True)



@pytest.fixture
def qtbot(qtbot):
    """pytest-qt's, which also holds the widgets it is given until the test is torn down. pytest-qt itself keeps only weak
    references and paints what is shown after the test function has returned, when the test's own variables are gone: a
    garbage collection during that paint then deleted the tab being painted, and the worker died of a segfault in Qt
    (robo-control#103). Teardown closes the widgets before this lets go of them; one that the
    test itself had Qt delete is let go of then, for teardown cannot close it."""
    kept, add = {}, qtbot.addWidget

    def add_and_keep(widget, **kw) -> None:
        key = id(widget)
        kept[key] = widget
        widget.destroyed.connect(lambda *_: kept.pop(key, None))
        add(widget, **kw)
    qtbot.addWidget = add_and_keep
    yield qtbot
    kept.clear()


# --- pytest-xdist: tests that must share one worker (make pytest: --dist loadgroup) ---
# Test modules whose tests cannot run on two workers at once, by module name. Everything else is
# isolated per test (tmp_path, a private bus namespace on a loopback port of the worker's slice).
# With one process (PYTEST_WORKERS=0) the groups change nothing.
# The modules that start a whole simulated stack (real-time processes: twin, roverd, launcher) are held to at most
# SIM_STACK_LANES at once, by putting them in that many groups, each of which runs on one worker; so pytest adds
# two stacks to the load prepush already carries (wander-test, playback-test and parity-test run theirs alongside),
# however many workers the pure-unit tests have. One lane took 105 s of the suite's 109 (robo-control#155); the
# modules are split so that the two lanes are about as long. Measured on the lab server, alone.
SIM_STACK_LANES = 2
XDIST_GROUPS: dict[str, str] = {"test_labsim": "sim_stack_1", "test_launch": "sim_stack_2",
                                "test_launch_biped": "sim_stack_2", "test_console_cli_biped": "sim_stack_2",
                                "test_agent_sim": "sim_stack_2"}
assert len(set(XDIST_GROUPS.values())) <= SIM_STACK_LANES


# --- pytest-xdist: the slow tests first, longest first (robo/testing/slowfirst.py, docs/gate-cost.md) ---
SLOW_TESTS = Path(__file__).with_name("slow_tests.tsv")


def _key(item) -> str:
    return f"{item.module.__name__.rsplit('.', 1)[-1]}::{getattr(item, 'originalname', None) or item.name}"


# tryfirst: xdist's own modifyitems hook reads the xdist_group markers to tag each nodeid
# "@<group>"; a marker added after it is silently ignored and the group's tests scatter.
@pytest.hookimpl(tryfirst=True)
def pytest_collection_modifyitems(config, items):
    for item in items:
        group = XDIST_GROUPS.get(item.module.__name__.rsplit(".", 1)[-1])
        if group:
            item.add_marker(pytest.mark.xdist_group(group))
    seconds = slowfirst.read(SLOW_TESTS) if hasattr(config, "workerinput") else {}    # one process keeps its order
    if not seconds:
        return
    units: dict[object, tuple[list, list]] = {}
    for item in items:
        marker = item.get_closest_marker("xdist_group")
        name = (marker.args[0] if marker.args else marker.kwargs.get("name")) if marker else None
        keys, members = units.setdefault(("group", name) if name else ("test", item.nodeid), ([], []))
        keys.append(_key(item))
        members.append(item)
    items[:] = slowfirst.slow_first(list(units.values()), seconds)


def pytest_configure(config):
    # The run fails if a process it started outlives it (#66): robo.testing.procs, robo.testing.leakcheck.
    config.pluginmanager.import_plugin("robo.testing.leakcheck")
    # Waits that are failure paths, not measurements: a gate beside other gates runs a test three or four
    # times slower than alone (robo-control#155).
    config.pluginmanager.import_plugin("robo.testing.patience")
    config.addinivalue_line("markers", "wander_sim: slow; the wander behaviour in the real simulated stack "
                                       "(make wander-test, which make prepush runs)")
    config.addinivalue_line("markers", "sim_parity: slow; a new rover simulator from the lab service is driven, seen and mapped "
                                       "(make parity-test, which make prepush runs)")
    config.addinivalue_line("markers", "playback_sim: slow; a driven session replayed in the real simulated stack "
                                       "(make playback-test, which make prepush runs)")

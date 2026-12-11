"""pytest wiring for tests/ (`make pytest` runs them under pytest-xdist: PYTEST_WORKERS).

Nothing a test does may reach the owner's real settings (nor the simulator and console registries kept
there, robo/registry.py), crash records, recordings or temp files:
the defaults below point them at a directory of this process, and a test that wants its own sets
them itself (tmp_path). Ports come from robo.testing.wire.free_port, which draws from a slice of
its own per xdist worker.
"""
import os
import tempfile

import pytest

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


# --- pytest-xdist: tests that must share one worker (make pytest: --dist loadgroup) ---
# Test modules whose tests cannot run on two workers at once, by module name. Everything else is
# isolated per test (tmp_path, a private bus namespace on a loopback port of the worker's slice).
# With one process (PYTEST_WORKERS=0) the groups change nothing.
# The modules that start the rover's whole simulated stack take turns, so pytest adds one stack at a time
# to the load prepush already carries (wander-test and playback-test run theirs alongside).
XDIST_GROUPS: dict[str, str] = {"test_launch": "sim_stack", "test_launch_biped": "sim_stack",
                                "test_console_cli_biped": "sim_stack",
                                "test_agent_sim": "sim_stack", "test_labsim": "sim_stack"}


# tryfirst: xdist's own modifyitems hook reads the xdist_group markers to tag each nodeid
# "@<group>"; a marker added after it is silently ignored and the group's tests scatter.
@pytest.hookimpl(tryfirst=True)
def pytest_collection_modifyitems(config, items):
    for item in items:
        group = XDIST_GROUPS.get(item.module.__name__.rsplit(".", 1)[-1])
        if group:
            item.add_marker(pytest.mark.xdist_group(group))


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

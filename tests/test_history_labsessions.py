"""The History tab lists the lab server's sessions beside this machine's and opens them (docs/console.md#history).

Against the real session service (robo.labsessions.service.Service) on a private bus (`Lab` of
test_labsessions.py: a test namespace, a loopback port, scouting off). Asserted: the table's rows, the
progress bar, the error label, what the launcher seam is asked to open, and the bytes that land in the cache.
Rerun is never started: the tab's `_command` is replaced by a recorder.
"""
import json
import os
import shutil
import socket
import subprocess
import sys
import time
from pathlib import Path

import pytest

import robo_v1_pb2 as pb
from robo import bus
from robo.labsessions import PARTIAL, human_size
from robo.logger.synth import T0_NS, write_demo_session
from robo.testing import procs
from robo.testing.wire import free_port
from test_labsessions import MiB, Lab, add_video, disk_bytes

pytestmark = pytest.mark.timeout(120)
REPO = Path(__file__).resolve().parents[1]
LAB_HOST = "labhost"


class Desc:
    id = "rover"
    name = "Rover"


def t0(k: int) -> int:
    return T0_NS + k * 100 * 10**9


@pytest.fixture
def lab(monkeypatch, tmp_path):
    lab = Lab(monkeypatch, tmp_path)
    lab.service.host = LAB_HOST
    yield lab
    lab.close()


class Launches:
    """The tab's launcher seam: records what it is asked to open and runs a process that exits at once."""

    def __init__(self, tab) -> None:
        self.calls: list[tuple[str, ...]] = []
        tab._command = self.command

    def command(self, *args: str) -> list[str]:
        self.calls.append(args)
        return [sys.executable, "-c", "pass"]


def make_tab(qtbot, the_bus, tmp_path, *, cache, env=None, local=None, owned=True):
    from robo.console.tabs.history import HistoryTab
    local = local or tmp_path / "local"
    local.mkdir(exist_ok=True)
    tab = HistoryTab(Desc(), the_bus, sessions_dir=local, config_base=tmp_path / "config",
                     lab_env={} if env is None else env, lab_cache_dir=cache)
    if owned:
        qtbot.addWidget(tab)
    tab.show()
    return tab


def rows(tab) -> dict[str, dict[str, str]]:
    from robo.console.tabs.history import HEADERS
    return {r.session_id: {h: tab.table.item(i, c).text() for c, h in enumerate(HEADERS)}
            for i, r in enumerate(tab._rows)}


def wait_for(qtbot, tab, pred, timeout_s: float = 20.0) -> None:
    """Refresh until pred() holds (the tab lists the lab server's sessions on a worker at each refresh)."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if pred():
            return
        tab.refresh()
        qtbot.wait(150)
    raise AssertionError(f"{tab.lab_label.text()!r} {rows(tab)}")


def select(tab, session_id: str) -> None:
    (i,) = [i for i, r in enumerate(tab._rows) if r.session_id == session_id]
    tab.table.selectRow(i)


def test_the_lab_servers_sessions_are_listed_beside_this_machines(qtbot, lab, tmp_path):
    from robo.console.tabs.history import THIS_MACHINE
    cached = write_demo_session(lab.dir, robot="rover", seconds=4, t0_ns=t0(1))
    video = write_demo_session(lab.dir, robot="rover", seconds=3, t0_ns=t0(2))
    add_video(video, "lab", "emeet", 1, 2 * MiB + 77)
    recording = write_demo_session(lab.dir, robot="rover", seconds=2, t0_ns=t0(3))
    both = write_demo_session(lab.dir, robot="rover", seconds=2, t0_ns=t0(4))
    write_demo_session(lab.dir, robot="other", seconds=2, t0_ns=t0(5))
    local = tmp_path / "local"
    local_only = write_demo_session(local, robot="rover", seconds=2, t0_ns=t0(6))
    shutil.copytree(both, local / both.name)
    lab.client.fetch(cached.name)
    pub = bus.Bus(connect=[lab.endpoint], scouting=False, listen=["tcp/127.0.0.1:0"])
    tab = make_tab(qtbot, lab.client_bus, tmp_path, cache=lab.cache, local=local)
    try:
        def recording_listed() -> bool:
            pub.publish(bus.session_key("state"), pb.SessionState(
                recording=True, session_id=recording.name, service=True, host=LAB_HOST, pid=7,
                sessions_dir=str(lab.dir)))
            return rows(tab).get(recording.name, {}).get("Status") == "recording"
        wait_for(qtbot, tab, recording_listed)
        r = rows(tab)
        assert list(r) == [local_only.name, both.name, recording.name, video.name, cached.name]   # newest first
        assert r[local_only.name]["Where"] == r[both.name]["Where"] == THIS_MACHINE
        assert r[both.name]["Size"] == human_size(disk_bytes(local / both.name))
        for s in (cached, video, recording):
            assert r[s.name]["Where"] == LAB_HOST
            assert r[s.name]["Size"] == human_size(disk_bytes(s))
        assert r[video.name]["Video"] == human_size(disk_bytes(video / "video")) == "2.1 MB"
        assert r[cached.name]["Video"] == "—" and r[cached.name]["Status"] == "cached"
        assert r[video.name]["Status"] == "" and r[both.name]["Status"] == ""
        assert f"Lab server {LAB_HOST}: 4 sessions in {lab.dir}" in tab.lab_label.text()   # "other"'s is not listed
        assert "this window's bus" in tab.lab_label.text()
        assert not tab.error.isVisible()

        # "Open with video" is offered for a lab session that has video only
        select(tab, video.name)
        assert tab.video_btn.isVisibleTo(tab) and tab.video_btn.isEnabled()
        assert tab.video_btn.text() == "Open with video (2.1 MB)"
        for sid in (cached.name, both.name, local_only.name):
            select(tab, sid)
            assert not tab.video_btn.isVisibleTo(tab) and tab.open_btn.isEnabled()
    finally:
        tab.shutdown()
        pub.close()


def test_no_session_service_means_this_machines_sessions_only(qtbot, monkeypatch, tmp_path):
    monkeypatch.setenv("ROBO_NS", f"t_hls_{free_port()}")
    own = bus.Bus(connect=[], scouting=False, listen=["tcp/127.0.0.1:0"])
    write_demo_session(tmp_path / "local", robot="rover", seconds=2)
    tab = make_tab(qtbot, own, tmp_path, cache=tmp_path / "cache")
    try:
        wait_for(qtbot, tab, lambda: "No lab session service" in tab.lab_label.text())
        assert len(rows(tab)) == 1 and not tab.error.isVisible() and tab.error.text() == ""
        assert "this machine's sessions only" in tab.lab_label.text()
    finally:
        tab.shutdown()
        own.close()


def test_open_fetches_the_session_then_opens_the_copy(qtbot, lab, tmp_path):
    s = write_demo_session(lab.dir, robot="rover", seconds=3, t0_ns=t0(1))
    add_video(s, "lab", "emeet", 1, MiB)
    tab = make_tab(qtbot, lab.client_bus, tmp_path, cache=lab.cache)
    launches = Launches(tab)
    try:
        wait_for(qtbot, tab, lambda: s.name in rows(tab))
        select(tab, s.name)
        tab.open_btn.click()
        qtbot.waitUntil(lambda: bool(launches.calls), timeout=20000)
        path = lab.cache / lab.ns / s.name
        assert launches.calls == [("--session", str(path))]
        assert (path / "bus.mcap").read_bytes() == (s / "bus.mcap").read_bytes()
        assert not (path / "video").exists(), "opened without its video"
        assert tab.progress.value() == 1000 and not tab.progress.isVisibleTo(tab) and not tab.error.isVisible()
        wait_for(qtbot, tab, lambda: rows(tab)[s.name]["Status"] == "cached")
    finally:
        tab.shutdown()


def test_progress_cancel_and_a_resumed_fetch_with_video(qtbot, lab, tmp_path):
    s = write_demo_session(lab.dir, robot="rover", seconds=3, t0_ns=t0(1))
    mjpg = add_video(s, "lab", "emeet", 1, 24 * MiB)[0]

    def slow(req, rep):
        if req.action == pb.LabSessionsRequest.READ:
            time.sleep(0.3)
        return rep
    lab.tamper = slow
    tab = make_tab(qtbot, lab.client_bus, tmp_path, cache=lab.cache)
    launches = Launches(tab)
    try:
        wait_for(qtbot, tab, lambda: s.name in rows(tab))
        select(tab, s.name)
        tab.video_btn.click()
        qtbot.waitUntil(lambda: 0 < tab.progress.value() < 1000 and ".mjpg" in tab.fetch_label.text(), timeout=20000)
        assert tab.progress.isVisibleTo(tab) and " of " in tab.progress.format()
        assert not tab.open_btn.isEnabled() and not tab.video_btn.isEnabled() and tab.cancel_btn.isEnabled()
        tab.open_selected()                     # one fetch at a time: ignored
        tab.cancel_btn.click()
        qtbot.waitUntil(lambda: "cancelled" in tab.fetch_label.text(), timeout=20000)
        assert "Open resumes it" in tab.fetch_label.text() and not tab.error.isVisible()
        assert launches.calls == [] and tab.open_btn.isEnabled() and not tab.cancel_btn.isVisibleTo(tab)
        part = lab.cache / lab.ns / s.name / "video" / (mjpg.name + PARTIAL)
        have = part.stat().st_size
        assert 0 < have < mjpg.stat().st_size

        lab.tamper = None
        lab.reads.clear()
        tab.video_btn.click()
        qtbot.waitUntil(lambda: bool(launches.calls), timeout=30000)
        path = lab.cache / lab.ns / s.name
        assert launches.calls == [("--session", str(path))]
        assert (path / "video" / mjpg.name).read_bytes() == mjpg.read_bytes()
        assert min(o for p, o, _n in lab.reads if p.endswith(".mjpg")) == have, "resumed where it stopped"
        assert tab.progress.value() == 1000
    finally:
        tab.shutdown()


def test_a_failing_fetch_shows_the_services_words(qtbot, lab, tmp_path):
    s = write_demo_session(lab.dir, robot="rover", seconds=2, t0_ns=t0(1))

    def refuse(req, rep):
        if req.action == pb.LabSessionsRequest.FILES:
            return pb.LabSessionsReply(ok=False, error="the disk is on fire", host=LAB_HOST)
        return rep
    tab = make_tab(qtbot, lab.client_bus, tmp_path, cache=lab.cache)
    launches = Launches(tab)
    try:
        wait_for(qtbot, tab, lambda: s.name in rows(tab))
        lab.tamper = refuse
        select(tab, s.name)
        tab.open_btn.click()
        qtbot.waitUntil(tab.error.isVisible, timeout=20000)
        assert tab.error.text() == "the disk is on fire"
        assert launches.calls == [] and tab.open_btn.isEnabled()
    finally:
        tab.shutdown()


def test_closing_the_tab_during_a_fetch(qtbot, lab, tmp_path):
    s = write_demo_session(lab.dir, robot="rover", seconds=2, t0_ns=t0(1))
    add_video(s, "lab", "emeet", 1, 16 * MiB)
    lab.tamper = lambda req, rep: (time.sleep(0.3), rep)[1]
    tab = make_tab(qtbot, lab.client_bus, tmp_path, cache=lab.cache, owned=False)   # this test deletes it
    launches = Launches(tab)
    wait_for(qtbot, tab, lambda: s.name in rows(tab))
    select(tab, s.name)
    tab.video_btn.click()
    qtbot.waitUntil(lambda: tab.progress.value() > 0, timeout=20000)
    tab.close()                                 # closeEvent: shutdown
    tab.deleteLater()
    qtbot.wait(2500)                            # the worker sees the cancel and emits into nothing
    assert launches.calls == []
    assert list((lab.cache / lab.ns / s.name).rglob("*" + PARTIAL)), "what it copied stays for the next fetch"


def test_the_lab_server_endpoint_setting_reaches_the_service_without_multicast(qtbot, lab, monkeypatch, tmp_path):
    """The tab's own bus is not linked to the lab: only the setting's endpoint reaches the service."""
    s = write_demo_session(lab.dir, robot="rover", seconds=2, t0_ns=t0(1))
    own = bus.Bus(connect=[], scouting=False, listen=["tcp/127.0.0.1:0"])
    env = {"ROBO_LAB_SERVER": "", "ROBO_DISCOVERY_SCOUTING": "0"}
    tab = make_tab(qtbot, own, tmp_path, cache=lab.cache, env=env)
    launches = Launches(tab)
    try:
        wait_for(qtbot, tab, lambda: "No lab session service" in tab.lab_label.text())
        assert rows(tab) == {}

        env["ROBO_LAB_SERVER"] = lab.endpoint
        wait_for(qtbot, tab, lambda: s.name in rows(tab))
        assert f"at {lab.endpoint} (ROBO_LAB_SERVER)" in tab.lab_label.text()
        assert "multicast" not in tab.lab_label.text()
        select(tab, s.name)
        tab.open_btn.click()
        qtbot.waitUntil(lambda: bool(launches.calls), timeout=20000)
        assert launches.calls == [("--session", str(lab.cache / lab.ns / s.name))]

        # this machine's saved setting, when the environment does not set one
        del env["ROBO_LAB_SERVER"]
        (tmp_path / "config").mkdir(exist_ok=True)
        (tmp_path / "config" / "console.json").write_text(json.dumps({"lab_server": "tcp/127.0.0.1:1"}))
        wait_for(qtbot, tab, lambda: "No lab session service answers at tcp/127.0.0.1:1 (saved setting)"
                 in tab.lab_label.text())
        assert rows(tab) == {}
        (tmp_path / "config" / "console.json").write_text(json.dumps({"lab_server": lab.endpoint}))
        wait_for(qtbot, tab, lambda: s.name in rows(tab) and "(saved setting)" in tab.lab_label.text())
    finally:
        tab.shutdown()
        own.close()


def test_one_lab_server_endpoint_reaches_both_services_only_when_they_are_linked(qtbot, monkeypatch, tmp_path):
    """The session service and the simulator service as processes, scouting off. A console linked to the simulator
    service alone hears the session service when the two services are linked (Zenoh gossip gives it the session
    service's address; peers do not relay); when they are not, the setting needs both endpoints."""
    ns = f"t_hls_{free_port()}"
    monkeypatch.setenv("ROBO_NS", ns)
    sessions = tmp_path / "lab"
    s = write_demo_session(sessions, robot="rover", seconds=2)
    ses_ep, linked_ep, alone_ep = (f"tcp/127.0.0.1:{free_port()}" for _ in range(3))
    env = {k: v for k, v in os.environ.items() if not k.startswith("ROBO_ZENOH_")}
    env.update(ROBO_NS=ns, ROBO_ZENOH_SCOUTING="0", PYTHONPATH=f"{REPO}:{REPO}/build/gen/py",
               ROBO_CONFIG_DIR=str(tmp_path / "svc-config"))
    sim_args = ["--max", "1", "--loopback", "--no-build", "--no-logger", "--run-root", str(tmp_path)]
    logs = {name: tmp_path / f"{name}.log" for name in ("sessions", "linked", "alone")}
    started = [
        procs.popen([sys.executable, "-m", "robo.labsessions.service", "--dir", str(sessions)],
                    env={**env, "ROBO_ZENOH_LISTEN": ses_ep}, cwd=REPO, stdout=logs["sessions"].open("w"),
                    stderr=subprocess.STDOUT),
        procs.popen([sys.executable, "-m", "robo.labsim.service", *sim_args],
                    env={**env, "ROBO_ZENOH_LISTEN": linked_ep, "ROBO_ZENOH_CONNECT": ses_ep}, cwd=REPO,
                    stdout=logs["linked"].open("w"), stderr=subprocess.STDOUT),
        procs.popen([sys.executable, "-m", "robo.labsim.service", *sim_args],
                    env={**env, "ROBO_ZENOH_LISTEN": alone_ep}, cwd=REPO, stdout=logs["alone"].open("w"),
                    stderr=subprocess.STDOUT),
    ]
    own = bus.Bus(connect=[], scouting=False, listen=["tcp/127.0.0.1:0"])
    lab_env = {"ROBO_LAB_SERVER": linked_ep, "ROBO_DISCOVERY_SCOUTING": "0"}
    tab = make_tab(qtbot, own, tmp_path, cache=tmp_path / "cache", env=lab_env)
    try:
        try:
            wait_for(qtbot, tab, lambda: s.name in rows(tab), timeout_s=40)
        except AssertionError as err:
            # robo-control#155: failed once in 9 gates, the services' side unseen. Say what each was doing.
            said = {name: (p.poll(), log.read_text(errors="replace")[-1500:])
                    for (name, log), p in zip(logs.items(), started)}
            raise AssertionError(f"{err}; sessions {ses_ep}, linked {linked_ep}, alone {alone_ep}; "
                                 f"(exit code or None, output) {said}") from None
        assert rows(tab)[s.name]["Where"] == socket.gethostname()

        lab_env["ROBO_LAB_SERVER"] = alone_ep
        wait_for(qtbot, tab, lambda: f"No lab session service answers at {alone_ep}" in tab.lab_label.text())
        assert rows(tab) == {}

        lab_env["ROBO_LAB_SERVER"] = f"{alone_ep},{ses_ep}"
        wait_for(qtbot, tab, lambda: s.name in rows(tab))
    finally:
        tab.shutdown()
        own.close()
        for p in started:
            procs.stop(p)

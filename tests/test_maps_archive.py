"""The map archive (robo/maps, robo-control#137): the archiver on the fake mapper's messages and on recorded sessions,
the store, the pictures, compare, the import of the rover's own format, the HTTP side and the commands."""
import json
import math
import os
import struct
import threading
import time
import urllib.request
import zlib
from pathlib import Path

import cv2
import numpy as np
import pytest
from PIL import Image

import robo_v1_pb2 as pb
from robo import bus as robo_bus
from robo.maps import __main__ as maps_main
from robo.maps import catalog, compare, grid, importer, render
from robo.maps.archiver import RUN_SILENT_S, SAVED_WAIT_S, Archiver, edit_dict, keyframe_message
from robo.maps.grid import Layer
from robo.maps.replay import replay
from robo.maps.server import Server
from robo.maps.service import Follower
from robo.maps.store import Archive
from robo.testing.slam_fake import FakeSlam
from robo.testing.wire import Wire

pytestmark = pytest.mark.timeout(120)

ROOT = Path(__file__).resolve().parent.parent
T0 = 1_796_900_000_000_000_000
S = 1_000_000_000


# ------------------------------------------------------------------------------------------------ scripts of messages
def status_msg(map_id, state, run_t=0.0, end=pb.END_NONE, path=0.0, name="", director=pb.DIRECTOR_EXTERNAL, **kw):
    return pb.MapStatus(map_id=map_id, map_name=name, explore_state=state, end_reason=end, explore_time_s=run_t,
                        path_m=path, director=director, frontiers_known=True, frontiers_left=kw.pop("frontiers", 3), **kw)


def statuses(robot, map_id, seconds, run, end=pb.END_DONE, name="", t_shift=0.0):
    """MapStatus once a second: idle, EXPLORING from run[0] to run[1] (explore time and path rising), then ENDED."""
    out = []
    for i in range(int(seconds)):
        t = float(i)
        if t < run[0]:
            m = status_msg(map_id, pb.EXPLORE_IDLE, name=name)
        elif t < run[1]:
            m = status_msg(map_id, pb.EXPLORE_EXPLORING, run_t=t - run[0], path=0.3 * (t - run[0]), name=name)
        else:
            m = status_msg(map_id, pb.EXPLORE_ENDED, run_t=run[1] - run[0], end=end, path=0.3 * (run[1] - run[0]),
                           name=name, frontiers=0, end_text="done")
        out.append((robo_bus.map_status_key(robot), m, T0 + int((t + t_shift) * S)))
    return out


def context(robot="rover", sid="20261210-120000Z-lab", seconds=40, map_id="room-1"):
    """What the real lab publishes around a run: the logger's state every second, the adapter's info every 2 s, the
    director's state every 5 s."""
    st = pb.SessionState(recording=True, session_id=sid, path=f"/home/claw/lab-sessions/robo/{sid}", service=True,
                         host="mira", pid=7, sessions_dir="/home/claw/lab-sessions/robo")
    info = pb.Info(robot_id=robot, kind="diff_drive", adapter_version="roverd 0.1.0", description_commit="abc1234",
                   firmware_version="2.2.0")
    ds = pb.DirectorState(director="qwen4@mac", model="qwen4", goal="look for the crate", goal_source=pb.GOAL_SOURCE_CONSOLE,
                          map_id=map_id, hints=[pb.DirectorHint(text="check the corner", sender="tw")])
    out = []
    for i in range(int(seconds)):
        out.append((robo_bus.session_key("state"), st, T0 + i * S))
        if i % 2 == 0:
            out.append((robo_bus.robot_key(robot, "info"), info, T0 + i * S))
        if i % 5 == 0:
            out.append((robo_bus.robot_key(robot, "map/director"), ds, T0 + i * S))
    return out


def scenario(robot="rover", map_id="room-1", seconds=40, run=(1.0, 37.0), end=pb.END_DONE, full_period_s=60.0, name=""):
    slam = FakeSlam(robot, map_id=map_id)
    msgs = slam.messages(seconds, T0, full_period_s=full_period_s)
    msgs += statuses(robot, map_id, seconds, run, end, name)
    msgs += context(robot, seconds=seconds, map_id=map_id)
    return sorted(msgs, key=lambda m: m[2]), slam


def feed(arc, script):
    for key, msg, t in script:
        arc.feed(key, msg, t)


@pytest.fixture
def arch(tmp_path):
    return Archive(tmp_path / "archive")


# ------------------------------------------------------------------------------------------------ the archiver
def test_a_run_gives_one_index_line_and_a_run_end_snapshot_with_a_picture(arch):
    script, slam = scenario()
    arc = Archiver(arch, "robo")
    feed(arc, script)
    arc.finish()
    (line,) = arch.runs("rover")
    assert line["end_reason"] == "DONE" and line["complete"] and not line["joined_late"] and not line["imported"]
    assert line["robot"] == "rover" and line["map_id"] == "room-1" and line["namespace"] == "robo" and line["run"] == 1
    assert line["start_ns"] == T0 + 1 * S and line["end_ns"] == T0 + 37 * S and line["duration_s"] == 36.0
    assert line["path_m"] == pytest.approx(10.8) and line["frontiers_left"] == 0
    assert line["stations"] == len(slam.stations) == 7 and line["objects"] == len(slam.objects) >= 2
    a = line["area"]
    assert a["free_m2"] > 1 and a["occupied_m2"] > 0.1 and a["known_m2"] == pytest.approx(a["free_m2"] + a["occupied_m2"], abs=0.01)
    assert 0 < a["unknown_border_m2"] < a["free_m2"]
    d = line["director"]
    assert d["mode"] == "external" and d["goal"] == "look for the crate" and d["goal_source"] == "console"
    assert d["hints"] == ["check the corner"] and d["model"] == "qwen4"
    assert line["build"]["adapter_version"] == "roverd 0.1.0" and line["build"]["description_commit"] == "abc1234"
    assert line["lab_session"]["id"] == "20261210-120000Z-lab" and line["lab_session"]["from_ns"] == line["start_ns"]
    assert line["pose_end"]["state"] in ("TRACKING", "SLIPPING") and line["pose_end"]["map_revision"] > 0
    snaps = arch.snapshots("rover", "room-1")
    run_end = [s for s in snaps if s["kind"] == "run_end"]
    assert len(run_end) == 1 and run_end[0]["seq"] == line["snapshot"] and run_end[0]["png"]
    assert arch.snap_path("rover", "room-1", line["snapshot"], "png").read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"
    meta, layers = arch.read_snapshot("rover", "room-1", line["snapshot"])
    assert set(layers) >= {"occupancy", "stuck", "surface_gain"} and meta["revision"] == line["revision"]
    assert len(meta["stations"]) == 7 and len(meta["objects"]) == line["objects"] and meta["labeller"] == "fake-labeller"
    assert meta["lab_session"] == "20261210-120000Z-lab" and meta["stats"]["known_m2"] == a["known_m2"]
    # the grid is the mapper's: every cell it published, assembled
    mirror_cells = grid.stats(layers, 0.05)
    assert mirror_cells["occupied_m2"] == a["occupied_m2"]


def test_a_kept_edit_names_the_split_it_took_back():
    rec = pb.ObjectEditRecord(sender="c", edit_id=5, kind=pb.OBJECT_EDIT_UNDO_SPLIT, object_ids=[1, 3], undo_split_id=7)
    assert edit_dict(rec)["undo_split_id"] == 7 and edit_dict(rec)["kind"] == "OBJECT_EDIT_UNDO_SPLIT"
    assert "undo_split_id" not in edit_dict(pb.ObjectEditRecord(sender="c", edit_id=6, kind=pb.OBJECT_EDIT_COMBINE))


def test_interval_snapshots_come_while_the_map_changes_and_not_when_it_does_not(arch):
    script, _ = scenario()
    arc = Archiver(arch, "robo", interval_s=8.0)
    feed(arc, script)
    arc.tick(T0 + 400 * S)
    arc.tick(T0 + 800 * S)                    # nothing changed in all that time: no more snapshots
    arc.finish()
    kinds = [s["kind"] for s in arch.snapshots("rover", "room-1")]
    assert kinds.count("interval") >= 3 and kinds.count("run_end") == 1
    revs = [s["revision"] for s in arch.snapshots("rover", "room-1") if s["kind"] == "interval"]
    assert revs == sorted(revs) and len(revs) == len(set(revs)), "an interval snapshot only when something changed"
    assert not any(s["png"] for s in arch.snapshots("rover", "room-1") if s["kind"] == "interval")


def test_thinning_keeps_run_end_and_the_newest_and_one_an_hour(arch):
    layers = {"occupancy": Layer(np.full((4, 4), -5, np.int8), 0, 0, {"unknown_raw": 0, "scale": 0.1})}
    for i in range(30):                        # 30 interval snapshots, 5 minutes apart: 2.5 hours
        arch.write_snapshot("rover", "m1", {"kind": "interval", "time_ns": T0 + i * 300 * S}, layers)
    arch.write_snapshot("rover", "m1", {"kind": "run_end", "time_ns": T0 + 10 * S}, layers)
    gone = arch.thin("rover", "m1")
    left = arch.snapshots("rover", "m1")
    assert len(gone) == 30 - 8 - 3 and len([s for s in left if s["kind"] == "interval"]) == 8 + 3
    assert [s["kind"] for s in left].count("run_end") == 1
    assert {s["seq"] for s in left if s["kind"] == "interval"} >= set(range(23, 31)), "the newest eight stay"
    assert arch.next_seq("rover", "m1") == 32, "a thinned number is not reused"
    assert not arch.snap_path("rover", "m1", gone[0], "npz").exists()


def test_orphans_of_a_crash_are_cleaned_and_a_snapshot_exists_only_with_its_json(arch):
    layers = {"occupancy": Layer(np.full((4, 4), -5, np.int8), 0, 0, {"unknown_raw": 0})}
    arch.write_snapshot("rover", "m1", {"kind": "interval", "time_ns": T0}, layers)
    d = arch.map_dir("rover", "m1")
    (d / "snap-0002.npz").write_bytes(b"half")
    (d / "snap-0003.json.tmp").write_text("{")
    old = time.time() - 3600
    for p in ("snap-0002.npz", "snap-0003.json.tmp"):
        os.utime(d / p, (old, old))
    assert arch.seqs("rover", "m1") == [1]
    arch.clean_orphans()
    assert sorted(p.name for p in d.iterdir()) == [".snap.lock", "snap-0001.json", "snap-0001.npz"]


def test_joining_late_waits_for_a_full_map_and_says_what_it_missed(arch):
    script, _ = scenario(full_period_s=15.0)
    arc = Archiver(arch, "robo")
    late = [m for m in script if m[2] >= T0 + 12 * S]        # the archiver starts 12 s into the run
    feed(arc, late)
    arc.finish()
    (line,) = arch.runs("rover")
    assert line["joined_late"] and line["start_ns"] == pytest.approx(T0 + 1 * S, abs=1.5 * S), \
        "the start is taken back from the run's own clock"
    assert line["area"] is not None and line["area"]["known_m2"] > 1, "the full map at 15 s completed the grid"
    assert line["end_reason"] == "DONE" and line["path_m"] == pytest.approx(10.8)


def test_a_run_that_ends_before_any_full_map_has_a_line_without_area(arch):
    script, _ = scenario(full_period_s=1000.0)
    arc = Archiver(arch, "robo")
    feed(arc, [m for m in script if m[2] >= T0 + 12 * S and not (m[0].endswith("map/tiles") and m[1].full)])
    arc.finish()
    (line,) = arch.runs("rover")
    assert line["area"] is None and line["snapshot"] is None and line["joined_late"]
    assert arch.snapshots("rover", "room-1") == [], "nothing is written for a grid that was never whole"
    assert arc.health()["no_grid"] == 1


def test_a_restart_of_the_archive_resumes_the_open_run(arch):
    script, _ = scenario()
    first = [m for m in script if m[2] < T0 + 20 * S]
    rest = [m for m in script if m[2] >= T0 + 20 * S]
    a1 = Archiver(arch, "robo")
    feed(a1, first)
    a1.finish()                                     # a clean stop in the middle of the run
    assert arch.runs("rover") == []
    assert arch.read_state("rover")["run"]["start_ns"] == T0 + 1 * S
    a2 = Archiver(arch, "robo")
    feed(a2, rest)
    a2.finish()
    (line,) = arch.runs("rover")
    assert line["archive_restarts"] == 1 and line["start_ns"] == T0 + 1 * S and not line["joined_late"]
    assert line["end_reason"] == "DONE" and line["director"]["goal"] == "look for the crate"
    assert arch.read_state("rover")["run"] is None


def test_a_run_that_ended_while_the_archive_was_down_is_closed_as_lost(arch):
    script, _ = scenario()
    a1 = Archiver(arch, "robo")
    feed(a1, [m for m in script if m[2] < T0 + 20 * S])
    a1.finish()
    a2 = Archiver(arch, "robo")
    ended = statuses("rover", "room-1", 60, (1.0, 37.0))[45]            # the mapper is idle or ended by now
    a2.feed(*ended)
    (line,) = arch.runs("rover")
    assert line["end_reason"] == "ARCHIVE_DOWN" and line["complete"] is False
    assert line["end_ns"] <= T0 + 20 * S, "the end is the last time it was seen running"


def test_a_wifi_gap_is_one_run_and_a_long_silence_closes_it(arch):
    script, _ = scenario()
    gap = [m for m in script if not (T0 + 12 * S <= m[2] < T0 + 30 * S) or m[0].endswith("info")]
    arc = Archiver(arch, "robo")
    feed(arc, gap)
    arc.finish()
    assert [r["end_reason"] for r in arch.runs("rover")] == ["DONE"], "18 s without a message does not end a run"
    arch2 = Archive(arch.root.parent / "other")
    arc = Archiver(arch2, "robo")
    feed(arc, [m for m in script if m[2] < T0 + 12 * S])
    arc.tick(T0 + int((12 + RUN_SILENT_S + 20) * S))
    arc.tick(T0 + int((12 + RUN_SILENT_S + 30) * S))
    (line,) = arch2.runs("rover")
    assert line["end_reason"] == "SILENT" and line["complete"] is False
    assert line["end_ns"] <= T0 + 12 * S


def test_the_mapper_restarting_mid_run_ends_the_run_and_the_same_map_goes_on(arch):
    script, _ = scenario(run=(1.0, 37.0))
    keep = [m for m in script if not m[0].endswith("map/status")]
    key = robo_bus.map_status_key("rover")
    # run 1 from 1 s; the mapper restarts at 20 s (IDLE, the same map id continued); run 2 from 30 s to 36 s
    st = [(key, status_msg("room-1", pb.EXPLORE_EXPLORING, run_t=i - 1.0, path=i * 0.3), T0 + i * S) for i in range(1, 20)]
    st += [(key, status_msg("room-1", pb.EXPLORE_IDLE), T0 + i * S) for i in range(20, 30)]
    st += [(key, status_msg("room-1", pb.EXPLORE_EXPLORING, run_t=i - 30.0, path=i - 30.0), T0 + i * S) for i in range(30, 36)]
    st += [(key, status_msg("room-1", pb.EXPLORE_ENDED, run_t=6.0, end=pb.END_BLOCKED, path=6.0), T0 + 36 * S)]
    arc = Archiver(arch, "robo")
    feed(arc, sorted(keep + st, key=lambda m: m[2]))
    arc.finish()
    runs = arch.runs("rover")
    assert [r["end_reason"] for r in runs] == ["MAPPER_RESTARTED", "BLOCKED"]
    assert [r["run"] for r in runs] == [1, 2] and {r["map_id"] for r in runs} == {"room-1"}
    assert arch.maps("rover") == ["room-1"]


def test_a_new_map_id_snapshots_the_old_map_and_starts_another(arch):
    a, _ = scenario(map_id="room-1", seconds=40, run=(1.0, 20.0))
    b, _ = scenario(map_id="room-2", seconds=40, run=(1.0, 20.0))
    b = [(k, m, t + 60 * S) for k, m, t in b if not (k.endswith("info") or "session" in k or k.endswith("director"))]
    arc = Archiver(arch, "robo")
    feed(arc, a + b)
    arc.finish()
    assert arch.maps("rover") == ["room-1", "room-2"]
    kinds = [s["kind"] for s in arch.snapshots("rover", "room-1")]
    assert "run_end" in kinds and "new_map" in kinds
    assert [r["map_id"] for r in arch.runs("rover")] == ["room-1", "room-2"]
    assert arch.runs("rover")[1]["run"] == 1, "run numbers count within a map"


def test_leaving_a_map_by_loading_another_is_recorded_as_a_load(arch):
    script, _ = scenario(seconds=15, run=(40.0, 41.0))
    arc = Archiver(arch, "robo")
    feed(arc, script)
    load = status_msg("room-9", pb.EXPLORE_IDLE, reply_kind=pb.MAP_COMMAND_LOAD_MAP, reply_accepted=True)
    arc.feed(robo_bus.map_status_key("rover"), load, T0 + 16 * S)
    assert [s["kind"] for s in arch.snapshots("rover", "room-1")] == ["load"]
    assert arc.counts["errors"] == 0


def test_two_robots_are_kept_apart(arch):
    a, _ = scenario(robot="rover", map_id="room-1")
    b, _ = scenario(robot="rover2", map_id="room-1", run=(2.0, 30.0), end=pb.END_TIME_LIMIT)
    arc = Archiver(arch, "robo")
    feed(arc, sorted(a + b, key=lambda m: m[2]))
    arc.finish()
    assert arch.robots() == ["rover", "rover2"]
    assert arch.runs("rover")[0]["end_reason"] == "DONE" and arch.runs("rover2")[0]["end_reason"] == "TIME_LIMIT"
    assert arch.runs("rover2")[0]["build"]["adapter_version"] == "roverd 0.1.0"
    assert len(arch.runs()) == 2
    only = Archive(arch.root.parent / "only")
    arc = Archiver(only, "robo", robots=frozenset({"rover2"}))
    feed(arc, sorted(a + b, key=lambda m: m[2]))
    arc.finish()
    assert only.robots() == ["rover2"]


def test_names_from_the_bus_that_are_not_plain_never_reach_a_path(arch):
    arc = Archiver(arch, "robo")
    st = status_msg("../../etc", pb.EXPLORE_EXPLORING, run_t=1.0)
    arc.feed(robo_bus.map_status_key("rover"), st, T0)
    arc.feed("robo/robot/ro ver/map/status", status_msg("m", pb.EXPLORE_IDLE), T0)
    arc.finish()
    assert arc.counts["refused_names"] >= 2 and list(arch.root.parent.glob("**/etc")) == []
    assert arch.maps("rover") == []


def test_a_go_home_run_that_parked_on_the_marker_says_the_map_began_at_home(arch):
    script, _ = scenario(run=(1.0, 37.0))
    out = []
    for k, m, t in script:
        if k.endswith("map/status") and isinstance(m, pb.MapStatus):
            m.home_phase = "approach" if m.explore_state == pb.EXPLORE_EXPLORING else "parked"
            m.home_seen, m.home_park_error_m = True, 0.12
        out.append((k, m, t))
    arc = Archiver(arch, "robo")
    feed(arc, out)
    arc.finish()
    (line,) = arch.runs("rover")
    assert line["kind"] == "go_home" and line["began_at_home"] is True and line["home"]["park_error_m"] == 0.12
    assert arch.map_meta("rover", "room-1")["began_at_home"] is True


def test_a_snapshot_keeps_the_newest_trail_the_robot_sent(arch):
    from robo.testing.slam_fake import FakeTrail
    script, _ = scenario(run=(1.0, 37.0))
    tr = FakeTrail()
    for i in range(40):
        tr.add(0.06 * i, 0.0, 0.0, T0 + i * S)
    old, new = tr.message("room-1"), None
    for i in range(40, 60):
        tr.add(0.06 * i, 0.0, 0.0, T0 + i * S)
    new = tr.message("room-1")
    script = sorted(script + [(robo_bus.map_trail_key("rover"), new, T0 + 20 * S),
                              (robo_bus.map_trail_key("rover"), old, T0 + 30 * S)], key=lambda m: m[2])   # the older one arrived last
    arc = Archiver(arch, "robo")
    feed(arc, script)
    arc.finish()
    (line,) = arch.runs("rover")
    meta, _ = arch.read_snapshot("rover", "room-1", line["snapshot"])
    t = meta["trail"]
    assert len(t["x_mm"]) == 60 and t["x_mm"][-1] == new.x_mm[-1] and t["revision"] == new.revision
    assert t["flags"][0] == pb.TRAIL_SEGMENT_START and t["last_stamp_ns"] == T0 + 59 * S and t["stamp_clock"] == "TIME_BASE_UTC"


def test_a_map_nothing_happened_on_is_not_archived(arch):
    from robo import slam
    arc = Archiver(arch, "robo")
    empty = slam.tile_messages("m-empty", 1, 0, [], [slam.layer_spec("occupancy")], full=True)[0]
    arc.feed(robo_bus.map_status_key("rover"), status_msg("m-empty", pb.EXPLORE_IDLE), T0)
    arc.feed(robo_bus.map_tiles_key("rover"), empty, T0)
    arc.tick(T0 + 100 * S)
    arc.finish()
    assert arch.maps("rover") == []


# ------------------------------------------------------------------------------------------------ recorded sessions
def write_session(path: Path, script, ns="robo", raw=True):
    from mcap.writer import Writer
    path.mkdir(parents=True)
    with open(path / "bus.mcap", "wb") as f:
        w = Writer(f)
        w.start()
        chans = {}
        for key, msg, t in script:
            ch = chans.get(key)
            if ch is None:
                ch = chans[key] = w.register_channel(topic=key, message_encoding="raw", schema_id=0)
            w.add_message(ch, log_time=t, data=msg.SerializeToString(), publish_time=t)
        w.finish()
    (path / "manifest.json").write_text(json.dumps({"session_id": path.name, "namespace": ns, "finalized": True}))
    return path


def lines_of(a: Archive):
    skip = ("snapshot",)
    return [{k: v for k, v in r.items() if k not in skip} for r in a.runs()]


def test_a_recorded_session_gives_the_same_archive_as_the_live_messages(tmp_path):
    script, _ = scenario()
    sess = write_session(tmp_path / "20261210-120000Z-lab", script)
    live = Archive(tmp_path / "live")
    arc = Archiver(live, "robo")
    feed(arc, script)
    arc.finish(close_open=True)
    rep = Archive(tmp_path / "rep")
    replay(rep, [sess])
    assert lines_of(rep) == lines_of(live) and len(lines_of(rep)) == 1
    assert [s["kind"] for s in rep.snapshots("rover", "room-1")] == [s["kind"] for s in live.snapshots("rover", "room-1")]


def test_a_run_crossing_two_files_of_a_session_is_one_run_and_a_run_still_open_is_marked(tmp_path):
    script, _ = scenario()
    one = write_session(tmp_path / "s-1", [m for m in script if m[2] < T0 + 25 * S])
    two = write_session(tmp_path / "s-2", [m for m in script if m[2] >= T0 + 25 * S and m[2] < T0 + 30 * S])
    a = Archive(tmp_path / "a")
    replay(a, [one, two])
    (line,) = a.runs()
    assert line["end_reason"] == "OPEN" and line["complete"] is False and line["start_ns"] == T0 + 1 * S
    full = Archive(tmp_path / "b")
    replay(full, [one, write_session(tmp_path / "s-3", [m for m in script if m[2] >= T0 + 25 * S])])
    (line,) = full.runs()
    assert line["end_reason"] == "DONE" and line["complete"]


def two_run_script(map_id="room-1"):
    slam = FakeSlam("rover", map_id=map_id)
    msgs = slam.messages(80, T0, full_period_s=60.0)
    msgs += statuses("rover", map_id, 40, (1.0, 25.0), name="lab-am") + statuses("rover", map_id, 40, (1.0, 25.0), name="lab-am", t_shift=40)
    msgs += context("rover", seconds=80, map_id=map_id)
    return sorted(msgs, key=lambda m: m[2])


def test_a_merge_replay_fills_the_runs_a_live_service_missed_and_touches_nothing_else(tmp_path):
    script = two_run_script()
    sess = write_session(tmp_path / "20261210-120000Z-lab", script)
    live = Archive(tmp_path / "live")
    arc = Archiver(live, "robo")                                    # the service joined after the first run
    feed(arc, [m for m in script if m[2] >= T0 + 38 * S])
    arc.finish()
    (second,) = live.runs("rover")
    assert second["start_ns"] == T0 + 41 * S and second["run"] == 1
    state_before = (live.robot_dir("rover") / "_state.json").read_bytes()
    kept = {p.name: p.read_bytes() for p in live.map_dir("rover", "room-1").iterdir() if p.suffix == ".npz"}
    meta_before = live.map_meta("rover", "room-1")
    replay(live, [sess], merge=True)
    first, second = live.runs("rover")
    assert (first["run"], first["start_ns"]) == (1, T0 + 1 * S) and (second["run"], second["start_ns"]) == (2, T0 + 41 * S)
    assert live.snapshot_meta("rover", "room-1", second["snapshot"])["run"] == 2          # the snapshot follows the number
    assert first["snapshot"] != second["snapshot"] and first["end_reason"] == "DONE" and first["lab_session"]["id"]
    assert (live.robot_dir("rover") / "_state.json").read_bytes() == state_before
    assert all(live.snap_path("rover", "room-1", int(n[5:9]), "npz").read_bytes() == b for n, b in kept.items())
    assert live.map_meta("rover", "room-1") == meta_before
    again = [live.runs("rover"), sorted(p.name for p in live.map_dir("rover", "room-1").iterdir())]
    replay(live, [sess], merge=True)                                # a second merge changes nothing
    assert [live.runs("rover"), sorted(p.name for p in live.map_dir("rover", "room-1").iterdir())] == again


def test_a_merge_replay_leaves_an_imported_maps_metadata_alone(tmp_path):
    script = two_run_script("map-20261210-170000")
    sess = write_session(tmp_path / "20261210-120000Z-lab", script)
    a = Archive(tmp_path / "a")
    src = tmp_path / "maps"
    make_rover_map(src, "map-20261210-170000")
    importer.import_dir(a, src)
    before = a.map_meta("rover", "map-20261210-170000")
    replay(a, [sess], merge=True)
    assert a.map_meta("rover", "map-20261210-170000") == {**before, "map_name": "lab-am"}     # only a blank is filled
    assert before["imported"] is True and before["namespace"] == "imported" and before["began_at_home"] is True
    runs = [r for r in a.runs("rover") if not r["imported"]]
    assert [r["run"] for r in runs] == [1, 2] and len(a.runs("rover")) == 3


def test_importing_a_map_the_bus_already_gave_the_archive_changes_nothing(tmp_path):
    script, _ = scenario(map_id="map-20261210-170000", name="lab-am")
    a = Archive(tmp_path / "a")
    arc = Archiver(a, "robo")
    feed(arc, script)
    arc.finish()
    before = (a.map_meta("rover", "map-20261210-170000"), a.runs("rover"), a.seqs("rover", "map-20261210-170000"))
    src = tmp_path / "maps"
    make_rover_map(src, "map-20261210-170000")
    (res,) = importer.import_dir(a, src)
    assert res["status"] == "exists" and "bus" in res["why"]
    assert (a.map_meta("rover", "map-20261210-170000"), a.runs("rover"), a.seqs("rover", "map-20261210-170000")) == before
    assert before[0]["map_name"] == "lab-am" and before[0]["namespace"] == "robo"


@pytest.mark.skipif(os.environ.get("ROBO_MAPS_REPLAY_REAL") != "1", reason="set ROBO_MAPS_REPLAY_REAL=1 (reads ~/lab-sessions)")
def test_the_real_session_of_the_day_gives_one_entry_per_run():
    root = Path.home() / "lab-sessions" / "robo"
    names = [n for n in os.environ.get("ROBO_MAPS_REPLAY_SESSIONS", "").split(",") if n]
    sessions = [root / n for n in names]
    assert sessions and all((s / "bus.mcap").exists() for s in sessions)
    out = ROOT / "build" / "map-archive-replay" / time.strftime("%Y%m%d-%H%M%S")      # a fresh scratch archive each run
    a = Archive(out)
    replay(a, sessions)
    lines = [r for r in a.runs() if not r["imported"]]
    table = ["map  run  start(UTC)  s  end  path_m  known_m2  stations  objects  frontiers  director  lab session"]
    for r in lines:
        table.append(" ".join(str(x) for x in (r["map_id"], r["run"], r["start_utc"][11:19], round(r["duration_s"]), r["end_reason"],
                                               r["path_m"], (r["area"] or {}).get("known_m2"), r["stations"], r["objects"],
                                               r["frontiers_left"], (r["director"] or {}).get("mode"), r["lab_session"]["id"][-12:])))
    (ROOT / "build" / "map-archive-replay.txt").write_text("\n".join(table) + "\n\n" + catalog.format_list(catalog.map_summaries(a)))
    assert len(lines) >= 5 and all(r["area"] for r in lines if r["end_reason"] not in ("OPEN", "MAP_CHANGED"))
    assert all(r["lab_session"]["id"] for r in lines)
    big = sorted({r["map_id"] for r in lines})
    if len(big) >= 2:                                   # compare the first and last map with a run, as a trial of `compare`
        x, y = compare.load(a, big[0]), compare.load(a, big[-1])
        res = compare.compare(x, y, "auto")
        (ROOT / "build" / "map-archive-compare.png").write_bytes(render.png_bytes(compare.side_by_side(x, y, res)))
        (ROOT / "build" / "map-archive-compare.txt").write_text(compare.format_table(res))


# ------------------------------------------------------------------------------------------------ pictures
def synth_layers(points_m, cell=0.05, wall=40, free=-20, polygon=None):
    """An occupancy layer with `polygon` (metres) filled free and its outline a wall; both turned by `rot`."""
    poly = np.array(polygon, np.float64)
    lo, hi = np.floor(poly.min(axis=0) / cell).astype(int) - 3, np.ceil(poly.max(axis=0) / cell).astype(int) + 3
    arr = np.zeros((hi[1] - lo[1], hi[0] - lo[0]), np.int8)
    px = np.round(poly / cell - lo).astype(np.int32)
    cv2.fillPoly(arr, [px], free)
    cv2.polylines(arr, [px], True, wall, 1)
    return {"occupancy": Layer(arr, int(lo[0]), int(lo[1]), {"unknown_raw": 0, "scale": 0.1})}


L_ROOM = [(0, 0), (6, 0), (6, 2.5), (3, 2.5), (3, 5), (0, 5)]


def turned(poly, deg, shift):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return [(c * x - s * y + shift[0], s * x + c * y + shift[1]) for x, y in poly]


def loaded(label, layers, objects=(), home=None, stations=()):
    meta = {"cell_m": 0.05, "objects": list(objects), "stations": list(stations), "edges": [], "home": {"began_at_home": home},
            "seq": 1, "kind": "run_end", "revision": 5, "time_utc": "2026-12-10T00:00:00.000Z"}
    return compare.load_from("rover", label, meta, layers, [])


def test_the_picture_has_plus_x_down_a_scale_bar_and_the_path_through_the_stations():
    # a wall block 1.0 to 1.2 m along +x, on y = 0; free floor between it and the origin
    arr = np.full((20, 40), -10, np.int8)
    arr[:, 20:24] = 40
    layers = {"occupancy": Layer(arr, 0, -10, {"unknown_raw": 0})}
    meta = {"cell_m": 0.05, "robot": "rover", "map_id": "m", "seq": 3, "kind": "run_end", "revision": 9,
            "time_utc": "2026-12-10T12:00:00.000Z", "stations": [{"id": 1, "x": 0.0, "y": 0.0}, {"id": 2, "x": 0.5, "y": 0.0}],
            "edges": [], "objects": [{"id": 1, "label": "crate", "confidence": 0.9, "x_m": 0.5, "y_m": -0.3, "size_x_m": 0.2,
                                      "size_y_m": 0.2, "yaw_rad": 0.0}], "home": {"began_at_home": True}}
    view = render.View.fit(render.snapshot_bbox(meta, layers), 0.05)
    img = np.asarray(render.render(meta, layers, view=view))
    top = 24                                                # the title strip
    col0, row0 = view.px(0.0, 0.0)
    col_w, row_w = view.px(1.1, 0.0)
    assert row_w > row0 + 20, "+x is down the picture"
    wall = img[top + int(row_w), int(col_w)]
    assert wall.max() < 120, "the wall is dark where +x = 1.1 is"
    col_l, row_l = view.px(0.0, 0.5)
    col_r, _ = view.px(0.0, -0.5)
    assert col_l > col0 > col_r, "+y is to the right"
    assert img.shape[0] == view.size[1] + 24 and img.shape[1] == view.size[0]
    scale = img[top + view.size[1] - 16, 14:14 + int(0.4 * view.s)]
    assert (scale.sum(axis=1) < 200).all(), "the scale bar is drawn along the bottom left"
    pc, pr = view.px(0.5, 0.0)
    blue = img[top + int(pr), int(pc)]
    assert blue[2] > blue[0] + 60, "the path's station dot is blue"


# ------------------------------------------------------------------------------------------------ compare
def test_a_map_agrees_with_itself_and_the_numbers_are_what_the_cells_say():
    a = loaded("A", synth_layers(None, polygon=L_ROOM), home=True)
    res = compare.compare(a, a, "auto")
    assert res["alignment"]["method"] == "home"
    assert res["walls_a_in_b"]["within"] == {"1": 1.0, "2": 1.0, "5": 1.0}
    st = res["a"]["stats"]
    # the L room is 6 x 2.5 + 3 x 2.5 = 22.5 m2 inside its walls, and the outline's cells are walls
    assert st["known_m2"] == pytest.approx(22.5, abs=1.2) and st["occupied_m2"] == pytest.approx(0.05 * 28, abs=0.4)
    assert st["unknown_border_m2"] == 0, "a room closed by walls has no floor next to unknown"
    open_map = {"occupancy": Layer(np.full((10, 20), -8, np.int8), 0, 0, {"unknown_raw": 0})}
    ost = grid.stats(open_map, 0.05)
    assert ost["unknown_border_m2"] == pytest.approx((2 * 20 + 2 * 10 - 4) * 0.0025) and ost["free_m2"] == pytest.approx(0.5)
    text = compare.format_table(res)
    assert "walls" in text and "100%" in text and "objects: 0 in both" in text


def test_the_search_finds_a_turned_and_moved_copy_of_the_same_place():
    a = loaded("A", synth_layers(None, polygon=L_ROOM))
    b = loaded("B", synth_layers(None, polygon=turned(L_ROOM, 25.0, (1.3, -0.7))))
    res = compare.compare(a, b, "auto")
    al = res["alignment"]
    assert al["method"] == "search" and al["confidence"] == "ok"
    assert al["theta_deg"] == pytest.approx(25.0, abs=1.5) and al["tx_m"] == pytest.approx(1.3, abs=0.1) \
        and al["ty_m"] == pytest.approx(-0.7, abs=0.1)
    assert res["walls_a_in_b"]["within"]["2"] > 0.95 and res["walls_b_in_a"]["within"]["2"] > 0.95
    assert res["known_overlap_m2"] > 20


def test_a_symmetric_place_is_reported_as_an_uncertain_fit():
    square = [(0, 0), (4, 0), (4, 4), (0, 4)]
    res = compare.compare(loaded("A", synth_layers(None, polygon=square)), loaded("B", synth_layers(None, polygon=turned(square, 90, (6, 1)))),
                          "search")
    assert res["alignment"]["confidence"] == "low" and "symmetric" in res["alignment"]["note"]


def test_maps_of_different_places_are_flagged_and_walls_outside_the_other_map_are_not_disagreement():
    a = loaded("A", synth_layers(None, polygon=L_ROOM))
    half = synth_layers(None, polygon=[(0, 0), (6, 0), (6, 2.5), (0, 2.5)])        # only the long arm
    res = compare.compare(a, loaded("B", half), "none")
    assert res["walls_a_in_b"]["outside_known"] > 50, "the L's other arm is not in B's known area"
    assert res["walls_a_in_b"]["within"]["1"] > 0.5
    res_h = compare.compare(a, loaded("B", half, home=True), "home")
    assert res_h["alignment"]["confidence"] == "low", "forcing home when A is not known to have begun there is said"


def test_objects_are_matched_by_label_and_place_after_alignment():
    objs_a = [{"label": "crate", "x_m": 1.0, "y_m": 1.0}, {"label": "bin", "x_m": 2.0, "y_m": 0.5}, {"label": "rug", "x_m": 3, "y_m": 1}]
    tr = compare.Transform(math.radians(25), 1.3, -0.7)
    moved = tr.apply(np.array([[o["x_m"], o["y_m"]] for o in objs_a]))
    objs_b = [{"label": "crate", "x_m": moved[0][0] + 0.1, "y_m": moved[0][1]}, {"label": "Bin", "x_m": moved[1][0], "y_m": moved[1][1]},
              {"label": "chair", "x_m": 0.0, "y_m": 0.0}]
    a = loaded("A", synth_layers(None, polygon=L_ROOM), objects=objs_a)
    b = loaded("B", synth_layers(None, polygon=turned(L_ROOM, 25.0, (1.3, -0.7))), objects=objs_b)
    om = compare.compare(a, b, "search")["objects_match"]
    assert sorted(o["label"].lower() for o in om["both"]) == ["bin", "crate"]
    assert [o["label"] for o in om["only_a"]] == ["rug"] and [o["label"] for o in om["only_b"]] == ["chair"]


def test_the_comparison_picture_has_three_panels(arch, tmp_path):
    a = loaded("A", synth_layers(None, polygon=L_ROOM), home=True)
    b = loaded("B", synth_layers(None, polygon=turned(L_ROOM, 4.0, (0.1, 0.0))), home=True)
    res = compare.compare(a, b, "auto")
    img = compare.side_by_side(a, b, res)
    ia, ib = render.render(a.meta | {"robot": "rover", "map_id": "A"}, a.layers), render.render(b.meta | {"robot": "rover", "map_id": "B"}, b.layers)
    assert img.width > ia.width + ib.width and img.height >= max(ia.height, ib.height)
    px = np.asarray(img).reshape(-1, 3)
    assert ((px[:, 0] < 60) & (px[:, 1] > 100) & (px[:, 2] < 90)).any(), "walls both maps have are green in the overlay"
    assert ((px[:, 2] > 180) & (px[:, 0] < 60)).any(), "and the ones only A has are blue"


# ------------------------------------------------------------------------------------------------ import
def store_bytes(tiles: dict, cell_m=0.05, rev=7) -> bytes:
    out = bytearray(importer.MAGIC + struct.pack("<IfIIQ", 1, cell_m, 64, len(tiles), rev))
    for (tx, ty), a in sorted(tiles.items(), key=lambda kv: (kv[0][1], kv[0][0])):
        rec = struct.pack("<iiQ", tx, ty, rev) + a.tobytes()
        out += rec + struct.pack("<I", zlib.crc32(rec))
    out += importer.END_MAGIC + struct.pack("<I", zlib.crc32(bytes(out[:32])))
    return bytes(out)


def manifest_bytes(map_id, stations, home=1, extra="") -> bytes:
    lines = ["rovermap 1", f"map_id {map_id}", "seq 5", "map_revision 321", "saved_wall_ns 1796922300000000000", "clean 1",
             "boot_id abc", "cell_m 0.0500000007", "tiles 2", "last_pose 1.5 0.25 0.1", f"home {home}", "offlimits 1",
             "offrect 1 1.0 1.0 2.0 2.0"]
    for i, (x, y) in enumerate(stations):
        lines.append(f"station {i} {x} {y} 0.5 " + " ".join(["0"] * 9) + f" 100 {1796922060000000000 + i * 10_000_000_000} 2 {2 * i} {2 * i + 1}")
    if len(stations) > 2:
        lines.append("match 0 2 0.1 0.01 0 0 0 0 0")
    lines.append("keyframe 0 0 1.0 0 0 0 1796900000000000000 100 1 500 1 0.0 0.0")
    lines.append(extra + "end")
    body = ("\n".join(lines) + "\n").encode()
    return body + f"crc32 {zlib.crc32(body):08x}\n".encode()


def make_rover_map(root: Path, map_id="map-20261210-170000", home=1, corrupt=False):
    d = root / map_id / "rev-000000005"
    d.mkdir(parents=True)
    occ = np.zeros((64, 64), np.int8)
    occ[10:20, 10:50] = -12
    occ[10, 10:50] = 40
    t2 = np.zeros((64, 64), np.int8)
    t2[0:5, 0:5] = 25
    data = store_bytes({(0, 0): occ, (-1, 0): t2})
    if corrupt:
        data = data[:100] + bytes([data[100] ^ 1]) + data[101:]
    (d / "tiles.rvmap").write_bytes(data)
    (d / "stuck.rvmap").write_bytes(store_bytes({(0, 0): np.eye(64, dtype=np.int8)}))
    (d / "manifest").write_bytes(manifest_bytes(map_id, [(0, 0), (0.5, 0.2), (1.0, 0.3)], home))
    (root / map_id / "objects").mkdir()
    return root / map_id


def test_a_rover_format_map_is_imported_read_only_and_marked_imported(tmp_path, arch):
    src = tmp_path / "maps"
    make_rover_map(src, "map-20261210-170000")
    make_rover_map(src, "map-20261210-180000", home=0)
    make_rover_map(src, "map-20261210-190000", corrupt=True)
    (src / "board-truth").mkdir()
    before = sorted(str(p) for p in src.rglob("*"))
    mtimes = {p: p.stat().st_mtime_ns for p in src.rglob("*")}
    res = importer.import_dir(arch, src)
    assert [r["status"] for r in res] == ["skipped", "imported", "imported", "skipped"]
    assert {r["map_id"]: r["status"] for r in res}["map-20261210-190000"] == "skipped"
    assert sorted(str(p) for p in src.rglob("*")) == before and {p: p.stat().st_mtime_ns for p in src.rglob("*")} == mtimes
    meta, layers = arch.read_snapshot("rover", "map-20261210-170000", 1)
    assert meta["imported"] and meta["kind"] == "imported" and meta["revision"] == 321 and meta["home"]["began_at_home"] is True
    assert set(layers) == {"occupancy", "stuck"} and len(meta["stations"]) == 3
    assert meta["stats"]["known_m2"] > 0.4 and [e["kind"] for e in meta["edges"]] == ["odometry", "odometry", "match"]
    assert meta["off_limits"] == [{"min_x_m": 1.0, "min_y_m": 1.0, "max_x_m": 2.0, "max_y_m": 2.0}]
    assert (layers["occupancy"].x0, layers["occupancy"].y0) == (-64, 0)
    assert arch.map_meta("rover", "map-20261210-180000")["began_at_home"] is False
    (line,) = arch.runs("rover", "map-20261210-170000")
    assert line["imported"] and line["end_reason"] == "IMPORTED" and line["path_m"] is None and line["station_path_m"] > 0.9
    assert line["start_utc"].startswith("2026-12-10T17:00:00") and line["stations"] == 3
    assert arch.snap_path("rover", "map-20261210-170000", 1, "png").exists()
    again = importer.import_dir(arch, src)
    assert sorted(r["status"] for r in again) == ["exists", "exists", "skipped", "skipped"]
    assert len(arch.runs("rover")) == 2
    rows = catalog.map_summaries(arch)
    assert [r["map_id"] for r in rows] == ["map-20261210-170000", "map-20261210-180000"] and rows[0]["imported"]
    assert "~" in catalog.format_list(rows), "an imported map's path is the station path, marked"


@pytest.mark.skipif(not (Path.home() / "rover-data" / "maps").is_dir(), reason="no pulled maps here")
def test_the_maps_pulled_to_the_lab_server_import_without_touching_them(tmp_path):
    src = Path.home() / "rover-data" / "maps"
    names = sorted(p.name for p in src.rglob("*") if p.is_file() and p.name == "manifest")
    stamp = (len(names), max(p.stat().st_mtime_ns for p in src.rglob("manifest")))
    a = Archive(tmp_path / "a")
    res = importer.import_dir(a, src)
    imported = [r for r in res if r["status"] == "imported"]
    assert len(imported) >= 30, [r for r in res if r["status"] != "imported"]
    assert (len(sorted(p.name for p in src.rglob("*") if p.is_file() and p.name == "manifest")),
            max(p.stat().st_mtime_ns for p in src.rglob("manifest"))) == stamp
    out = ROOT / "build"
    out.mkdir(exist_ok=True)
    (out / "map-archive-import.txt").write_text("\n".join(f"{r['map_id']} {r['status']} {r.get('why', '')}" for r in res) + "\n\n" +
                                                catalog.format_list(catalog.map_summaries(a)))


WRITER = """
import sys, time
import numpy as np
from robo.maps.grid import Layer
from robo.maps.store import Archive
root, who, n, start = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), float(sys.argv[4])
a = Archive(root)
while time.time() < start:
    pass
for k in range(n):
    lay = {"occupancy": Layer(np.full((8, 8), who * 1000 + k, np.int32), 0, 0, {"unknown_raw": 0})}
    a.write_snapshot("rover", "room-1", {"kind": "interval", "time_ns": k, "who": who, "k": k}, lay, b"png%d-%d" % (who, k))
"""


def test_two_processes_writing_one_map_never_take_the_same_snapshot_number(tmp_path):
    """The service and an import (`import --revisions`) may write snapshots of one map at once: the number is chosen
    under a lock on the map's lock file, so each snapshot is whole and its own."""
    import subprocess
    import sys
    n, start = 60, time.time() + 1.5
    procs = [subprocess.Popen([sys.executable, "-c", WRITER, str(tmp_path), str(who), str(n), str(start)],
                              env={**os.environ, "PYTHONPATH": os.pathsep.join(sys.path)}) for who in (1, 2)]
    assert [p.wait(timeout=60) for p in procs] == [0, 0]
    a = Archive(tmp_path)
    assert a.seqs("rover", "room-1") == list(range(1, 2 * n + 1))
    got = set()
    for seq in a.seqs("rover", "room-1"):
        meta, layers = a.read_snapshot("rover", "room-1", seq)
        got.add((meta["who"], meta["k"]))
        assert (layers["occupancy"].arr == meta["who"] * 1000 + meta["k"]).all(), seq
        assert a.snap_path("rover", "room-1", seq, "png").read_bytes() == b"png%d-%d" % (meta["who"], meta["k"])
    assert got == {(w, k) for w in (1, 2) for k in range(n)}
    assert not list(a.map_dir("rover", "room-1").glob("*.tmp"))


def test_import_revisions_leaves_the_newest_snapshot_and_reports_a_bad_revision(tmp_path, monkeypatch):
    """Older revisions are `revision_only`: never the map's newest, even later than the bus's last snapshot (the
    service missed the run's end), nor a revision saved after the map's import; a revision that fails is reported
    and the rest go on; `--force` with `--revisions` is refused."""
    src, a = tmp_path / "maps", Archive(tmp_path / "a")
    mid = "map-20261210-170000"
    make_rover_map(src, mid)
    for n in (6, 7, 8):
        (src / mid / f"rev-{n:09d}").mkdir()
        for f in ("tiles.rvmap", "stuck.rvmap"):
            (src / mid / f"rev-{n:09d}" / f).write_bytes((src / mid / "rev-000000005" / f).read_bytes())
        raw = manifest_bytes(mid, [(0, 0), (0.5, 0.2)])
        body = raw[:raw.rfind(b"crc32 ")].replace(b"\nseq 5\n", b"\nseq %d\n" % n)
        (src / mid / f"rev-{n:09d}" / "manifest").write_bytes(body + f"crc32 {zlib.crc32(body):08x}\n".encode())
    # the bus gave the map, and its last snapshot is older than every save
    lay = {"occupancy": Layer(np.full((4, 4), -20, np.int8), 0, 0, dict(importer.SPECS["occupancy"]))}
    a.write_snapshot("rover", mid, {"kind": "run_end", "time_ns": 1, "imported": False}, lay)
    real_render = render.render_png

    def flaky(meta, layers):
        if meta["source"]["rover_revision_dir"] == "rev-000000007":
            raise RuntimeError("drawing failed")
        return real_render(meta, layers)

    monkeypatch.setattr(render, "render_png", flaky)
    res = importer.import_dir(a, src, all_revisions=True)
    assert [(r["revision"], r["status"]) for r in res] == [(5, "imported"), (6, "imported"), (7, "skipped"),
                                                          (8, "imported")]
    assert "RuntimeError: drawing failed" in res[2]["why"]
    assert a.latest_seq("rover", mid) == 1, "the bus's snapshot stays the newest, older though it is"
    assert catalog.map_summaries(a)[0]["last_snapshot"] == 1
    assert all(a.snapshot_meta("rover", mid, s)["revision_only"] for s in (2, 3, 4))
    # a map imported before: a revision saved since is added for the staging, the newest stays the import's
    b = Archive(tmp_path / "b")
    assert importer.import_map(b, src / mid)["status"] == "imported"          # rev-8, the newest
    monkeypatch.setattr(render, "render_png", real_render)
    res = importer.import_revisions(b, src / mid)
    assert [(r["revision"], r["status"]) for r in res] == [(5, "imported"), (6, "imported"), (7, "imported"), (8, "exists")]
    assert b.latest_seq("rover", mid) == 1 and b.latest_seq("rover", mid, ("imported",)) == 1
    with pytest.raises(SystemExit, match="do not go together"):
        maps_main.main(["--archive", str(tmp_path / "c"), "import", str(src), "--revisions", "--force"])
    assert not (tmp_path / "c").exists()


# ------------------------------------------------------------------------------------------------ http and commands
@pytest.fixture
def populated(arch):
    script, _ = scenario()
    arc = Archiver(arch, "robo", interval_s=8.0)
    feed(arc, script)
    arc.finish()
    return arch


@pytest.fixture
def srv(populated):
    s = Server(("127.0.0.1", 0), populated, lambda: {"waiting": 0})
    threading.Thread(target=s.serve_forever, daemon=True).start()
    s.base = f"http://127.0.0.1:{s.server_address[1]}"
    yield s
    s.shutdown()
    s.server_close()


def http(srv, path, method="GET"):
    import http.client
    c = http.client.HTTPConnection("127.0.0.1", srv.server_address[1], timeout=5)
    c.request(method, path)
    r = c.getresponse()
    body = r.read()
    c.close()
    return r.status, dict(r.getheaders()), body


def test_the_http_index_serves_json_and_the_pictures(srv, populated):
    code, _, body = http(srv, "/health")
    assert code == 200 and json.loads(body)["ok"] is True
    code, _, body = http(srv, "/maps.json")
    (m,) = json.loads(body)["maps"]
    assert m["map_id"] == "room-1" and m["runs"] == 1 and m["end_reasons"] == {"DONE": 1} and m["known_m2"] > 1
    code, _, body = http(srv, "/maps/rover/room-1/index.json")
    idx = json.loads(body)
    assert code == 200 and len(idx["runs"]) == 1 and {s["kind"] for s in idx["snapshots"]} >= {"run_end", "interval"}
    run_snap = idx["runs"][0]["snapshot"]
    code, h, body = http(srv, f"/maps/rover/room-1/{run_snap}.png")
    assert code == 200 and h["Content-Type"] == "image/png" and body[:4] == b"\x89PNG"
    interval = next(s["seq"] for s in idx["snapshots"] if s["kind"] == "interval")
    code, _, body = http(srv, f"/maps/rover/room-1/{interval}.png")
    assert code == 200 and Image.open(__import__("io").BytesIO(body)).size[0] > 100, "drawn on the spot"
    assert http(srv, "/maps/rover/room-1/latest.png")[0] == 200
    code, _, body = http(srv, f"/maps/rover/room-1/{run_snap}.json")
    assert json.loads(body)["stations"] and http(srv, f"/maps/rover/room-1/{run_snap}.npz")[2][:2] == b"PK"
    code, _, body = http(srv, "/sessions.jsonl")
    assert len(body.decode().splitlines()) == 1 and json.loads(body.decode().splitlines()[0])["end_reason"] == "DONE"
    assert http(srv, "/sessions.json")[0] == 200
    assert http(srv, "/maps.json", "HEAD")[0] == 200


@pytest.mark.parametrize("path", ["/maps/rover/room-1/../../x.json", "/maps/rover/room-1/1.png?x=1", "/maps/rover/%2e%2e/1.png",
                                  "/maps/rover/room-1/99.png", "/maps/ro/room-1/1.png", "/maps/rover/.hidden/1.png",
                                  "/maps/rover/room-1/", "/", "/maps", "/" + "a" * 300, "/maps/rover/room-1/1.txt"])
def test_the_http_side_refuses_what_is_not_a_known_shape(srv, path):
    assert http(srv, path)[0] in (404, 414)


def test_the_http_side_only_reads(srv):
    for method in ("POST", "PUT", "DELETE"):
        assert http(srv, "/maps.json", method)[0] == 405


def test_the_commands(populated, capsys, tmp_path):
    root = str(populated.root)
    run = lambda *a: maps_main.main(["--archive", root, *a])
    assert run("list") == 0
    out = capsys.readouterr().out
    assert "room-1" in out and "done" in out and "date(UTC)" in out
    assert run("list", "--json") == 0 and json.loads(capsys.readouterr().out)[0]["map_id"] == "room-1"
    assert run("show", "room") == 0
    out = capsys.readouterr().out
    assert "run_end" in out and "interval" in out and "20261210-120000Z-lab" in out and "external" in out
    png = tmp_path / "out.png"
    assert run("render", "room-1", "--out", str(png)) == 0 and png.read_bytes()[:4] == b"\x89PNG"
    assert run("render", "room-1", "--snapshot", "1", "--out", str(png)) == 0
    assert run("annotate", "room-1", "--began-at-home") == 0
    assert populated.map_meta("rover", "room-1")["began_at_home"] is True
    cmp_png = tmp_path / "cmp.png"
    assert run("compare", "room-1@1", "room-1", "--out", str(cmp_png)) == 0
    out = capsys.readouterr().out
    assert "alignment: home" in out and "picture:" in out and cmp_png.exists()
    with pytest.raises(SystemExit):
        run("show", "nope")
    src = tmp_path / "maps"
    make_rover_map(src, "map-20261210-170000")
    make_rover_map(src, "map-20261210-180000")
    assert run("import", str(src)) == 0 and "imported 2" in capsys.readouterr().out
    with pytest.raises(SystemExit, match="more than one"):
        run("compare", "map-2026", "room-1")
    assert run("compare", "map-20261210-17", "map-20261210-18", "--out", str(cmp_png)) == 0


# ------------------------------------------------------------------------------------------------ on the bus
def test_the_service_follows_the_bus_and_archives_a_run(monkeypatch, tmp_path):
    wire = Wire(monkeypatch).start()
    arch = Archive(tmp_path / "live")
    try:
        arc = Archiver(arch, robo_bus.namespace())
        f = Follower(wire.bus(), arc).start()
        pub = wire.bus()
        time.sleep(0.5)
        script, _ = scenario(seconds=40)
        sess = pb.SessionState(recording=True, session_id="live-1", path="/x/live-1", service=True, host="h", pid=1)
        pub.publish(robo_bus.session_key("state"), sess)
        for key, msg, t in script:
            if key.endswith(("/pose", "map/director", "/info", "session/state")):
                continue
            msg.header.Clear()
            pub.publish(key, msg)
            if key.endswith("map/status"):
                time.sleep(0.01)
        deadline = time.time() + 20
        while time.time() < deadline and not arch.runs("rover"):
            time.sleep(0.2)                                     # the worker's own tick closes the run 1.5 s after its end
        f.stop()
        (line,) = arch.runs("rover")
        assert line["map_id"] == "room-1" and line["stations"] == 7
        assert f.health()["dropped"] == 0
    finally:
        wire.close()


def test_the_service_follows_the_trail_topic_and_the_snapshot_keeps_it(monkeypatch, tmp_path):
    """The archiver handled map/trail but the service never subscribed to it (the live archive kept no trails until now)."""
    from robo.maps.service import TOPICS
    from robo.testing.slam_fake import FakeTrail
    assert "map/trail" in TOPICS
    wire = Wire(monkeypatch).start()
    arch = Archive(tmp_path / "live-trail")
    try:
        arc = Archiver(arch, robo_bus.namespace())
        f = Follower(wire.bus(), arc).start()
        pub = wire.bus()
        time.sleep(0.5)
        script, _ = scenario(seconds=40)
        tr = FakeTrail()
        for i in range(30):
            tr.add(0.06 * i, 0.0, 0.0, T0 + i * S)
        trail = tr.message("room-1")
        pub.publish(robo_bus.session_key("state"), pb.SessionState(recording=True, session_id="live-2", path="/x/live-2", service=True, host="h", pid=1))
        for key, msg, t in script:
            if key.endswith(("/pose", "map/director", "/info", "session/state")):
                continue
            msg.header.Clear()
            pub.publish(key, msg)
            if key.endswith("map/status"):
                time.sleep(0.01)
        pub.publish(robo_bus.map_trail_key("rover"), trail)
        deadline = time.time() + 20
        while time.time() < deadline and not arch.runs("rover"):
            time.sleep(0.2)
        f.stop()
        (line,) = arch.runs("rover")
        meta, _ = arch.read_snapshot("rover", "room-1", line["snapshot"])
        assert len(meta["trail"]["x_mm"]) == 30
    finally:
        wire.close()


# ------------------------------------------------------------------------------------------------ the saved map (#137)
def keyframe_msgs(script):
    return [m for m in script if m[0].endswith("/map/keyframe")]


def test_a_maps_keyframe_messages_are_kept_with_it_once_each(arch):
    script, slam = scenario()
    arc = Archiver(arch, "robo")
    feed(arc, script)
    feed(arc, keyframe_msgs(script))                               # announced again (a catch-up, a replay): not again
    arc.finish()
    lines = arch.keyframes("rover", "room-1")
    assert len(slam.keyframes) >= 10 and [x["id"] for x in lines] == [k.id for k in slam.keyframes]
    assert [keyframe_message(x) for x in lines] == slam.keyframes                # the message as it came off the bus
    raw = (arch.map_dir("rover", "room-1") / "keyframes.jsonl").read_text().splitlines()
    assert len(raw) == len(lines)
    assert arc.health()["keyframes"] == len(lines) and arc.health()["keyframes_known"] == len(lines)
    again = Archiver(arch, "robo")                                 # a restarted service knows what the file holds
    feed(again, keyframe_msgs(script))
    again.finish()
    assert len((arch.map_dir("rover", "room-1") / "keyframes.jsonl").read_text().splitlines()) == len(raw)


def test_keyframes_of_a_map_nothing_else_happened_on_are_not_archived(arch):
    script, _ = scenario()
    arc = Archiver(arch, "robo")
    feed(arc, keyframe_msgs(script))
    arc.finish()
    assert arch.maps("rover") == []


def test_keyframes_heard_before_the_first_station_are_written_with_it(arch):
    script, slam = scenario()
    first_station = next(t for k, _, t in script if k.endswith("/map/stations"))
    early = [m for m in keyframe_msgs(script)]
    arc = Archiver(arch, "robo")
    feed(arc, early)                                              # every keyframe first, then the rest
    assert not (arch.root / "rover" / "room-1").exists()
    feed(arc, [m for m in script if not m[0].endswith("/map/keyframe") and m[2] >= first_station])
    arc.finish()
    assert [x["id"] for x in arch.keyframes("rover", "room-1")] == [k.id for k in slam.keyframes]


def test_a_keyframe_line_cut_off_by_a_crash_is_skipped(arch):
    arch.append_keyframes("rover", "room-1", [{"id": 1, "t_ns": 1, "keyframe": {"map_id": "room-1", "id": 1}}])
    with open(arch.map_dir("rover", "room-1") / "keyframes.jsonl", "a") as f:
        f.write('{"id": 2, "t_ns": 2, "keyfr')
    assert [x["id"] for x in arch.keyframes("rover", "room-1")] == [1]


def saved_at(script, t_from_s, revision, name="kitchen"):
    """The script with the mapper reporting a save from t_from_s on (the name too)."""
    out = []
    for key, msg, t in script:
        if key.endswith("/map/status") and t >= T0 + int(t_from_s * S):
            msg = pb.MapStatus.FromString(msg.SerializeToString())
            msg.saved_revision, msg.map_name = revision, name
        out.append((key, msg, t))
    return out


def test_a_save_gives_one_saved_snapshot_of_the_map(arch):
    script, _ = scenario()
    script = saved_at(script, 20, 1)
    arc = Archiver(arch, "robo", interval_s=8.0)
    feed(arc, script)
    arc.finish()
    saved = [s for s in arch.snapshots("rover", "room-1") if s["kind"] == "saved"]
    assert len(saved) == 1                                         # the status repeats the revision: one snapshot
    s = saved[0]
    assert s["saved"] == {"revision": 1, "heard_ns": T0 + 20 * S, "save_heard": True, "reached": True}
    assert T0 + int(21.5 * S) <= s["time_ns"] < T0 + 23 * S and s["map_name"] == "kitchen"
    assert not s["png"] and s["revision"] >= 1 and len(s["stations"]) >= 1        # the picture is drawn on request
    mm = arch.map_meta("rover", "room-1")
    assert mm["saved_revision"] == 1 and mm["saved_name"] == "kitchen" and mm["saved_snapshot"] == s["seq"]
    for i in range(30):                                            # plenty of interval snapshots later: not thinned by them
        arch.write_snapshot("rover", "room-1", {"kind": "interval", "time_ns": T0 + (100 + i) * 600 * S}, {})
        arch.thin("rover", "room-1")
    assert s["seq"] in arch.seqs("rover", "room-1")
    again = Archiver(arch, "robo")                                 # a restart hears the same revision: nothing new
    feed(again, script)
    again.finish()
    assert len([x for x in arch.snapshots("rover", "room-1") if x["kind"] == "saved"]) == 1


def test_the_saves_of_a_run_are_thinned_to_the_newest_five_and_one_an_hour(arch):
    """The rover saves a revision up to every 30 s while it moves: each save is a snapshot, the newest five stay."""
    script, _ = scenario(seconds=40)
    out = []
    for key, msg, t in script:                                    # a save every 4 s from 4 s on
        if key.endswith("/map/status") and t >= T0 + 4 * S:
            msg = pb.MapStatus.FromString(msg.SerializeToString())
            msg.saved_revision = (t - T0) // S // 4
        out.append((key, msg, t))
    arc = Archiver(arch, "robo")
    feed(arc, out)
    arc.finish()
    saved = [s for s in arch.snapshots("rover", "room-1") if s["kind"] == "saved"]
    assert [s["saved"]["revision"] for s in saved] == [1, 5, 6, 7, 8, 9]          # the first of the hour, the newest five
    assert arc.health()["snapshots"] >= 9 + 1                     # nine saves (and the run's end) were written
    assert arch.map_meta("rover", "room-1")["saved_snapshot"] == saved[-1]["seq"]
    run_ends = [s for s in arch.snapshots("rover", "room-1") if s["kind"] == "run_end"]
    assert len(run_ends) == 1                                      # the other kinds are not touched


def test_a_save_made_before_the_archive_joined_is_kept_and_says_so(arch):
    script, _ = scenario()
    script = saved_at(script, 0, 3)
    arc = Archiver(arch, "robo")
    feed(arc, script)
    arc.finish()
    (s,) = [x for x in arch.snapshots("rover", "room-1") if x["kind"] == "saved"]
    assert s["saved"]["revision"] == 3 and s["saved"]["save_heard"] is False


def test_a_saved_snapshot_waits_for_the_grid_to_reach_the_saved_revision(arch):
    script, _ = scenario(seconds=40)
    script = saved_at(script, 20, 10**9)                         # a revision the grid has not reached
    arc = Archiver(arch, "robo")
    feed(arc, script)
    assert not [x for x in arch.snapshots("rover", "room-1") if x["kind"] == "saved"]
    arc.tick(T0 + 20 * S + int(SAVED_WAIT_S * S) + S)            # waited long enough: the grid as it is
    (s,) = [x for x in arch.snapshots("rover", "room-1") if x["kind"] == "saved"]
    assert s["saved"]["reached"] is False and s["revision"] < 10**9


def test_a_recorded_session_keeps_the_same_keyframes_and_a_merge_fills_those_the_service_missed(tmp_path):
    script = two_run_script()
    script = saved_at(script, 30, 1)
    sess = write_session(tmp_path / "20261210-120000Z-lab", script)
    whole = Archive(tmp_path / "whole")
    replay(whole, [sess])
    live = Archive(tmp_path / "live")
    arc = Archiver(live, "robo")                                   # the service joined in the middle of the first run
    feed(arc, [m for m in script if m[2] >= T0 + 15 * S])
    arc.finish()
    path = live.map_dir("rover", "room-1") / "keyframes.jsonl"
    lines_before = len(path.read_text().splitlines())
    missed = len(whole.keyframes("rover", "room-1")) - lines_before
    assert lines_before > 0 and missed > 0
    replay(live, [sess], merge=True)
    assert live.keyframes("rover", "room-1") == whole.keyframes("rover", "room-1")       # the same lines, the same times
    assert len(path.read_text().splitlines()) == lines_before + missed                  # only those it missed
    replay(live, [sess], merge=True)                                                     # and a second merge adds none
    assert len(path.read_text().splitlines()) == lines_before + missed
    saved = [x for x in whole.snapshots("rover", "room-1") if x["kind"] == "saved"]
    assert len(saved) == 1 and saved[0]["saved"]["revision"] == 1


def test_the_http_side_serves_a_maps_keyframes(srv, populated):
    code, h, body = http(srv, "/maps/rover/room-1/keyframes.json")
    d = json.loads(body)
    assert code == 200 and h["Content-Type"] == "application/json"
    assert d["robot"] == "rover" and d["map_id"] == "room-1" and d["count"] == len(d["keyframes"]) >= 10
    assert keyframe_message(d["keyframes"][0]).id == d["keyframes"][0]["id"]
    assert json.loads(http(srv, "/maps/rover/room-1/index.json")[2])["keyframes"] == d["count"]
    assert http(srv, "/maps/rover/room-9/keyframes.json")[0] == 404
    assert http(srv, "/maps/rover/room-1/keyframes.json?x=1")[0] == 404
    assert http(srv, "/maps/rover/room-1/keyframes.json", "POST")[0] == 405


def test_the_service_follows_the_keyframe_topic(monkeypatch, tmp_path):
    from robo.maps.service import TOPICS
    assert "map/keyframe" in TOPICS
    wire = Wire(monkeypatch).start()
    arch = Archive(tmp_path / "live-kf")
    try:
        arc = Archiver(arch, robo_bus.namespace())
        f = Follower(wire.bus(), arc).start()
        pub = wire.bus()
        time.sleep(0.5)
        script, slam = scenario(seconds=40)
        for key, msg, t in script:
            if key.endswith(("/pose", "map/director", "/info", "session/state")):
                continue
            msg.header.Clear()
            pub.publish(key, msg)
            if key.endswith("map/status"):
                time.sleep(0.01)
        deadline = time.time() + 20
        while time.time() < deadline and len(arch.keyframes("rover", "room-1")) < len(slam.keyframes):
            time.sleep(0.2)
        f.stop()
        assert [x["id"] for x in arch.keyframes("rover", "room-1")] == [k.id for k in slam.keyframes]
    finally:
        wire.close()


# ------------------------------------------------------------------------------------------------ keyframe catch-up (#137)
def lost_in_a_gap(script, ids):
    """The script without the announcements of these keyframes: what a service on the bus heard across a Wi-Fi gap."""
    return [m for m in script if not (m[0].endswith("/map/keyframe") and m[1].id in ids)]


def set_manifest(path: Path, recovered=0, finalized=False, mtime_s=100.0):
    p = path / "manifest.json"
    p.write_text(json.dumps({"session_id": path.name, "namespace": "robo", "finalized": finalized,
                             "record": {"recovered": {"rover": recovered} if recovered else {}, "recovering": 0}}))
    os.utime(p, ns=(int(mtime_s * S), int(mtime_s * S)))


def write_logger_session(path: Path, script, recovered=0, finalized=False, mtime_s=100.0):
    """A session as the logger writes it: protobuf channels; while it records, the file has no footer (flushed chunks
    only); `recovered` is the manifest's count of what rec/replay gave back."""
    from mcap.writer import CompressionType, Writer
    from mcap_protobuf.schema import register_schema
    path.mkdir(parents=True, exist_ok=True)
    with open(path / "bus.mcap", "wb") as f:
        w = Writer(f, chunk_size=4096, compression=CompressionType.ZSTD)
        w.start()
        chans, schemas = {}, {}
        for key, msg, t in script:
            if key not in chans:
                name = type(msg).DESCRIPTOR.full_name
                if name not in schemas:
                    schemas[name] = register_schema(w, type(msg))
                chans[key] = w.register_channel(topic=key, message_encoding="protobuf", schema_id=schemas[name])
            w.add_message(chans[key], log_time=t, data=msg.SerializeToString(), publish_time=t)
        if finalized:
            w.finish()
        else:
            w.flush()
    set_manifest(path, recovered, finalized, mtime_s)
    return path


def test_keyframes_lost_in_a_gap_reach_the_archive_from_the_loggers_session_while_it_records(tmp_path):
    from robo.maps.sessions import SessionWatcher, session_keyframes
    script, slam = scenario()
    lost = {slam.keyframes[2].id, slam.keyframes[3].id}
    arch = Archive(tmp_path / "archive")
    arc = Archiver(arch, "robo")
    feed(arc, lost_in_a_gap(script, lost))                         # the service heard all but the two lost in a gap
    have = {x["id"] for x in arch.keyframes("rover", "room-1")}
    assert have and not have & lost
    sessions = tmp_path / "lab-sessions"
    sess = write_logger_session(sessions / "20261210-120000Z-rover", script, recovered=2)   # the logger asked the ring
    assert [k.id for _, k, _ in session_keyframes(sess, False)] == [k.id for k in slam.keyframes]   # no footer: a stream
    w = SessionWatcher(arc, sessions, clock=lambda: 0)
    assert w.scan() == []                       # the count is seen; it is merged at the next look, once flushed for sure
    assert w.scan() == [sess.name]
    assert [x["id"] for x in arch.keyframes("rover", "room-1")] == [k.id for k in slam.keyframes]
    assert w.health()["sessions_keyframes_added"] == 2 and arc.health()["keyframes_merged"] == 2
    assert w.scan() == []                                           # nothing new: the session is not read again
    set_manifest(sess, recovered=3, mtime_s=110)                    # one more caught up
    assert w.scan() == [] and w.scan() == [sess.name]
    write_logger_session(sess, script, recovered=3, finalized=True, mtime_s=120)
    assert w.scan() == [sess.name] and w.scan() == []               # finalised: read once more, whole, then done
    raw = (arch.map_dir("rover", "room-1") / "keyframes.jsonl").read_text().splitlines()
    assert len(raw) == len(slam.keyframes)                          # each keyframe once, however often it was read
    assert SessionWatcher(Archiver(arch, "robo"), sessions).scan() == []    # a restart remembers what was merged
    arc.finish()
    assert [keyframe_message(x) for x in arch.keyframes("rover", "room-1")] == slam.keyframes


def test_a_finalised_session_fills_a_map_on_disk_and_older_sessions_and_unkept_maps_are_left_alone(tmp_path):
    from robo.maps.sessions import SessionWatcher
    script, slam = scenario()
    lost = {slam.keyframes[0].id, slam.keyframes[-1].id}
    arch = Archive(tmp_path / "archive")
    arc = Archiver(arch, "robo")
    feed(arc, lost_in_a_gap(script, lost))
    arc.finish()                                                    # the service restarted since: the map is on disk only
    other = FakeSlam("rover", map_id="room-2")
    other_kf = keyframe_msgs(other.messages(40, T0 + 100 * S))      # a map that never got a station on the bus
    assert other_kf
    sessions = tmp_path / "lab-sessions"
    write_logger_session(sessions / "a-before", script, finalized=True, mtime_s=50)
    new = write_logger_session(sessions / "b-after", script + other_kf, finalized=True, mtime_s=200)
    w = SessionWatcher(Archiver(arch, "robo"), sessions, clock=lambda: 100 * S)
    assert w.scan() == [new.name]                                   # the one before the watcher began is not read
    assert "a-before" not in w.state["sessions"] and w.counts["merges"] == 1
    assert [x["id"] for x in arch.keyframes("rover", "room-1")] == [k.id for k in slam.keyframes]
    assert w.counts["unarchived"] == len(other_kf) and "room-2" not in arch.maps("rover")
    state = json.loads((arch.root / "_sessions.json").read_text())
    assert state["since_ns"] == 100 * S and state["sessions"]["b-after"]["done"] is True
    assert "_sessions" not in arch.robots()


def test_the_service_reads_the_loggers_sessions_unless_told_not_to():
    args = maps_main.parser().parse_args(["serve"])
    assert args.sessions is None and not args.no_sessions
    from robo.maps.sessions import default_sessions_dir
    assert default_sessions_dir("robo") == Path.home() / "lab-sessions" / "robo"
    assert maps_main.parser().parse_args(["serve", "--no-sessions"]).no_sessions


def grey_jpeg(level: int) -> bytes:
    import io
    buf = io.BytesIO()
    Image.new("L", (32, 24), level % 256).save(buf, "JPEG")
    return buf.getvalue()


def test_a_keyframe_lost_in_a_gap_ends_with_its_picture_in_the_mirror(tmp_path):
    """The whole path on the fakes: the bus loses two announcements, the logger's session has them, the archive merges
    them, and the mirror fetches their pictures from the rover (a stub) while it is still on the map."""
    from robo.keyframes import service as kf_service
    from robo.keyframes.store import Store
    from robo.maps.sessions import SessionWatcher
    script, slam = scenario()
    lost = {slam.keyframes[4].id, slam.keyframes[5].id}
    heard = lost_in_a_gap(script, lost)
    arch = Archive(tmp_path / "archive")
    arc = Archiver(arch, "robo")
    feed(arc, heard)
    fetched = []

    def rover(url: str) -> bytes:
        n = int(url.rsplit("/", 1)[1].removesuffix(".jpg"))
        fetched.append(n)
        return grey_jpeg(40 + 9 * n)

    srv = Server(("127.0.0.1", 0), arch)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    store = Store(tmp_path / "mirror", tmp_path / "pulled")
    m = kf_service.Follower(None, store, fetch=rover, delays_s=(0.01,),
                            archive_url=f"http://127.0.0.1:{srv.server_address[1]}")
    for _ in range(2):
        m._threads.append(threading.Thread(target=m._work, daemon=True))
        m._threads[-1].start()
    try:
        for key, msg, t in heard:                                   # the mirror heard what the archive heard
            if key.endswith("/map/keyframe"):
                m._on_msg(key, msg)
            elif key.endswith("/map/status"):
                m._on_status(key, msg)
        wanted = [k.id for k in slam.keyframes]
        deadline = time.time() + 20
        while time.time() < deadline and len(store.ids("rover", "room-1") or []) < len(wanted) - 2:
            time.sleep(0.05)
        assert m.catch_up()[("rover", "room-1")]["missing"] == 0     # the archive does not know of the two yet
        sessions = tmp_path / "lab-sessions"
        write_logger_session(sessions / "20261210-120000Z-rover", script, recovered=2)
        w = SessionWatcher(arc, sessions, clock=lambda: 0)
        w.scan()
        w.scan()
        rep = m.catch_up()[("rover", "room-1")]
        assert rep["missing"] == 2 and rep["state"] == "fetching"
        while time.time() < deadline and store.ids("rover", "room-1") != wanted:
            time.sleep(0.05)
        assert store.ids("rover", "room-1") == wanted == [x["id"] for x in arch.keyframes("rover", "room-1")]
        assert sorted(fetched) == wanted                            # each picture fetched once
        assert m.catch_up()[("rover", "room-1")] == {"archive": len(wanted), "held": len(wanted), "missing": 0,
                                                      "gone": 0, "state": "complete"}
        assert m.health()["catchup"]["maps"]["rover/room-1"]["state"] == "complete"
    finally:
        m.stop()
        srv.shutdown()
        srv.server_close()
        arc.finish()

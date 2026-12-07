"""Driving a robot's mapper from the console (docs/interfaces.md §10): the messages, their keys and delivery, the console's
model (`robo.mapcontrol.MapControl`), and the fake robot's mapper (`FakeMapper`) answering them under the control rules."""
from __future__ import annotations

import threading
import time

import pytest

import robo_v1_pb2 as pb
from robo import bus, mapcontrol
from robo.controller import Controller
from robo.testing.slam_fake import FakeMapper
from robo.testing.wire import Wire

pytestmark = pytest.mark.timeout(60)


# -- the messages ---------------------------------------------------------------------------------------
def _full_command() -> pb.MapCommand:
    return pb.MapCommand(
        requester="tom@mac console", request_id=1_700_000_000_123, kind=pb.MAP_COMMAND_EXPLORE, name="kitchen",
        limits=pb.ExploreLimits(has_box=True, box_min_x_m=-2.5, box_min_y_m=-1.0, box_max_x_m=3.0, box_max_y_m=4.5,
                                time_limit_s=300.0, speed_cap_mps=0.1))


def _full_status() -> pb.MapStatus:
    return pb.MapStatus(
        map_id="map-20261207-090000", map_name="kitchen", saved_revision=4, explore_state=pb.EXPLORE_ENDED,
        activity=pb.ACTIVITY_BACKING_OFF, end_reason=pb.END_REFUSED, end_text="control is held by tom", refusal=pb.REFUSAL_CONTROL_HELD,
        frontiers_known=True, frontiers_left=7, explore_time_s=41.5, path_m=3.25,
        limits=_full_command().limits, reply_to=1_700_000_000_123, reply_kind=pb.MAP_COMMAND_EXPLORE,
        reply_accepted=True, reply_refusal=pb.REFUSAL_CONTROL_HELD, reply_text="control is held by tom")


def test_keys_types_and_delivery(monkeypatch):
    monkeypatch.setenv("ROBO_NS", "t42")
    assert bus.map_command_key("rover") == "t42/robot/rover/map/command" == bus.robot_key("rover", "map/command")
    assert bus.map_status_key("rover") == "t42/robot/rover/map/status"
    assert bus.topic_of(bus.map_command_key("rover")) == ("rover", "map/command")
    assert bus.message_type(bus.map_command_key("rover")) is pb.MapCommand
    assert bus.message_type(bus.map_status_key("rover")) is pb.MapStatus
    # A command is never dropped; the status is reliable but dropped on congestion, as the map messages are.
    assert "map/command" not in bus.DROP_ON_CONGESTION and "map/command" not in bus.BEST_EFFORT
    assert "map/status" in bus.DROP_ON_CONGESTION and "map/status" not in bus.BEST_EFFORT


@pytest.mark.parametrize("msg", [_full_command(), _full_status()], ids=["MapCommand", "MapStatus"])
def test_every_field_survives_a_round_trip(msg):
    again = type(msg)().FromString(msg.SerializeToString())
    assert again == msg
    assert "header" in type(msg).DESCRIPTOR.fields_by_name
    for f in type(msg).DESCRIPTOR.fields:
        if f.message_type is None:                              # a filled field is not at its default
            assert getattr(msg, f.name) not in (0, "", False), f.name


def test_nothing_that_existed_changed():
    """Additive only: the earlier messages keep their field numbers, and a new enum starts at 0 = unspecified or none."""
    old = {"MapRequest": {"header": 1, "map_id": 2, "layers": 3}, "ControlState": {"holder_id": 2, "stopped": 6},
           "MapTiles": {"map_id": 2, "revision": 3, "full": 5, "tiles": 10, "stamp_clock": 14},
           "PoseEstimate": {"map_pose": 6, "state": 12, "flags": 13, "sources": 14}}
    for name, fields in old.items():
        d = getattr(pb, name).DESCRIPTOR.fields_by_name
        assert {k: d[k].number for k in fields} == fields
    for enum in ("MapCommandKind", "ExploreState", "ExploreActivity", "ExploreEnd", "MapRefusal"):
        assert pb.DESCRIPTOR.enum_types_by_name[enum].values[0].number == 0
    numbers = [f.number for f in pb.MapStatus.DESCRIPTOR.fields]
    assert numbers == sorted(numbers) == list(range(1, 20))


# -- the console's model --------------------------------------------------------------------------------
class Clock:
    t = 100.0

    def __call__(self) -> float:
        return self.t


def _status(**kw) -> pb.MapStatus:
    return pb.MapStatus(map_id="m", explore_state=kw.pop("state", pb.EXPLORE_IDLE), **kw)


def _model() -> tuple[mapcontrol.MapControl, list[pb.MapCommand], Clock]:
    sent: list[pb.MapCommand] = []
    clock = Clock()
    return mapcontrol.MapControl(sent.append, requester="t", clock=clock), sent, clock


FREE = pb.ControlState(holder_id="")


def test_a_button_works_only_when_it_can():
    m, _, clock = _model()
    can = m.availability(online=True, control=FREE, holds_control=False, name="x")
    assert not any((can.explore.ok, can.stop.ok, can.new_map.ok, can.save.ok)) and "not been heard" in can.explore.why
    m.apply_status(_status())
    assert not m.availability(online=False, control=FREE, holds_control=False).explore.ok
    can = m.availability(online=True, control=FREE, holds_control=False, name="x")
    assert (can.explore.ok, can.stop.ok, can.new_map.ok, can.save.ok) == (True, False, True, True)
    # control: the explorer is an agent and never takes control from a person, so none may hold it
    assert "release it first" in m.availability(online=True, control=pb.ControlState(holder_id="me"), holds_control=True).explore.why
    other = pb.ControlState(holder_id="x", holder_label="pad", holder_role=pb.ROLE_HUMAN)
    assert "pad holds control" in m.availability(online=True, control=other, holds_control=False).explore.why
    assert "stop is latched" in m.availability(online=True, control=pb.ControlState(stopped=True), holds_control=False).explore.why
    assert not m.availability(online=True, control=None, holds_control=False).explore.ok
    # a name is needed to save; limits that cannot be used stop Explore
    assert not m.availability(online=True, control=FREE, holds_control=False, name="  ").save.ok
    assert not m.availability(online=True, control=FREE, holds_control=False, name="a" * 65).save.ok
    bad = pb.ExploreLimits(has_box=True, box_max_x_m=0.1)
    assert "box" in m.availability(online=True, control=FREE, holds_control=False, limits=bad).explore.why
    # exploring: Stop works, Explore and New map do not, Save still does; the status going stale takes it all away
    m.apply_status(_status(state=pb.EXPLORE_EXPLORING, activity=pb.ACTIVITY_DRIVING))
    can = m.availability(online=True, control=pb.ControlState(holder_id="roverslam-explore"), holds_control=False, name="x")
    assert (can.explore.ok, can.stop.ok, can.new_map.ok, can.save.ok) == (False, True, False, True)
    clock.t += mapcontrol.STATUS_STALE_S + 1
    assert not m.present() and not m.availability(online=True, control=FREE, holds_control=False).stop.ok


def test_commands_carry_rising_ids_and_the_answer_is_matched():
    m, sent, _ = _model()
    lim = pb.ExploreLimits(time_limit_s=120, speed_cap_mps=0.1)
    a, b = m.explore(lim), m.save_map("  hall ")
    assert [c.kind for c in sent] == [pb.MAP_COMMAND_EXPLORE, pb.MAP_COMMAND_SAVE_MAP]
    assert b.request_id > a.request_id and a.requester == "t" and a.limits == lim and b.name == "hall"
    assert m.pending
    m.apply_status(_status(reply_to=a.request_id, reply_kind=pb.MAP_COMMAND_EXPLORE, reply_accepted=False,
                           reply_refusal=pb.REFUSAL_CONTROL_HELD, reply_text="control is held by pad"))
    assert m.last_reply == (False, "control is held by pad") and m.pending            # the save is still out
    m.apply_status(_status(reply_to=b.request_id, reply_accepted=True, reply_text="saved"))
    assert m.last_reply == (True, "saved") and not m.pending


def test_a_command_nobody_answers_is_given_up_on():
    m, _, clock = _model()
    m.stop_exploring()
    assert m.pending
    clock.t += mapcontrol.ANSWER_WAIT_S + 0.1
    assert not m.pending


def test_the_status_line_says_state_activity_frontiers_and_time():
    m, _, _ = _model()
    assert m.status_line() == "mapper: not heard from"
    m.apply_status(_status())
    assert m.status_line() == "mapper: idle"
    lim = pb.ExploreLimits(time_limit_s=600, speed_cap_mps=0.15)
    m.apply_status(_status(state=pb.EXPLORE_EXPLORING, activity=pb.ACTIVITY_SWEEPING, frontiers_known=True,
                           frontiers_left=5, explore_time_s=42, limits=lim))
    assert m.status_line() == "mapper: exploring, sweeping, 5 frontiers left, 42 s of 600"
    m.apply_status(_status(state=pb.EXPLORE_ENDED, end_reason=pb.END_REFUSED, refusal=pb.REFUSAL_POSE_LOST))
    assert "refused: the pose is lost" in m.status_line()
    m.apply_status(_status(state=pb.EXPLORE_ENDED, end_reason=pb.END_STOPPED_BY_PERSON, end_text="control lost: pad",
                           explore_time_s=9))
    assert m.status_line() == "mapper: ended, stopped by a person, control lost: pad, after 9 s"


def test_limits_and_names_are_checked_the_same_way_everywhere():
    assert mapcontrol.limits_problem(pb.ExploreLimits()) == ""
    assert mapcontrol.limits_problem(pb.ExploreLimits(time_limit_s=-1))
    assert mapcontrol.limits_problem(pb.ExploreLimits(time_limit_s=7200))
    assert mapcontrol.limits_problem(pb.ExploreLimits(speed_cap_mps=0.01))
    assert mapcontrol.limits_problem(pb.ExploreLimits(speed_cap_mps=2.0))
    assert mapcontrol.limits_problem(pb.ExploreLimits(has_box=True, box_min_x_m=0, box_max_x_m=1, box_min_y_m=0, box_max_y_m=0.2))
    assert mapcontrol.name_problem("living room") == "" and mapcontrol.name_problem("a\nb") and mapcontrol.name_problem("")


# -- the fake robot's mapper, on a bus ------------------------------------------------------------------
@pytest.fixture
def wire(monkeypatch):
    w = Wire(monkeypatch).start()
    yield w
    w.close()


class Console:
    """A console's side without a window: the model, the bus, a Controller for a person's control."""

    def __init__(self, wire: Wire) -> None:
        self.bus = wire.bus()
        self.rid = wire.description.id
        self.control = mapcontrol.MapControl(lambda c: self.bus.publish(bus.map_command_key(self.rid), c), requester="test")
        self.statuses: list[pb.MapStatus] = []
        self.poses: list[pb.PoseEstimate] = []
        self.tiles: list[pb.MapTiles] = []
        self.lock = threading.Lock()
        self.bus.subscribe(bus.map_status_key(self.rid), self._status)
        self.bus.subscribe(bus.pose_key(self.rid), lambda k, m: self.poses.append(m))
        self.bus.subscribe(bus.map_tiles_key(self.rid), lambda k, m: self.tiles.append(m))
        self.person = Controller(wire.bus(), wire.description, role=pb.ROLE_HUMAN, label="person")

    def _status(self, _k: str, m: pb.MapStatus) -> None:
        with self.lock:
            self.statuses.append(m)
            self.control.apply_status(m)

    @property
    def status(self) -> pb.MapStatus:
        return self.control.status or pb.MapStatus()

    def wait(self, pred, timeout: float = 10.0, what: str = "") -> None:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if pred():
                return
            time.sleep(0.02)
        raise AssertionError(f"timed out: {what}; status {self.status}")


@pytest.fixture
def mapper(wire):
    c = Console(wire)
    m = FakeMapper(wire.bus(), wire.description, speed=6.0).start()
    c.wait(lambda: c.control.present() and c.person.control_state is not None and bool(c.poses), what="the mapper is there")
    yield c, m, wire
    m.close()
    c.person.shutdown("test over")


def _answered(c: Console, cmd: pb.MapCommand) -> pb.MapStatus:
    c.wait(lambda: c.status.reply_to == cmd.request_id, what="the command is answered")
    return c.status


def test_idle_then_explore_drives_the_room_and_ends_done(mapper):
    c, m, wire = mapper
    assert c.status.explore_state == pb.EXPLORE_IDLE and c.status.activity == pb.ACTIVITY_NONE
    start_pose = c.poses[-1].map_pose
    cmd = c.control.explore(pb.ExploreLimits(time_limit_s=300, speed_cap_mps=0.1))
    st = _answered(c, cmd)
    assert st.reply_accepted and st.reply_kind == pb.MAP_COMMAND_EXPLORE
    c.wait(lambda: c.status.explore_state == pb.EXPLORE_EXPLORING and c.status.activity != pb.ACTIVITY_STARTING, what="exploring")
    assert c.status.limits.time_limit_s == 300 and c.status.limits.speed_cap_mps == pytest.approx(0.1)
    assert c.status.limits.has_box                                                   # the default area is stated
    holder = c.person.control_state
    c.wait(lambda: c.person.control_state.holder_id == "fake-mapper-explore", what="the explorer holds control")
    c.wait(lambda: len(c.tiles) > 0 and c.status.frontiers_known, what="the map grows")
    seen = {s.activity for s in c.statuses}
    c.wait(lambda: c.status.explore_state == pb.EXPLORE_ENDED, timeout=25, what="the run ends")
    seen |= {s.activity for s in c.statuses}
    assert c.status.end_reason == pb.END_DONE and c.status.frontiers_left == 0
    assert {pb.ACTIVITY_STARTING, pb.ACTIVITY_DRIVING, pb.ACTIVITY_SWEEPING, pb.ACTIVITY_FINISHING} <= seen
    assert max(p.map_pose.x_m for p in c.poses) > start_pose.x_m + 1.0              # the pose moved
    assert any(t.full or t.tiles for t in c.tiles)
    c.wait(lambda: c.person.control_state.holder_id == "", what="control is released at the end")
    left = [s.frontiers_left for s in c.statuses if s.explore_state == pb.EXPLORE_EXPLORING and s.frontiers_known]
    assert left == sorted(left, reverse=True) and left[0] > left[-1]               # frontiers only go down
    assert holder is not None


def test_stop_exploring_ends_it_and_releases_control(mapper):
    c, m, _ = mapper
    c.control.explore()
    c.wait(lambda: c.person.control_state.holder_id == "fake-mapper-explore", what="the explorer holds control")
    t0 = time.monotonic()
    cmd = c.control.stop_exploring()
    c.wait(lambda: c.status.explore_state == pb.EXPLORE_ENDED, what="ended")
    assert c.status.end_reason == pb.END_STOPPED_BY_REQUEST and time.monotonic() - t0 < 3
    assert _answered(c, cmd).reply_accepted
    c.wait(lambda: c.person.control_state.holder_id == "", what="released")
    assert not c.status.activity or c.status.activity == pb.ACTIVITY_NONE
    again = c.control.stop_exploring()                                              # nothing to stop
    assert not _answered(c, again).reply_accepted


def test_a_start_is_refused_while_a_person_holds_control_and_says_so(mapper):
    c, m, _ = mapper
    c.person.take()
    c.wait(lambda: c.person.holds_control, what="the person holds control")
    cmd = c.control.explore()
    st = _answered(c, cmd)
    assert not st.reply_accepted and st.reply_refusal == pb.REFUSAL_CONTROL_HELD and "person" in st.reply_text
    c.wait(lambda: c.status.explore_state == pb.EXPLORE_ENDED, what="ended")
    assert c.status.end_reason == pb.END_REFUSED and c.status.refusal == pb.REFUSAL_CONTROL_HELD
    assert c.person.holds_control and c.person.control_state.holder_id == c.person.id     # the person was not disturbed
    # The same rule for the console's model: it would not have offered the button.
    assert not c.control.availability(online=True, control=c.person.control_state, holds_control=True).explore.ok


def test_other_refusals_name_their_reason(mapper):
    c, m, _ = mapper
    m.pose_lost = True
    st = _answered(c, c.control.explore())
    assert st.reply_refusal == pb.REFUSAL_POSE_LOST and st.end_reason == pb.END_REFUSED
    m.pose_lost, m.map_unverified = False, True
    assert _answered(c, c.control.explore()).reply_refusal == pb.REFUSAL_MAP_UNVERIFIED
    m.map_unverified = False
    assert _answered(c, c.control.explore(pb.ExploreLimits(time_limit_s=99999))).reply_refusal == pb.REFUSAL_BAD_LIMITS
    c.person.take()
    c.wait(lambda: c.person.holds_control)
    c.person.stop("test")                                                           # a latched Stop
    c.wait(lambda: c.person.stopped, what="the stop is latched")
    c.person.release()
    c.wait(lambda: not c.person.control_state.holder_id and c.person.stopped, what="free but stopped")
    assert _answered(c, c.control.explore()).reply_refusal == pb.REFUSAL_STOP_LATCHED
    assert mapcontrol.REFUSAL_TEXT[pb.REFUSAL_STOP_LATCHED] in c.control.status_line()


def test_a_persons_take_ends_the_run_at_once_and_it_does_not_resume(mapper):
    c, m, _ = mapper
    c.control.explore()
    c.wait(lambda: c.person.control_state.holder_id == "fake-mapper-explore" and c.status.activity in
           (pb.ACTIVITY_DRIVING, pb.ACTIVITY_SWEEPING), what="exploring")
    intents = []
    c.bus.subscribe(bus.robot_key(c.rid, "cmd/intent"), lambda k, msg: intents.append((time.monotonic(), msg)))
    c.person.take()
    c.wait(lambda: c.person.holds_control, what="the person got control (a human takes from an agent)")
    t_take = time.monotonic()
    c.wait(lambda: c.status.explore_state == pb.EXPLORE_ENDED, what="ended")
    assert c.status.end_reason == pb.END_STOPPED_BY_PERSON and time.monotonic() - t_take < 2
    time.sleep(1.5)                                                                 # long enough for it to resume, if it would
    assert c.status.explore_state == pb.EXPLORE_ENDED and c.person.holds_control
    late = [m_ for t, m_ in intents if t > t_take + 0.5 and m_.controller_id == "fake-mapper-explore"]
    assert not late, "the explorer went on sending intents after a person took control"


def test_the_consoles_ordinary_stop_ends_exploring(mapper):
    c, m, _ = mapper
    c.control.explore()
    c.wait(lambda: c.person.control_state.holder_id == "fake-mapper-explore", what="exploring")
    c.person.stop("STOP button")                                                    # from a console that does not hold control
    c.wait(lambda: c.status.explore_state == pb.EXPLORE_ENDED, what="ended")
    assert c.status.end_reason == pb.END_STOPPED_BY_PERSON
    time.sleep(1.0)
    assert c.status.explore_state == pb.EXPLORE_ENDED                               # and it does not start again


def test_the_time_limit_ends_the_run(mapper):
    c, m, _ = mapper
    c.control.explore(pb.ExploreLimits(time_limit_s=2))
    c.wait(lambda: c.status.explore_state == pb.EXPLORE_ENDED, timeout=15, what="ended")
    assert c.status.end_reason == pb.END_TIME_LIMIT and c.status.explore_time_s >= 2


def test_new_map_and_save(mapper):
    c, m, _ = mapper
    first = c.status.map_id
    saved = _answered(c, c.control.save_map("living room"))
    assert saved.reply_accepted and saved.map_name == "living room" and saved.saved_revision == 1
    assert not _answered(c, c.control.save_map("  ")).reply_accepted
    new = _answered(c, c.control.new_map())
    assert new.reply_accepted and new.map_id != first and new.map_name == "" and new.saved_revision == 0
    c.control.explore()
    c.wait(lambda: c.status.explore_state == pb.EXPLORE_EXPLORING and c.status.activity != pb.ACTIVITY_STARTING)
    busy = _answered(c, c.control.new_map())
    assert not busy.reply_accepted and busy.reply_refusal == pb.REFUSAL_BUSY          # not while it explores
    c.control.stop_exploring()
    c.wait(lambda: c.status.explore_state == pb.EXPLORE_ENDED)


def test_a_request_is_acted_on_once(mapper):
    c, m, _ = mapper
    cmd = c.control.save_map("once")
    _answered(c, cmd)
    c.bus.publish(bus.map_command_key(c.rid), cmd)                                  # the same request_id again
    time.sleep(0.5)
    assert c.status.saved_revision == 1


def test_status_is_heard_at_least_every_two_seconds_idle(mapper):
    c, m, _ = mapper
    n = len(c.statuses)
    time.sleep(2.6)
    assert len(c.statuses) > n

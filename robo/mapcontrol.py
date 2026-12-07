"""Driving a robot's mapper: the console's side of `MapCommand` and `MapStatus` (docs/interfaces.md §10).

No Qt in here, so the Map tab, a test and a script share it. `MapControl` is the model: it builds the commands, keeps
the newest status, and says which of the four things (explore, stop exploring, new map, save) can work now and, when
one cannot, why. The words for the enums are here once.
"""
from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Callable

import robo_v1_pb2 as pb

STATUS_STALE_S = 6.0           # a robot publishes a status at least every 2 s: nothing for this long = no mapper
ANSWER_WAIT_S = 4.0            # a command whose answer has not come in this long is given up on (the buttons come back)
NAME_MAX = 64                 # a map's name, in characters
MAX_TIME_LIMIT_S = 3600.0      # what a command may ask for (a robot may allow less)
MIN_SPEED_MPS = 0.03
MAX_SPEED_MPS = 0.5
MIN_BOX_SIDE_M = 0.5

STATE_TEXT = {pb.EXPLORE_IDLE: "idle", pb.EXPLORE_EXPLORING: "exploring", pb.EXPLORE_ENDED: "ended",
              pb.EXPLORE_STATE_UNSPECIFIED: "unknown"}
ACTIVITY_TEXT = {pb.ACTIVITY_NONE: "", pb.ACTIVITY_STARTING: "starting: asking for control",
                 pb.ACTIVITY_PLANNING: "planning", pb.ACTIVITY_TURNING: "turning",
                 pb.ACTIVITY_DRIVING: "driving to a frontier", pb.ACTIVITY_SWEEPING: "sweeping",
                 pb.ACTIVITY_BACKING_OFF: "backing off", pb.ACTIVITY_FINISHING: "finishing: home and release",
                 pb.ACTIVITY_UNSPECIFIED: ""}
END_TEXT = {pb.END_NONE: "", pb.END_DONE: "done: nothing left to see", pb.END_STOPPED_BY_REQUEST: "stopped",
            pb.END_STOPPED_BY_PERSON: "stopped by a person", pb.END_BLOCKED: "blocked",
            pb.END_POSE_LOST: "lost its pose", pb.END_TIME_LIMIT: "time limit", pb.END_DISTANCE_LIMIT: "distance limit",
            pb.END_REFUSED: "refused", pb.END_ROBOT_UNFIT: "robot not fit to drive", pb.END_SHUTDOWN: "mapper shutting down",
            pb.END_OTHER: "ended", pb.END_UNSPECIFIED: ""}
REFUSAL_TEXT = {pb.REFUSAL_NONE: "", pb.REFUSAL_CONTROL_HELD: "someone holds control",
                pb.REFUSAL_STOP_LATCHED: "a stop is latched", pb.REFUSAL_POSE_LOST: "the pose is lost",
                pb.REFUSAL_MAP_UNVERIFIED: "the map is unverified", pb.REFUSAL_ROBOT_UNFIT: "the robot is not fit to drive",
                pb.REFUSAL_ALREADY_EXPLORING: "already exploring", pb.REFUSAL_BAD_LIMITS: "the limits are not usable",
                pb.REFUSAL_BAD_NAME: "the name is not usable", pb.REFUSAL_NO_MAP_STORE: "the robot keeps no saved maps",
                pb.REFUSAL_NOT_SUPPORTED: "not supported", pb.REFUSAL_BUSY: "busy with another map command",
                pb.REFUSAL_CONTROL_NOT_GRANTED: "control was not granted"}


def limits_problem(limits: pb.ExploreLimits) -> str:
    """Why a command's limits cannot be used, or "" (the rules a robot applies too: a field at 0 is its default)."""
    if limits.has_box:
        w = limits.box_max_x_m - limits.box_min_x_m
        h = limits.box_max_y_m - limits.box_min_y_m
        if not (w >= MIN_BOX_SIDE_M and h >= MIN_BOX_SIDE_M):
            return f"the box must be at least {MIN_BOX_SIDE_M:g} m on each side"
    if limits.time_limit_s < 0 or limits.time_limit_s > MAX_TIME_LIMIT_S:
        return f"the time limit must be between 0 (the default) and {MAX_TIME_LIMIT_S:g} s"
    if limits.speed_cap_mps < 0 or (limits.speed_cap_mps and not MIN_SPEED_MPS <= limits.speed_cap_mps <= MAX_SPEED_MPS):
        return f"the speed cap must be 0 (the default) or {MIN_SPEED_MPS:g} to {MAX_SPEED_MPS:g} m/s"
    return ""


def name_problem(name: str) -> str:
    """Why a map's name cannot be used, or ""."""
    if not name.strip():
        return "the name is empty"
    if len(name) > NAME_MAX:
        return f"the name is longer than {NAME_MAX} characters"
    if any(ord(c) < 32 or ord(c) == 127 for c in name):
        return "the name has a control character"
    return ""


def describe_limits(limits: pb.ExploreLimits) -> str:
    box = (f"box x {limits.box_min_x_m:g}..{limits.box_max_x_m:g}, y {limits.box_min_y_m:g}..{limits.box_max_y_m:g} m"
           if limits.has_box else "default area")
    return f"{box}; {limits.time_limit_s:g} s; {limits.speed_cap_mps:g} m/s"


@dataclass(frozen=True)
class Can:
    """Whether a button can work: `ok`, and when it cannot, `why` (shown as its tooltip)."""
    ok: bool
    why: str = ""


@dataclass(frozen=True)
class Availability:
    explore: Can
    stop: Can
    new_map: Can
    save: Can


class MapControl:
    """The state of one robot's mapper as the console knows it, and the commands to it.

    `publish(command)` puts a MapCommand on the bus (the window's bridge). `clock` is injectable for tests."""

    def __init__(self, publish: Callable[[pb.MapCommand], None], requester: str = "console",
                 clock: Callable[[], float] = time.monotonic) -> None:
        self._publish = publish
        self.requester = requester
        self._clock = clock
        self.status: pb.MapStatus | None = None
        self._rx: float | None = None
        # Rising across runs, so a restart never repeats an id (the time in microseconds: a command-line tool started
        # twice in one second must not send the same id, which the robot would take for a repeat and ignore).
        self._next_id = time.time_ns() // 1000
        self.sent: dict[int, pb.MapCommand] = {}
        self._sent_t: dict[int, float] = {}
        self.last_reply_kind = pb.MAP_COMMAND_UNSPECIFIED
        self.last_reply: tuple[bool, str] | None = None   # (accepted, words) of the newest answer to a command

    # -- what the robot says --------------------------------------------------------------------------
    def apply_status(self, msg: pb.MapStatus) -> None:
        self.status = msg
        self._rx = self._clock()
        if msg.reply_to in self.sent:
            sent = self.sent.pop(msg.reply_to)
            words = msg.reply_text or ("done" if msg.reply_accepted else REFUSAL_TEXT.get(msg.reply_refusal, "refused"))
            self.last_reply = (msg.reply_accepted, words)
            self.last_reply_kind = sent.kind
            self.sent = {k: v for k, v in self.sent.items() if k > sent.request_id}
            self._sent_t = {k: t for k, t in self._sent_t.items() if k in self.sent}

    def present(self) -> bool:
        """The robot's mapper has been heard from lately."""
        return self._rx is not None and self._clock() - self._rx <= STATUS_STALE_S

    @property
    def exploring(self) -> bool:
        return self.status is not None and self.status.explore_state == pb.EXPLORE_EXPLORING

    @property
    def pending(self) -> bool:
        """A command was sent lately and its answer has not come (after ANSWER_WAIT_S it is given up on)."""
        now = self._clock()
        return any(now - t < ANSWER_WAIT_S for t in self._sent_t.values())

    # -- the commands ---------------------------------------------------------------------------------
    def _command(self, kind: int) -> pb.MapCommand:
        self._next_id += 1
        cmd = pb.MapCommand(requester=self.requester, request_id=self._next_id, kind=kind)
        self.sent[cmd.request_id] = cmd
        self._sent_t[cmd.request_id] = self._clock()
        self.last_reply = None
        return cmd

    def explore(self, limits: pb.ExploreLimits | None = None) -> pb.MapCommand:
        cmd = self._command(pb.MAP_COMMAND_EXPLORE)
        if limits is not None:
            cmd.limits.CopyFrom(limits)
        self._publish(cmd)
        return cmd

    def stop_exploring(self) -> pb.MapCommand:
        cmd = self._command(pb.MAP_COMMAND_STOP_EXPLORING)
        self._publish(cmd)
        return cmd

    def new_map(self) -> pb.MapCommand:
        cmd = self._command(pb.MAP_COMMAND_NEW_MAP)
        self._publish(cmd)
        return cmd

    def save_map(self, name: str) -> pb.MapCommand:
        cmd = self._command(pb.MAP_COMMAND_SAVE_MAP)
        cmd.name = name.strip()
        self._publish(cmd)
        return cmd

    # -- what can be done now -------------------------------------------------------------------------
    def availability(self, *, online: bool, control: pb.ControlState | None, holds_control: bool,
                     name: str = "", limits: pb.ExploreLimits | None = None) -> Availability:
        """Which commands work. `control` is the robot's ControlState and `holds_control` whether this console holds
        it. Exploring is done by the robot as an agent, which takes control only when it is free: so this console
        must not hold it, and nobody else may. Stopping the run needs no control (the robot ends it and releases)."""
        if not online:
            gone = Can(False, "the robot is not online")
            return Availability(gone, gone, gone, gone)
        if not self.present():
            gone = Can(False, "the robot's mapper has not been heard from")
            return Availability(gone, gone, gone, gone)
        exploring = self.exploring
        if exploring:
            explore = Can(False, "already exploring")
        elif control is None:
            explore = Can(False, "the robot's control state is not known yet")
        elif holds_control:
            explore = Can(False, "this console holds control: release it first, the explorer never takes control from a person")
        elif control.holder_id:
            explore = Can(False, f"{control.holder_label or control.holder_id} holds control: the explorer never takes it")
        elif control.stopped:
            explore = Can(False, "a stop is latched: take control, then release it, to clear it")
        elif limits is not None and limits_problem(limits):
            explore = Can(False, limits_problem(limits))
        else:
            explore = Can(True, "explore with the limits above")
        stop = Can(True, "end the run: zero, home and release (the red STOP stops the robot at once)") if exploring \
            else Can(False, "not exploring")
        new_map = Can(False, "stop exploring first") if exploring else Can(True, "keep this map and begin another here")
        if not name.strip():
            save = Can(False, "give the map a name")
        elif name_problem(name):
            save = Can(False, name_problem(name))
        else:
            save = Can(True, "keep the map as it is now under this name")
        return Availability(explore, stop, new_map, save)

    # -- words for the status line --------------------------------------------------------------------
    def status_line(self) -> str:
        """The status as one line: state, activity, frontiers left, time exploring."""
        s = self.status
        if s is None or not self.present():
            return "mapper: not heard from"
        bits = [STATE_TEXT.get(s.explore_state, "?")]
        if s.explore_state == pb.EXPLORE_EXPLORING:
            if ACTIVITY_TEXT.get(s.activity):
                bits.append(ACTIVITY_TEXT[s.activity])
            if s.frontiers_known:
                bits.append(f"{s.frontiers_left} frontiers left")
            bits.append(f"{s.explore_time_s:.0f} s of {s.limits.time_limit_s:g}")
        elif s.explore_state == pb.EXPLORE_ENDED:
            why = END_TEXT.get(s.end_reason, "ended")
            if s.end_reason == pb.END_REFUSED and s.refusal:
                why += ": " + REFUSAL_TEXT.get(s.refusal, "")
            bits.append(why)
            if s.end_text and s.end_reason not in (pb.END_DONE, pb.END_STOPPED_BY_REQUEST, pb.END_TIME_LIMIT,
                                                   pb.END_REFUSED) and s.end_text not in why:
                bits.append(s.end_text)
            bits.append(f"after {s.explore_time_s:.0f} s")
        return "mapper: " + ", ".join(bits)

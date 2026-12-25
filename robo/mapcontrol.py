"""Driving a robot's mapper: the console's side of `MapCommand` and `MapStatus` (docs/interfaces.md §10).

No Qt in here, so the Map tab, a test and a script share it. `MapControl` is the model: it builds the commands, keeps
the newest status, and says which of the things (explore, stop exploring, new map, save, mark off limits, load) can
work now and, when one cannot, why. The words for the enums are here once.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Callable, Sequence

import robo_v1_pb2 as pb

STATUS_STALE_S = 6.0           # a robot publishes a status at least every 2 s: nothing for this long = no mapper
ANSWER_WAIT_S = 4.0            # a command whose answer has not come in this long is given up on (the buttons come back)
NAME_MAX = 64                 # a map's name, in characters
MAX_TIME_LIMIT_S = 3600.0      # what a command may ask for (a robot may allow less)
MIN_SPEED_MPS = 0.03
MAX_SPEED_MPS = 0.5
MIN_BOX_SIDE_M = 0.5
MAX_OFF_LIMITS = 64            # off-limits rectangles a robot keeps at most
MIN_OFF_LIMITS_SIDE_M = 0.02   # an off-limits rectangle's shorter side is at least this
MAX_OFF_LIMITS_COORD_M = 1000.0
MAX_SAVED_MAPS = 16            # names in MapStatus.saved_maps at most
RESTART_KINDS = (pb.MAP_COMMAND_NEW_MAP, pb.MAP_COMMAND_LOAD_MAP)   # the commands roverslam answers by restarting
# The joins (rover-bot#164): answered when the join is done, which may be after the answers to commands sent meanwhile. A join
# that loads the joined map (JOIN_MAPS with load_joined) or continues it (JOIN_AND_CONTINUE, not a dry run) restarts the mapper too.
JOIN_KINDS = (pb.MAP_COMMAND_JOIN_MAPS, pb.MAP_COMMAND_JOIN_AND_CONTINUE)
RESTART_GAP_S = 2.5            # a status after a silence this long is the restarted mapper (it speaks every 0.5 to 2 s)
RESTART_MAX_S = 60.0           # a restart takes some seconds; one longer than this is a mapper that did not come back

Rect = tuple[float, float, float, float]       # x0, y0, x1, y1 in the map frame, metres, x0 <= x1 and y0 <= y1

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
                pb.REFUSAL_CONTROL_NOT_GRANTED: "control was not granted",
                pb.REFUSAL_BAD_OFF_LIMITS: "the off-limits rectangles are not usable",
                pb.REFUSAL_NO_SUCH_MAP: "no saved map has that name",
                pb.REFUSAL_JOIN_REFUSED: "the maps' evidence does not hold for a join",
                pb.REFUSAL_BAD_ALIGNMENT: "the join's alignment is not usable",
                pb.REFUSAL_NOT_CONTINUED: "the joined map was not gone on with"}
ALIGN_MAX_M = 100.0            # a join's alignment: x and y at most this (the rover's align_problem), the heading within one turn


def join_default_name(a: str, b: str) -> str:
    """The name a join is saved under when none is given (the robot's default too): "join-<A>-<B>", cut to NAME_MAX."""
    return f"join-{a.strip()}-{b.strip()}"[:NAME_MAX]


def align_problem(align: tuple[float, float, float]) -> str:
    """What is wrong with an operator's alignment (x, y in metres, heading in radians) for a join, or "": the robot's own rule."""
    x, y, heading = align
    if not all(math.isfinite(v) for v in align):
        return "the alignment is not usable: x, y or the heading is not a finite number"
    if abs(x) > ALIGN_MAX_M or abs(y) > ALIGN_MAX_M:
        return f"the alignment is not usable: x and y must be within {ALIGN_MAX_M:g} m"
    if abs(heading) > 2 * math.pi + 1e-6:
        return "the alignment is not usable: the heading must be within one turn"
    return ""


def held_not_continued(report: pb.MapJoinReport) -> bool:
    """Whether a refused continue's join held all the same: the joined map is saved (a dry run: would be), the mapper stays on the map it was
    building. By the report, not by REFUSAL_NOT_CONTINUED: a mapper from before that value answers NONE, POSE_LOST or BUSY."""
    return report.continue_here and report.joined and not report.running and not report.continued


def join_lines(report: pb.MapJoinReport) -> list[str]:
    """What a MapJoinReport says, in lines a person reads: the verdict, the transform of B into A's frame and the evidence."""
    if not report.request_id:
        return []
    # A MAP_COMMAND_JOIN_AND_CONTINUE's report (continue_here): B is the map that was being built, saved under map_b.
    what = f"{report.map_a!r} + {report.map_b!r}" + (f" (continue {report.map_a!r} from here)" if report.continue_here else "")
    if report.running:
        return [f"join {what}: computing{' (dry run)' if report.dry_run else ''}"]
    if report.joined:
        nothing = "only B saved" if report.continue_here else "nothing saved"
        head = (f"join {what}: would join as {report.result_name!r} (dry run: {nothing})" if report.dry_run
                else f"join {what}: joined, saved as {report.result_name!r}")
    else:
        head = f"join {what}: REFUSED"
    out = [head + (f", {report.seconds:.1f} s" if report.seconds else "")]
    if report.continue_here:
        pose = (f"the robot in the joined map: x {report.carried_x_m:+.3f} m, y {report.carried_y_m:+.3f} m, heading "
                f"{math.degrees(report.carried_heading_rad):+.1f} deg (± {report.carried_sd_m:.3f} m, "
                f"{math.degrees(report.carried_sd_heading_rad):.1f} deg)" if report.has_carried_pose
                else "the robot's pose was not carried into the joined map")
        out.append(pose + ("; continuing: the mapper restarts on it" if report.continued else "; not continued"))
    if report.has_transform:
        out.append(f"B in A's frame: x {report.t_x_m:+.3f} m, y {report.t_y_m:+.3f} m, heading "
                   f"{math.degrees(report.t_heading_rad):+.2f} deg (sd {report.t_sd_m:.3f} m, "
                   f"{math.degrees(report.t_sd_heading_rad):.2f} deg)")
    if report.has_solved_origin:
        out.append(f"B's origin after the solve: x {report.b_origin_x_m:+.3f} m, y {report.b_origin_y_m:+.3f} m, heading "
                   f"{math.degrees(report.b_origin_heading_rad):+.2f} deg")
    if report.has_align:
        what = ("not used: the join was refused (the robot's reason says whether a better placement helps)" if not report.joined
                else "decided (the matches alone were refused: look at the walls)" if report.align_decided
                else "checked against the evidence")
        ended = (f"; B's origin ended {report.align_off_m:.2f} m and {math.degrees(report.align_off_heading_rad):+.1f} deg from it"
                 if report.has_align_off else "")
        out.append(f"operator's alignment: x {report.align_x_m:+.3f} m, y {report.align_y_m:+.3f} m, heading "
                   f"{math.degrees(report.align_heading_rad):+.2f} deg, {what}{ended}")
    home = "home marker used" if report.home_used else "home marker not used"
    out.append(f"matches used {report.matches_used}, left out {report.matches_left_out}; {home}"
               + ("; the joined map is in B's frame (only B began on the home marker)" if report.frame_is_b else ""))
    if report.stations_a or report.stations_b:
        out.append(f"stations: {report.stations_a} of A + {report.stations_b} of B")
    return out


def join_transform(report: pb.MapJoinReport, solved: bool = False) -> tuple[float, float, float] | None:
    """B's frame into A's as (x, y, heading): the verdict's transform (A's pose = T o B's pose), or with `solved` where the joined graph's
    solve put B's origin; None when the report has none."""
    if solved:
        return ((report.b_origin_x_m, report.b_origin_y_m, report.b_origin_heading_rad) if report.has_solved_origin else None)
    return (report.t_x_m, report.t_y_m, report.t_heading_rad) if report.has_transform else None


def b_to_a(t: tuple[float, float, float], x: float, y: float) -> tuple[float, float]:
    """A point of B's frame in A's, through the transform t = (x, y, heading) of join_transform."""
    c, s = math.cos(t[2]), math.sin(t[2])
    return t[0] + c * x - s * y, t[1] + s * x + c * y


HOME_PHASE_TEXT = {"approach": "driving to where the home marker can be seen", "search": "looking for the home marker",
                   "final": "driving onto the marker"}


def home_going(status: pb.MapStatus) -> str:
    """"going home: <what it is doing>" while a run is in one of the go-home phases, else ""."""
    if status.explore_state != pb.EXPLORE_EXPLORING or status.home_phase not in HOME_PHASE_TEXT:
        return ""
    return f"going home: {status.home_phase} ({HOME_PHASE_TEXT[status.home_phase]})"


def home_result(status: pb.MapStatus) -> str:
    """What a go-home run that parked says of it: "parked at home, marker seen, about 6 cm from its centre"; "" when the
    last run did not park."""
    if status.explore_state != pb.EXPLORE_ENDED or status.home_phase != "parked":
        return ""
    seen = "marker seen" if status.home_seen else "marker NOT seen: by the robot's estimate"
    return f"parked at home, {seen}, about {status.home_park_error_m * 100:.0f} cm from its centre (its own estimate)"


DIRECTOR_TEXT = {pb.DIRECTOR_UNSPECIFIED: "on-board", pb.DIRECTOR_ONBOARD: "on-board", pb.DIRECTOR_EXTERNAL: "external"}
CHOICE_TEXT = {pb.CHOICE_SOURCE_UNSPECIFIED: "no choice yet", pb.CHOICE_ONBOARD: "on-board",
               pb.CHOICE_DIRECTOR: "director", pb.CHOICE_ONBOARD_LATE: "on-board because late",
               pb.CHOICE_ONBOARD_INVALID: "on-board because invalid",
               pb.CHOICE_ONBOARD_NONE_HEARD: "on-board because none heard"}


def director_text(status: pb.MapStatus) -> str:
    """The director of a status in words, with who chose last and why: "external, last choice: director: <reason>"."""
    who = DIRECTOR_TEXT.get(status.director or status.limits.director, "on-board")
    if status.last_choice_source == pb.CHOICE_SOURCE_UNSPECIFIED:
        return f"{who}, no choice yet"
    text = f"{who}, last choice: {CHOICE_TEXT.get(status.last_choice_source, '?')}"
    if status.last_choice_decision_id:
        text += f" (decision {status.last_choice_decision_id}"
        text += f", candidate {status.last_choice_candidate_id})" if status.last_choice_candidate_id else ", end)"
    return text + (f": {status.last_choice_reason}" if status.last_choice_reason else "")


def parse_box(text: str) -> tuple[Rect | None, str]:
    """The explore box typed as `x0 y0 x1 y1` (commas or spaces, metres, the map's frame): (the box, "") or (None, why
    not, in words a person can act on). Empty text is no box: (None, "")."""
    toks = text.replace(",", " ").split()
    if not toks:
        return None, ""
    if len(toks) != 4:
        return None, f"the area is four numbers, x0 y0 x1 y1 (found {len(toks)})"
    vals = []
    for t in toks:
        try:
            v = float(t)
        except ValueError:
            return None, f"'{t[:12]}' is not a number: the area is x0 y0 x1 y1 in metres"
        if not math.isfinite(v) or abs(v) > MAX_OFF_LIMITS_COORD_M:
            return None, f"'{t[:12]}' is not within {MAX_OFF_LIMITS_COORD_M:g} m of where the map began"
        vals.append(v)
    x0, y0, x1, y1 = vals
    if x1 <= x0 or y1 <= y0:
        return None, "the corners are the wrong way round: x0 < x1 and y0 < y1 (min corner first)"
    return (x0, y0, x1, y1), ""


def limits_problem(limits: pb.ExploreLimits) -> str:
    """Why a command's limits cannot be used, or "" (the rules a robot applies too: a field at 0 is its default)."""
    if limits.has_box:
        vals = (limits.box_min_x_m, limits.box_min_y_m, limits.box_max_x_m, limits.box_max_y_m)
        if not all(math.isfinite(v) and abs(v) <= MAX_OFF_LIMITS_COORD_M for v in vals):
            return f"a corner of the box is not a number within {MAX_OFF_LIMITS_COORD_M:g} m"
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


def off_limits_problem(rects: Sequence[Rect]) -> str:
    """Why a list of off-limits rectangles cannot be sent, or "" (the rules the robot applies too: at most 64, finite,
    within 1000 m of the origin, each side at least 0.02 m, min <= max)."""
    if len(rects) > MAX_OFF_LIMITS:
        return f"more than {MAX_OFF_LIMITS} rectangles"
    for i, (x0, y0, x1, y1) in enumerate(rects, 1):
        if not all(math.isfinite(v) and abs(v) <= MAX_OFF_LIMITS_COORD_M for v in (x0, y0, x1, y1)):
            return f"rectangle {i}: a corner is not a number within {MAX_OFF_LIMITS_COORD_M:g} m"
        if x1 - x0 < MIN_OFF_LIMITS_SIDE_M - 1e-9 or y1 - y0 < MIN_OFF_LIMITS_SIDE_M - 1e-9:
            return f"rectangle {i}: a side is shorter than {MIN_OFF_LIMITS_SIDE_M:g} m"
    return ""


def snap_rect(xa: float, ya: float, xb: float, yb: float, cell_m: float) -> Rect:
    """The rectangle with corners (xa, ya) and (xb, yb), in either order, grown outward to whole cells of the map
    (so the cells a person drags over are all inside; at least one cell on a side)."""
    x0, x1 = sorted((xa, xb))
    y0, y1 = sorted((ya, yb))
    c = cell_m if cell_m > 0 else 0.05
    gx0, gy0 = math.floor(x0 / c + 1e-9), math.floor(y0 / c + 1e-9)
    gx1, gy1 = max(math.ceil(x1 / c - 1e-9), gx0 + 1), max(math.ceil(y1 / c - 1e-9), gy0 + 1)
    return (round(gx0 * c, 4), round(gy0 * c, 4), round(gx1 * c, 4), round(gy1 * c, 4))


def rects_of(msgs: Sequence[pb.MapRect]) -> list[Rect]:
    """MapRects as tuples, each value to 0.1 mm (what the robot keeps; the float32 of the wire is not exact)."""
    return [(round(r.min_x_m, 4), round(r.min_y_m, 4), round(r.max_x_m, 4), round(r.max_y_m, 4)) for r in msgs]


def describe_rect(r: Rect) -> str:
    return f"x {r[0]:g}..{r[2]:g}, y {r[1]:g}..{r[3]:g} m"


NO_BOX_TEXT = "no box (the whole map)"


def describe_limits(limits: pb.ExploreLimits) -> str:
    box = (f"box x {limits.box_min_x_m:g}..{limits.box_max_x_m:g}, y {limits.box_min_y_m:g}..{limits.box_max_y_m:g} m"
           if limits.has_box else NO_BOX_TEXT)
    out = f"{box}; {limits.time_limit_s:g} s; {limits.speed_cap_mps:g} m/s"
    return out + ("; external director" if limits.director == pb.DIRECTOR_EXTERNAL else "")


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
    mark: Can = field(default_factory=lambda: Can(False))   # set the off-limits rectangles (mark, undo)
    load: Can = field(default_factory=lambda: Can(False))   # go on with a saved map
    go_home: Can = field(default_factory=lambda: Can(False))   # drive to the map's origin and park on it (rover-bot#149)
    confirm_pose: Can = field(default_factory=lambda: Can(False))   # the robot is where the map says (rover-bot#46); only while unverified
    load_at_home: Can = field(default_factory=lambda: Can(False))   # load a saved map with the robot on the home marker (rover-bot#46)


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
        self.refused_as = "refused"   # what the newest answer is called when it was not accepted: "joined, not continued" for a joined map kept
        # A new map or a loaded one is made by roverslam ending and being started again: for some seconds it publishes
        # nothing. (When the accepted answer came, the map's id then, what was asked for.)
        self._restart: tuple[float, str, int] | None = None

    # -- what the robot says --------------------------------------------------------------------------
    def apply_status(self, msg: pb.MapStatus) -> None:
        now = self._clock()
        before = self._rx
        self.status = msg
        self._rx = now
        answered_restart = False
        if msg.reply_to in self.sent:
            sent = self.sent.pop(msg.reply_to)
            refusal, self.refused_as = msg.reply_refusal, "refused"
            if not msg.reply_accepted and msg.join.request_id == sent.request_id and held_not_continued(msg.join):
                refusal = pb.REFUSAL_NOT_CONTINUED          # (whatever an older mapper calls it)
                self.refused_as = "would join, not continue" if msg.join.dry_run else "joined, not continued"
            words = msg.reply_text or ("done" if msg.reply_accepted else REFUSAL_TEXT.get(refusal, "refused"))
            self.last_reply = (msg.reply_accepted, words)
            self.last_reply_kind = sent.kind
            # Older requests are given up on (the robot answers in order), except a join: its answer comes when it is
            # done, after the answers to what was asked meanwhile (a save); kept until answered or its report says done.
            self.sent = {k: v for k, v in self.sent.items()
                         if k > sent.request_id or (v.kind in JOIN_KINDS
                                                    and not (msg.join.request_id == k and not msg.join.running))}
            self._sent_t = {k: t for k, t in self._sent_t.items() if k in self.sent}
            # A continue from a join restarts the mapper unless its report says it was not gone on with (the robot moved while
            # the join was computed: the joined map is saved, the mapper stays on the map it was building).
            not_continued = msg.join.request_id == sent.request_id and msg.join.continue_here and not msg.join.continued
            restarts = (sent.kind in RESTART_KINDS
                        or (sent.kind == pb.MAP_COMMAND_JOIN_MAPS and sent.load_joined and not sent.dry_run)
                        or (sent.kind == pb.MAP_COMMAND_JOIN_AND_CONTINUE and not sent.dry_run and not not_continued))
            if msg.reply_accepted and restarts:
                self._restart = (now, msg.map_id, sent.kind)
                answered_restart = True
        if self._restart is not None and not answered_restart:
            # The mapper is back when a status names another map, or comes after a silence longer than it keeps
            # between statuses: the old process says a little more before it ends.
            if msg.map_id != self._restart[1] or (before is not None and now - before >= RESTART_GAP_S):
                self._restart = None

    def present(self) -> bool:
        """The robot's mapper has been heard from lately."""
        return self._rx is not None and self._clock() - self._rx <= STATUS_STALE_S

    def restart(self) -> tuple[str, float, int]:
        """After an accepted NEW_MAP, LOAD_MAP or a join that goes on with the joined map: ("restarting", seconds since it was
        accepted, which command) while the mapper is expected back, ("overdue", ...) when it has been silent longer than
        RESTART_MAX_S, else ("", 0, 0)."""
        if self._restart is None:
            return "", 0.0, 0
        age = self._clock() - self._restart[0]
        return ("restarting" if age <= RESTART_MAX_S else "overdue"), age, self._restart[2]

    @property
    def restarting(self) -> bool:
        return self.restart()[0] == "restarting"

    @property
    def unverified(self) -> bool:
        """The mapper says the map's pose was never checked (a continued map): the Map tab offers "Confirm position"."""
        return self.status is not None and self.present() and self.status.map_unverified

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

    def load_map(self, name: str, at_home: bool = False) -> pb.MapCommand:
        """Go on with the saved map of this name. `at_home`: the operator says the robot is on the home marker, facing along
        its centre line (it was switched off and set there): the map's pose is then its origin and counts as verified."""
        cmd = self._command(pb.MAP_COMMAND_LOAD_MAP)
        cmd.name = name.strip()
        if at_home:
            cmd.at_home = True
        self._publish(cmd)
        return cmd

    def confirm_pose(self, at_home: bool = False) -> pb.MapCommand:
        """Say the robot is where the map says (a continued map's pose was never checked; a person may have driven it by hand since:
        the robot's own pose estimate now is the one vouched for). Refused while a run is on, and while the robot moves. The same word
        finds a LOST pose again, with the robot standing still (rover-bot#46). at_home: the robot stands ON THE HOME MARKER, facing along
        its centre line, and the map's origin is the marker: its pose becomes the origin (good to about 5 cm and 5 degrees)."""
        cmd = self._command(pb.MAP_COMMAND_CONFIRM_POSE)
        if at_home:
            cmd.at_home = True
        self._publish(cmd)
        return cmd

    def join_maps(self, a: str, b: str, name: str = "", dry_run: bool = False, load: bool = False,
                  align: tuple[float, float, float] | None = None) -> pb.MapCommand:
        """Join the saved maps `a` and `b` into a NEW saved map called `name` (empty: the robot's default, "join-<A>-<B>"); A and B
        are left as they were. `dry_run`: compute it and say what it would do, save nothing (MapStatus.join carries B's transform
        into A's frame and the evidence). `load`: go on with the joined map once it is saved (the mapper restarts). The answer comes
        when the join is done, which may take some seconds (MapStatus.join.running meanwhile). `align`: an operator's alignment, about
        where B lies in A as (x, y, heading) in metres and radians, the convention of `join_transform` (so a preview's answer can be
        sent back): the robot's matches refine it and must agree with it. A mapper from before it ignores it: its report has no
        `has_align`."""
        cmd = self._command(pb.MAP_COMMAND_JOIN_MAPS)
        if align is not None:
            cmd.has_align = True
            cmd.align_x_m, cmd.align_y_m, cmd.align_heading_rad = align
        cmd.join_a, cmd.join_b = a.strip(), b.strip()
        cmd.name = name.strip()
        if dry_run:
            cmd.dry_run = True
        elif load:
            cmd.load_joined = True
        self._publish(cmd)
        return cmd

    def join_and_continue(self, a: str, here: str = "", name: str = "", dry_run: bool = False,
                          align: tuple[float, float, float] | None = None) -> pb.MapCommand:
        """"Continue map A from here" (MAP_COMMAND_JOIN_AND_CONTINUE): the map being built is saved as `here` (empty: the name it
        has, or its map id when it has none), joined to the saved map `a` as join_maps joins, into a NEW saved map called `name`
        (empty: "join-<A>-<B>"), and the mapper goes on with the joined map (it restarts) with the robot's pose carried through the
        join and taken as verified. `dry_run`: B is saved and the join computed, nothing else is saved and the mapper does not
        restart (MapStatus.join says where the robot would be). `align` as for join_maps. The answer comes when the join is done."""
        cmd = self._command(pb.MAP_COMMAND_JOIN_AND_CONTINUE)
        if align is not None:
            cmd.has_align = True
            cmd.align_x_m, cmd.align_y_m, cmd.align_heading_rad = align
        cmd.join_a, cmd.join_b = a.strip(), here.strip()
        cmd.name = name.strip()
        if dry_run:
            cmd.dry_run = True
        self._publish(cmd)
        return cmd

    def join_report(self, request_id: int) -> pb.MapJoinReport | None:
        """The robot's report on that join once it has one (running or done), else None."""
        s = self.status
        if s is None or not s.HasField("join") or s.join.request_id != request_id:
            return None
        return s.join

    @property
    def joining(self) -> bool:
        """The mapper says a join is being computed (MapStatus.join.running), or this console's join has not been answered yet."""
        s = self.status
        if s is not None and self.present() and s.HasField("join") and s.join.running:
            return True
        now = self._clock()      # (sent and not yet said to run: the robot's first status after it says so, within ANSWER_WAIT_S)
        return any(c.kind in JOIN_KINDS and now - self._sent_t.get(i, now) < ANSWER_WAIT_S for i, c in self.sent.items())

    def _join_not_now(self, online: bool) -> Can | None:
        """Why no join of any kind can be asked for now, or None."""
        if not online:
            return Can(False, "the robot is not online")
        if self.restarting:
            return Can(False, "the mapper is restarting for the new or loaded map: a few seconds")
        if not self.present():
            return Can(False, "the robot's mapper has not been heard from")
        if self.joining:
            return Can(False, "a join is being computed (on the rover's Pi it may take a minute)")
        if self.exploring:
            return Can(False, "stop the run first: a join is refused while one is on")
        return None

    def join_can(self, a: str, b: str, name: str, *, online: bool) -> tuple[Can, Can]:
        """Whether a join of the saved maps a and b (into `name`, empty: the default) can be asked for now: (preview, join). The preview is
        the dry run; a join saves (and may load). The robot refuses a join while a run is on or another join runs, so the console does too."""
        names = list(self.status.saved_maps) if self.status is not None else []
        no = self._join_not_now(online)
        if no is not None:
            return no, no
        if len(names) < 2:
            no = Can(False, "the robot has fewer than two saved maps: save one, go on with another, save it")
        elif not a.strip() or not b.strip():
            no = Can(False, "pick map A and map B")
        elif a.strip() not in names or b.strip() not in names:
            no = Can(False, f"no saved map called {(a if a.strip() not in names else b).strip()!r}")
        elif a.strip() == b.strip():
            no = Can(False, "A and B are the same map: pick two")
        else:
            no = None
        if no is not None:
            return no, no
        preview = Can(True, "a dry run: the robot computes the join and says where B lies in A's frame, saves nothing; B's grid is drawn "
                            "over A's")
        if name.strip() and name_problem(name):
            join = Can(False, name_problem(name))
        elif (name.strip() or join_default_name(a, b)) in names:
            join = Can(False, f"a saved map is called {(name.strip() or join_default_name(a, b))!r} already: give the join another name")
        else:
            join = Can(True, f"join A and B into a new saved map {(name.strip() or join_default_name(a, b))!r}; A and B stay as they are")
        return preview, join

    def here_name(self) -> str:
        """What the map being built is saved under when it is continued into a joined map and no name is given: the name it has, else its id."""
        return (self.status.map_name or self.status.map_id) if self.status is not None else ""

    def continue_can(self, a: str, name: str, *, online: bool, pose_known: bool, pose_lost: bool) -> Can:
        """Whether "continue map A from here" (join_and_continue, joined into `name`, empty: the default) can be asked for now. The robot's own
        rules: as for a join, and the robot's place on the map being built must be known and verified (it is carried into the joined map as
        checked), and A must be another map than that one. (It also refuses while it moves; that is left to it.)"""
        no = self._join_not_now(online)
        if no is not None:
            return no
        names = list(self.status.saved_maps) if self.status is not None else []
        a, here = a.strip(), self.here_name()
        result = name.strip() or join_default_name(a, here)
        if not a:
            return Can(False, "pick map A, the saved map to go on with" if names else "the robot has no saved map to go on with")
        if a not in names:
            return Can(False, f"no saved map called {a!r}")
        if not here:
            return Can(False, "the robot has not said which map it is on")
        if a == here:
            return Can(False, f"{a!r} is the map the robot is on: pick another map as A")
        if pose_lost:
            return Can(False, "the pose is LOST: there is no pose to carry into the joined map")
        if self.unverified:
            return Can(False, "the map's position is not verified: confirm it first")
        if not pose_known:
            return Can(False, "the robot has not said where it is on the map")
        if name.strip() and name_problem(name):
            return Can(False, name_problem(name))
        if result == here:
            return Can(False, f"{result!r} is what the map the robot is on is saved under: give the join another name")
        if result in names:
            return Can(False, f"a saved map is called {result!r} already: give the join another name")
        return Can(True, f"save the map the robot is on as {here!r}, join it to {a!r} as {result!r}, and go on with that from where the robot "
                         "stands (the mapper restarts). B is not used. Let the robot stand still")

    def go_home(self, limits: pb.ExploreLimits | None = None) -> pb.MapCommand:
        """Drive to the map's origin and park on it. Only the limits' time limit and speed cap are used (the box is not)."""
        cmd = self._command(pb.MAP_COMMAND_GO_HOME)
        if limits is not None:
            cmd.limits.time_limit_s = limits.time_limit_s
            cmd.limits.speed_cap_mps = limits.speed_cap_mps
        self._publish(cmd)
        return cmd

    def set_off_limits(self, rects: Sequence[Rect]) -> pb.MapCommand:
        """The whole list of rectangles the robot is to keep out of (an empty list: none)."""
        cmd = self._command(pb.MAP_COMMAND_SET_OFF_LIMITS)
        for x0, y0, x1, y1 in rects:
            cmd.off_limits.add(min_x_m=x0, min_y_m=y0, max_x_m=x1, max_y_m=y1)
        self._publish(cmd)
        return cmd

    def off_limits(self) -> list[Rect]:
        """The rectangles the robot says it keeps out of now (none before its first status)."""
        return rects_of(self.status.off_limits) if self.status is not None else []

    def pending_off_limits(self) -> list[Rect] | None:
        """The list of the newest off-limits command still waiting for its answer, None when there is none."""
        now = self._clock()
        waiting = [c for i, c in self.sent.items()
                   if c.kind == pb.MAP_COMMAND_SET_OFF_LIMITS and now - self._sent_t.get(i, now) < ANSWER_WAIT_S]
        return rects_of(max(waiting, key=lambda c: c.request_id).off_limits) if waiting else None

    # -- what can be done now -------------------------------------------------------------------------
    def availability(self, *, online: bool, control: pb.ControlState | None, holds_control: bool,
                     name: str = "", limits: pb.ExploreLimits | None = None, map_loaded: bool = True,
                     pose_lost: bool = False) -> Availability:
        """Which commands work. `control` is the robot's ControlState and `holds_control` whether this console holds
        it. Exploring is done by the robot as an agent, which takes control only when it is free: so this console
        must not hold it, and nobody else may. Stopping the run needs no control (the robot ends it and releases).
        Going home is a run like exploring, so it needs the same, and a map (`map_loaded`: the console has the robot's
        map or its pose) with no run on."""
        if not online:
            gone = Can(False, "the robot is not online")
            return Availability(gone, gone, gone, gone, gone, gone, gone, gone, gone)
        if self.restarting:
            gone = Can(False, "the mapper is restarting for the new or loaded map: a few seconds")
            return Availability(gone, gone, gone, gone, gone, gone, gone, gone, gone)
        if not self.present():
            gone = Can(False, "the robot's mapper has not been heard from")
            return Availability(gone, gone, gone, gone, gone, gone, gone, gone, gone)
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
        if exploring:
            load = Can(False, "stop exploring first")
        elif not name.strip():
            load = Can(False, "name the saved map to go on with")
        elif name_problem(name):
            load = Can(False, name_problem(name))
        else:
            load = Can(True, "keep this map and go on with the saved map of this name (the robot must be where that "
                             "map says it is: the pose is unverified until it is checked)")
        mark = Can(True, "drag on the map to keep the robot out of a rectangle; Undo takes back the last change")
        if exploring:
            go_home = Can(False, "already on a run: stop it first")
        elif not map_loaded:
            go_home = Can(False, "no map is loaded: nothing says where home is")
        elif control is None:                  # the control rules of a start: nobody holds control, no Stop is latched
            go_home = Can(False, "the robot's control state is not known yet")
        elif holds_control:
            go_home = Can(False, "this console holds control: release it first, the robot never takes control from a person")
        elif control.holder_id:
            go_home = Can(False, f"{control.holder_label or control.holder_id} holds control: the robot never takes it")
        elif control.stopped:
            go_home = Can(False, "a stop is latched: take control, then release it, to clear it")
        elif limits is not None and (limits.time_limit_s < 0 or limits.time_limit_s > MAX_TIME_LIMIT_S):
            go_home = Can(False, f"the time limit must be between 0 (the default) and {MAX_TIME_LIMIT_S:g} s")
        else:
            go_home = Can(True, "plan a way over the map to its origin, find the home marker and park on it")
        if exploring:
            confirm = Can(False, "stop exploring first")
        elif not self.unverified and not pose_lost:
            confirm = Can(False, "the map's position is verified already")
        elif not self.unverified:
            confirm = Can(True, "the pose is LOST: with the robot standing still, say it is where the map says (tick 'on the home "
                                "marker' when it stands on the triangle, facing along its centre line): the pose is found again")
        else:
            confirm = Can(True, "say the robot is where the map says it is (nothing has checked it since the map was continued): "
                                "a start is then allowed")
        if load.ok:
            load_at_home = Can(True, "load the saved map with the robot ON THE HOME MARKER, facing along its centre line: the "
                                     "robot is taken to be at the map's origin, and the position counts as verified")
        else:
            load_at_home = load
        return Availability(explore, stop, new_map, save, mark, load, go_home, confirm, load_at_home)

    def limits_in_force(self) -> str:
        """The limits of the run on, as the robot states them (not as the fields say): "" when no run is on."""
        s = self.status
        if s is None or not self.exploring or not self.present():
            return ""
        lim = s.limits
        box = describe_rect((lim.box_min_x_m, lim.box_min_y_m, lim.box_max_x_m, lim.box_max_y_m)) if lim.has_box \
            else NO_BOX_TEXT
        return (f"in force: {lim.time_limit_s:g} s, " + (f"at most {lim.speed_cap_mps:g} m/s, " if lim.speed_cap_mps
                                                          else "its own speed, ") + box)

    def box_text(self) -> str:
        """The explore box the status carries, in words: "explore box in force: x a..b, y c..d m" while a run is on, else
        "explore box (the last run's): ..."; with none "no box (the whole map)" (robo-control#172); "" before any status."""
        s = self.status
        if s is None:
            return ""
        if not s.limits.has_box:
            return NO_BOX_TEXT
        lim = s.limits
        r = describe_rect((lim.box_min_x_m, lim.box_min_y_m, lim.box_max_x_m, lim.box_max_y_m))
        return ("explore box in force: " if s.explore_state == pb.EXPLORE_EXPLORING
                else "explore box (the last run's): ") + r

    # -- words for the status line --------------------------------------------------------------------
    def status_line(self) -> str:
        """The status as one line: state, activity, frontiers left, time exploring."""
        s = self.status
        what, age, kind = self.restart()
        if what:
            word = ("the new map" if kind == pb.MAP_COMMAND_NEW_MAP else "the joined map" if kind == pb.MAP_COMMAND_JOIN_AND_CONTINUE
                    else "the loaded map")
            if what == "restarting":
                return f"mapper: restarting for {word} ({age:.0f} s), back in a few seconds"
            return f"mapper: did not come back after {age:.0f} s (restart for {word})"
        if s is None or not self.present():
            return "mapper: not heard from"
        bits = [STATE_TEXT.get(s.explore_state, "?")]
        if s.map_unverified:
            bits.append("position NOT verified")
        going = home_going(s)
        if going:
            bits = [going]
            if ACTIVITY_TEXT.get(s.activity) and s.activity not in (pb.ACTIVITY_DRIVING,):
                bits.append(ACTIVITY_TEXT[s.activity])
            bits.append(f"{s.explore_time_s:.0f} s of {s.limits.time_limit_s:g}")
        elif s.explore_state == pb.EXPLORE_EXPLORING:
            if ACTIVITY_TEXT.get(s.activity):
                bits.append(ACTIVITY_TEXT[s.activity])
            if s.frontiers_known:
                bits.append(f"{s.frontiers_left} frontiers left")
            bits.append(f"{s.explore_time_s:.0f} s of {s.limits.time_limit_s:g}")
        elif s.explore_state == pb.EXPLORE_ENDED and home_result(s):
            bits.append(home_result(s))
            bits.append(f"after {s.explore_time_s:.0f} s")
        elif s.explore_state == pb.EXPLORE_ENDED:
            why = END_TEXT.get(s.end_reason, "ended")
            if s.end_reason == pb.END_REFUSED and s.refusal:
                why += ": " + REFUSAL_TEXT.get(s.refusal, "")
            bits.append(why)
            if s.end_text and s.end_reason not in (pb.END_DONE, pb.END_STOPPED_BY_REQUEST, pb.END_TIME_LIMIT) \
                    and s.end_text not in why:
                bits.append(s.end_text)           # (a refusal's own words too: "the robot is at ..., outside the explore box ...")
            bits.append(f"after {s.explore_time_s:.0f} s")
        elif s.explore_state == pb.EXPLORE_IDLE and s.end_text and "driven by hand" not in s.end_text:
            bits.append(s.end_text)               # how the mapper started: "continuing map X ...", "NEW map: why" (rover-bot#198)
        return "mapper: " + ", ".join(bits)

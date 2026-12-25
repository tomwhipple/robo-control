"""A robot's mapper from the command line: what the console's Map tab does, without a window (docs/console.md).

    python -m robo.maprun [--robot rover] [--connect HOST] explore [--box X0 Y0 X1 Y1] [--time-limit S]
                          [--speed MPS] [--director onboard|external] [--wait]
    python -m robo.maprun [--robot rover] [--connect HOST] home [--time-limit S] [--speed MPS] [--wait]
    python -m robo.maprun stop | new-map | save NAME | load NAME [--at-home] | confirm-pose [--at-home] | off-limits [X0 Y0 X1 Y1 ...] | status
    python -m robo.maprun join A B [--name NAME] [--dry-run | --load] [--align X Y DEG] [--wait S]
                                                                       (two saved maps into a new one; rover-bot#164)
    python -m robo.maprun continue A [--here NAME] [--name NAME] [--dry-run] [--align X Y DEG] [--wait S]
                                                                       (continue map A from here; rover-bot#164)
    python -m robo.maprun goal "TEXT" | hint "TEXT" | clear-goal      (to the explore director; docs/director.md)
    python -m robo.maprun explore --goal "TEXT" ...                    (the goal first, then the run, with the external director)
    python -m robo.maprun ask "TEXT" [--view rover|lab|map|keyframes|all] [--keyframes N]
                                                                       (a question about what the robot and the lab cameras see)

The commands are `robo.mapcontrol.MapControl`'s: this file only puts them on a bus, follows `MapStatus` and says what it
sees. `explore --wait` prints one line for each change of state (state, activity, pose, path so far, stations, how it
ended, a refusal's words) until the run ends. `home` sends MAP_COMMAND_GO_HOME (the robot drives to the map's origin, the
home marker, and parks on it); with `--wait` the lines say the phase ("going home: approach", "search", "final") and the
end ("parked at home, marker seen, about 6 cm from its centre"); a run that ends "no known way home" exits 1. Ctrl-C or SIGTERM while it waits sends Stop first and waits for the robot to
say the run is over, so the robot is never left exploring because this tool died. `join A B` asks the robot's mapper to
join two of its saved maps into a new one and waits for the verdict (the join runs on the robot and takes some seconds):
B's transform into A's frame, the matches used and left out, whether the home marker was used, or the refusal with its
numbers; `--dry-run` computes it and saves nothing, which is how to look before joining. `--align X Y DEG` says about where
B lies in A, for two maps the matches alone cannot place; the verdict says whether it decided and how far B ended from it.
`continue A` is "continue map A from here": the robot saves the map it is building (`--here NAME`, else under the name it has or
its map id), joins it to its saved map A, and goes on with the joined map (the mapper restarts), the robot's pose carried
through the join and taken as verified; it prints the verdict as `join` does and where the robot is in the joined map.
`--dry-run` saves the map being built and computes the join, nothing else.

Exit status: 0 done (a run that ended by finishing, a stop, or a limit it was given; a command the robot accepted);
1 the run ended some other way (blocked, pose lost, a person took over, ...); 2 the robot refused (for `continue`, also a
join saved but not gone on with: the robot moved while it was computed); 3 the mapper is
not heard from, or fell silent during the run (a Stop is sent anyway); 4 interrupted and the robot did not confirm the
stop; 64 the arguments are not usable; 130 (Ctrl-C) or 143 (SIGTERM) interrupted and the robot confirmed the stop.
"""
from __future__ import annotations

import argparse
import getpass
import math
import queue
import signal
import socket
import sys
import threading
import time
from typing import Callable, TextIO

import robo_v1_pb2 as pb
from robo import bus as robo_bus
from robo import directorcontrol, mapcontrol, sensorstate
from robo.director import questions
from robo.frontiers import FrontierBoard
from robo.endpoints import robot_endpoint

OK, ENDED_BADLY, REFUSED, LOST, STOP_UNCONFIRMED, USAGE = 0, 1, 2, 3, 4, 64
NORMAL_ENDS = {pb.END_DONE, pb.END_STOPPED_BY_REQUEST, pb.END_TIME_LIMIT, pb.END_DISTANCE_LIMIT}
HEAR_S = 8.0               # how long to wait to hear from the mapper at all
ANSWER_S = 8.0             # how long to wait for the answer to a command
STOP_CONFIRM_S = 30.0      # how long after an interrupt to wait for the robot to say the run is over
STOP_RESEND_S = 3.0        # a Stop that has no answer is sent again this often
START_WAIT_S = 15.0        # an accepted start that never shows EXPLORING: how long until the status is believed
FRONTIERS_WAIT_S = 30.0    # `status --frontiers` listens this long for an offer (the mapper makes one at each decision)
DIRECTOR_STATE_S = 5.5     # `status` of a run with an external director waits this long for the director's state (it sends every 5 s)
JOIN_WAIT_S = 600.0        # `join` waits this long for the robot to finish the join (it matches every station of B against A's)
DIRECTORS = {"onboard": pb.DIRECTOR_ONBOARD, "external": pb.DIRECTOR_EXTERNAL}


class Interrupted(Exception):
    pass


class MapRun:
    """One tool run against one robot's mapper. `emit(line)` is where the lines go; `interrupt` is set by a signal and
    `signals` then holds which one."""

    def __init__(self, bus: robo_bus.Bus, robot: str, emit: Callable[[str], None], interrupt: threading.Event,
                 *, requester: str, signals: list[int] | None = None, silent_s: float = mapcontrol.STATUS_STALE_S,
                 hear_s: float = HEAR_S, answer_s: float = ANSWER_S, stop_confirm_s: float = STOP_CONFIRM_S,
                 stop_resend_s: float = STOP_RESEND_S, start_wait_s: float = START_WAIT_S) -> None:
        self.bus, self.robot, self.emit, self.interrupt = bus, robot, emit, interrupt
        self.signals = signals if signals is not None else []
        self.silent_s, self.hear_s, self.answer_s = silent_s, hear_s, answer_s
        self.stop_confirm_s, self.stop_resend_s, self.start_wait_s = stop_confirm_s, stop_resend_s, start_wait_s
        self.control = mapcontrol.MapControl(lambda c: bus.publish(robo_bus.map_command_key(robot), c), requester=requester)
        self.director = directorcontrol.DirectorControl(lambda m: bus.publish(robo_bus.map_instruction_key(robot), m),
                                                        sender=requester)
        self.pose: pb.PoseEstimate | None = None
        self.board = FrontierBoard()               # the frontiers the mapper offers (`status --frontiers`)
        self.stations = 0
        self._parts: dict[tuple[str, int], dict[int, int]] = {}
        self._inbox: "queue.Queue[tuple[str, object]]" = queue.Queue()
        self._last_rx = time.monotonic()
        self._t0 = time.monotonic()
        self._stopping = False
        bus.subscribe(robo_bus.map_status_key(robot), lambda _k, m: self._inbox.put(("status", m)), pb.MapStatus)
        bus.subscribe(robo_bus.map_director_key(robot), lambda _k, m: self._inbox.put(("director", m)), pb.DirectorState)
        bus.subscribe(robo_bus.map_candidates_key(robot), lambda _k, m: self._inbox.put(("candidates", m)), pb.ExploreCandidates)
        bus.subscribe(robo_bus.map_choice_key(robot), lambda _k, m: self._inbox.put(("choice", m)), pb.ExploreChoice)
        bus.subscribe(robo_bus.pose_key(robot), lambda _k, m: self._inbox.put(("pose", m)), pb.PoseEstimate)
        bus.subscribe(robo_bus.map_stations_key(robot), lambda _k, m: self._inbox.put(("stations", m)), pb.MapStations)

    @property
    def signum(self) -> int:
        return self.signals[0] if self.signals else int(signal.SIGINT)

    # -- listening -----------------------------------------------------------------------------------
    def _pump(self, timeout: float = 0.1) -> bool:
        """Takes in one message (waiting up to `timeout`); raises Interrupted unless a stop is already under way."""
        if self.interrupt.is_set() and not self._stopping:
            raise Interrupted()
        try:
            kind, msg = self._inbox.get(timeout=timeout)
        except queue.Empty:
            return False
        if kind == "status":
            self.control.apply_status(msg)            # type: ignore[arg-type]
            self.board.apply_status(msg)              # type: ignore[arg-type]
            self._last_rx = time.monotonic()
        elif kind == "candidates":
            self.board.apply_candidates(msg)          # type: ignore[arg-type]
        elif kind == "choice":
            self.board.apply_choice(msg)              # type: ignore[arg-type]
        elif kind == "director":
            self.director.apply_state(msg)            # type: ignore[arg-type]
        elif kind == "pose":
            if msg.HasField("map_pose"):              # type: ignore[attr-defined]   # else no pose (interfaces.md section 9)
                self.pose = msg                       # type: ignore[assignment]
        else:
            self._stations(msg)                       # type: ignore[arg-type]
        return True

    def _stations(self, msg: pb.MapStations) -> None:
        """The station count: a snapshot may come in parts, each part counted once."""
        parts = self._parts.setdefault((msg.map_id, msg.revision), {})
        parts[msg.part] = len(msg.stations)
        if len(self._parts) > 4:
            self._parts.pop(next(iter(self._parts)))
        self.stations = sum(parts.values())

    def _until(self, pred: Callable[[], bool], timeout: float) -> bool:
        end = time.monotonic() + timeout
        while not pred():
            if time.monotonic() >= end:
                return False
            self._pump()
        return True

    def hear(self) -> bool:
        return self._until(lambda: self.control.status is not None, self.hear_s)

    def silent(self) -> bool:
        return time.monotonic() - self._last_rx > self.silent_s

    # -- words ---------------------------------------------------------------------------------------
    def line(self) -> str:
        s = self.control.status
        if s is None:
            return "mapper: not heard from"
        head = mapcontrol.STATE_TEXT.get(s.explore_state, "?")
        going = mapcontrol.home_going(s)
        if going:
            head = going
            if mapcontrol.ACTIVITY_TEXT.get(s.activity) and s.activity != pb.ACTIVITY_DRIVING:
                head += ", " + mapcontrol.ACTIVITY_TEXT[s.activity]
        elif s.explore_state == pb.EXPLORE_EXPLORING and mapcontrol.ACTIVITY_TEXT.get(s.activity):
            head += ", " + mapcontrol.ACTIVITY_TEXT[s.activity]
        bits = [head]
        if s.map_unverified:
            bits.append("position NOT verified")
        if self.pose is not None:
            p = self.pose.map_pose
            bits.append(f"pose x {p.x_m:.2f} y {p.y_m:.2f} yaw {math.degrees(p.yaw_rad):.0f} deg")
        if sensorstate.no_gyro_run(s):
            bits.append("NO-GYRO RUN")
        bits.append(f"path {s.path_m:.2f} m")
        bits.append(f"stations {self.stations}")
        if s.frontiers_known and not going:
            bits.append(f"frontiers {s.frontiers_left}")
        if s.explore_state == pb.EXPLORE_ENDED:
            why = mapcontrol.END_TEXT.get(s.end_reason, "ended") or "ended"
            if mapcontrol.home_result(s):
                why = mapcontrol.home_result(s)
            if s.end_reason == pb.END_REFUSED and s.refusal:
                why += ": " + mapcontrol.REFUSAL_TEXT.get(s.refusal, "")
            if s.end_text and s.end_text not in why:
                why += f" ({s.end_text})"
            bits.append("END: " + why)
        if s.explore_state != pb.EXPLORE_IDLE:
            bits.append(f"{s.explore_time_s:.0f} s")
        if self.director_shown(s):
            bits.append("director: " + mapcontrol.director_text(s))
        return " | ".join(bits)

    @staticmethod
    def director_shown(s: pb.MapStatus) -> bool:
        """The status line says who chooses only when it matters: an external director, or the robot's own choice taken
        in its place (late, invalid, none heard). An on-board run's line is as it always was."""
        return (s.director or s.limits.director) == pb.DIRECTOR_EXTERNAL or s.last_choice_source not in (
            pb.CHOICE_SOURCE_UNSPECIFIED, pb.CHOICE_ONBOARD)

    def say(self, text: str) -> None:
        self.emit(f"[{time.monotonic() - self._t0:6.1f} s] {text}")

    # -- commands ------------------------------------------------------------------------------------
    def ask(self, make: Callable[[], pb.MapCommand]) -> tuple[bool, str] | None:
        """Sends a command and waits for its answer: (accepted, words), or None when none came."""
        cmd = make()
        got = self._until(lambda: cmd.request_id not in self.control.sent, self.answer_s)
        return self.control.last_reply if got else None

    def _no_answer(self) -> int:
        self.say(f"no answer from the robot's mapper within {self.answer_s:g} s")
        return LOST

    def frontiers(self, wait_s: float) -> None:
        """Says the frontiers the mapper offers (robo/frontiers.py). They are published at each decision, not kept, so this
        listens up to `wait_s` for the next offer (and, for an offer that waits on a director, a moment more for its choice)."""
        if self._until(lambda: bool(self.board.decision), wait_s) and not self.board.informational and not self.board.choice():
            self._until(lambda: bool(self.board.choice()), min(self.board.wait_s, 10.0))
        if not self.board.decision:
            self.say(f"frontiers: none offered within {wait_s:g} s (they come at each decision of a run: with an external "
                     "director, or in an on-board run when the rover's mapper offers them for information; try --frontiers-wait)")
            return
        for text in self.board.lines():
            self.say(text)

    def status(self, frontiers: bool = False, frontiers_wait_s: float = FRONTIERS_WAIT_S) -> int:
        self.say(self.line())
        if frontiers:
            self.frontiers(frontiers_wait_s)
        s = self.control.status
        for text, _bad in sensorstate.lines(s):          # one line per configured sensor, as the mapper judges it (#205)
            self.say(f"sensor {text}")
        if self.control.box_text():
            self.say(self.control.box_text())
        if s is not None and (s.director or s.limits.director) == pb.DIRECTOR_EXTERNAL:
            self._until(self.director.heard, DIRECTOR_STATE_S)      # it speaks every 5 s: one beat is enough to wait
        if self.director.heard() and self.director.state is not None:
            for text in directorcontrol.state_lines(self.director.state):
                self.say(text)
        elif s is not None and (s.director or s.limits.director) == pb.DIRECTOR_EXTERNAL:
            self.say("director: none heard")
        return OK

    # -- a question to the director (docs/director.md "Questions") ------------------------------------
    def question(self, text: str, views: list[int], keyframes: int = 0, timeout_s: float = questions.ASK_TIMEOUT_S) -> int:
        """Asks the director about what the robot and the lab cameras see, and prints its answer: words, who answered and
        how long it took, the pictures by time, the robot's measured values beside it. Nothing but text comes back.
        Exit status: 0 answered; 1 the director could not answer (it says why); 3 no director answered; 64 no text."""
        text = directorcontrol.normalised(text)
        if not text:
            self.say("nothing to ask: the text is empty")
            return USAGE
        if len(text) > questions.QUESTION_MAX:
            self.say(f"the question is long: the first {questions.QUESTION_MAX} of {len(text)} characters will be asked")
        q = pb.DirectorQuestion(sender=self.director.sender, question_id=time.time_ns() // 1000, text=text, views=views,
                                keyframes=keyframes)
        shown = [questions.VIEW_TEXT[v] + ("s" if v == pb.ASK_VIEW_KEYFRAMES else "")
                 for v in sorted(set(views or questions.DEFAULT_VIEWS))]
        self.say(f"asking the director about {self.robot} ({', '.join(shown)}): {text}")
        box: "queue.Queue[pb.DirectorAnswer | None]" = queue.Queue()
        threading.Thread(target=lambda: box.put(self.bus.request(robo_bus.map_ask_key(self.robot), q, pb.DirectorAnswer,
                                                                 timeout_s)), name="maprun-ask", daemon=True).start()
        while True:
            if self.interrupt.is_set():
                raise Interrupted()
            try:
                ans = box.get(timeout=0.1)
                break
            except queue.Empty:
                continue
        if ans is None:
            self.say(f"no director answered on robot {self.robot} (namespace {robo_bus.namespace()}) within {timeout_s:g} s: "
                     "is python -m robo.director running, and does it serve this robot?")
            return LOST
        for line in questions.answer_lines(ans):
            self.emit(line)
        return OK if ans.ok else ENDED_BADLY

    # -- instructions to the explore director (docs/director.md) -------------------------------------
    def hear_director(self) -> bool:
        return self._until(self.director.heard, self.hear_s)

    def instruct(self, kind: int, text: str = "") -> int:
        """Sends a goal, a hint or a clear and waits for the director to say it holds it (its state names the instruction).
        Exit status: 0 held; 3 no director heard, or it did not confirm; 64 no text."""
        if kind != pb.INSTRUCTION_CLEAR and not directorcontrol.normalised(text):
            self.say("nothing to send: the text is empty")
            return USAGE
        if not self.hear_director():
            self.say(f"no director heard on robot {self.robot} (namespace {robo_bus.namespace()}) within {self.hear_s:g} s: "
                     "is python -m robo.director running?")
            return LOST
        before = self.director.state.last_instruction if self.director.state else ""
        if kind == pb.INSTRUCTION_CLEAR:
            self.director.clear()
        elif kind == pb.INSTRUCTION_GOAL:
            self.director.set_goal(text)
        else:
            self.director.add_hint(text)
        note = directorcontrol.length_note(text, kind)
        if note:
            self.say(f"the text is long: {note}")
        if not self._until(lambda: self.director.state is not None and self.director.state.last_instruction != before,
                           self.answer_s):
            self.say(f"sent, but the director did not say it holds it within {self.answer_s:g} s")
            return LOST
        for line in directorcontrol.state_lines(self.director.state)[1:]:       # type: ignore[arg-type]
            self.say(line)
        return OK

    def plain(self, make: Callable[[], pb.MapCommand]) -> int:
        """New map, save, load, off limits: one command, its answer, an exit status."""
        reply = self.ask(make)
        if reply is None:
            return self._no_answer()
        self.say(("done: " if reply[0] else "refused: ") + reply[1])
        return OK if reply[0] else REFUSED

    def join(self, a: str, b: str, name: str = "", dry_run: bool = False, load: bool = False,
             wait_s: float = JOIN_WAIT_S, align: tuple[float, float, float] | None = None) -> int:
        """Joins two saved maps (or with `dry_run` says what the join would do) and prints the verdict: B's transform into A's
        frame, the matches used and left out, whether the home marker was used. `align`: the operator's alignment (x, y, heading
        in radians), and the verdict says what became of it. The robot answers when the join is done, which
        may take a while: this waits up to `wait_s` while the mapper keeps speaking. Exit status: 0 joined (or would join); 2
        refused; 3 no answer, or the mapper fell silent."""
        cmd = self.control.join_maps(a, b, name, dry_run=dry_run, load=load, align=align)
        return self._join_answer(cmd, wait_s, align)[0]

    def continue_here(self, a: str, here: str = "", name: str = "", dry_run: bool = False,
                      wait_s: float = JOIN_WAIT_S, align: tuple[float, float, float] | None = None) -> int:
        """"Continue map A from here" (MAP_COMMAND_JOIN_AND_CONTINUE): the map being built is saved (as `here`, else under the name
        it has or its map id), joined to the saved map A, and the mapper goes on with the joined map with the robot's pose carried
        through the join. Prints the verdict as `join` does, and where the robot is in the joined map. Exit status: 0 joined and
        continued (or with `dry_run`, would be); 2 refused, also when the join was saved but not gone on with (the robot moved while
        it was computed: the reply says so); 3 no answer, or the mapper fell silent."""
        cmd = self.control.join_and_continue(a, here, name, dry_run=dry_run, align=align)
        return self._join_answer(cmd, wait_s, align)[0]

    def _join_answer(self, cmd: pb.MapCommand, wait_s: float,
                     align: tuple[float, float, float] | None) -> tuple[int, pb.MapJoinReport | None]:
        """Waits for a join's answer, saying when the robot begins computing it, then prints the answer and the report: (the exit
        status, 0 accepted, 2 refused, 3 no answer or the mapper fell silent; the robot's report on the join, or None)."""
        said_running = False
        end = time.monotonic() + wait_s
        while cmd.request_id in self.control.sent:
            if time.monotonic() >= end:
                self.say(f"no answer to the join within {wait_s:g} s")
                return LOST, None
            if self.silent():
                self.say(f"the mapper fell silent ({self.silent_s:g} s) before the join was answered")
                return LOST, None
            report = self.control.join_report(cmd.request_id)
            if report is not None and report.running and not said_running:
                said_running = True
                self.say(mapcontrol.join_lines(report)[0])
            self._pump()
        accepted, words = self.control.last_reply or (False, "")
        self.say(("done: " if accepted else f"{self.control.refused_as}: ") + words)
        report = self.control.join_report(cmd.request_id)
        if report is not None:
            for text in mapcontrol.join_lines(report):
                self.say(text)
            if align is not None and not report.has_align:
                self.say("the robot's mapper is from before alignments: it answered without yours (the matches alone)")
        return (OK if accepted else REFUSED), report

    def stop(self) -> int:
        reply = self.ask(self.control.stop_exploring)
        if reply is None:
            return self._no_answer()
        if not reply[0]:
            self.say("nothing to stop: " + reply[1])
            return OK
        self.say("stopping: " + reply[1])
        if not self._until(lambda: not self.control.exploring, self.stop_confirm_s):
            self.say("the run did not end")
            return STOP_UNCONFIRMED
        self.say(self.line())
        return OK

    def explore(self, limits: pb.ExploreLimits, wait: bool, goal: str = "") -> int:
        if goal:
            code = self.instruct(pb.INSTRUCTION_GOAL, goal)      # the goal is held before the first offer is made
            if code != OK:
                self.say("not starting: the goal was not taken")
                return code
        reply = self.ask(lambda: self.control.explore(limits))
        if reply is None:
            return self._no_answer()
        if not reply[0]:
            self.say("refused: " + reply[1])
            return REFUSED
        self.say("accepted: " + reply[1] + ("" if limits.has_box else " (no box asked: the whole map)"))
        return self.follow() if wait else OK

    def go_home(self, limits: pb.ExploreLimits, wait: bool) -> int:
        """Drive to the map's origin and park there (docs/interfaces.md section 10, "Going home")."""
        reply = self.ask(lambda: self.control.go_home(limits))
        if reply is None:
            return self._no_answer()
        if not reply[0]:
            self.say("refused: " + reply[1])
            return REFUSED
        self.say("accepted: " + reply[1])
        return self.follow() if wait else OK

    def follow(self) -> int:
        """Prints a line for each change until the run ends. A status that still says ENDED from before the start is not
        believed until the run has been seen exploring (or START_WAIT_S has passed)."""
        began = time.monotonic()
        seen_exploring = False
        last: tuple | None = None
        while True:
            self._pump()
            s = self.control.status
            if s is not None:
                believed = seen_exploring = seen_exploring or s.explore_state == pb.EXPLORE_EXPLORING
                believed = believed or time.monotonic() - began > self.start_wait_s
                key = (s.explore_state, s.activity, s.end_reason, s.refusal, s.end_text, self.stations, s.home_phase,
                   mapcontrol.director_text(s) if self.director_shown(s) else "")
                if believed and key != last:
                    last = key
                    self.say(self.line())
                if believed and s.explore_state == pb.EXPLORE_ENDED:
                    if s.end_reason == pb.END_REFUSED:
                        return REFUSED
                    return OK if s.end_reason in NORMAL_ENDS else ENDED_BADLY
            if self.silent():
                self.say(f"LOST: nothing from the robot's mapper for {self.silent_s:g} s; sending Stop")
                self.control.stop_exploring()
                return LOST

    def stop_after_interrupt(self) -> int:
        """The tool was told to end: Stop, and wait for the robot to say the run is over."""
        self._stopping = True
        self.say(f"{signal.Signals(self.signum).name}: sending Stop and waiting for the robot to confirm")
        sent_at = float("-inf")
        ids: list[int] = []
        end = time.monotonic() + self.stop_confirm_s
        while time.monotonic() < end:
            if time.monotonic() - sent_at >= self.stop_resend_s:
                ids.append(self.control.stop_exploring().request_id)
                sent_at = time.monotonic()
            self._pump()
            answered = any(i not in self.control.sent for i in ids)
            if answered and self.control.status is not None and not self.control.exploring:
                self.say("stopped: " + self.line())
                return 128 + self.signum
        self.say(f"the robot did not confirm the stop within {self.stop_confirm_s:g} s: it may still be exploring")
        return STOP_UNCONFIRMED


def _limits(args: argparse.Namespace) -> pb.ExploreLimits:
    lim = pb.ExploreLimits(time_limit_s=args.time_limit or 0.0, speed_cap_mps=args.speed or 0.0,
                           director=DIRECTORS[args.director] if getattr(args, "director", None) else pb.DIRECTOR_UNSPECIFIED)
    if getattr(args, "box", None):
        lim.has_box = True
        lim.box_min_x_m, lim.box_min_y_m, lim.box_max_x_m, lim.box_max_y_m = args.box
    return lim


def _parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(prog="python -m robo.maprun", description=__doc__.split("\n\n")[0].strip(),
                                 epilog="exit status: 0 ok, 1 the run ended badly, 2 refused, 3 robot not heard or lost, "
                                        "4 the stop was not confirmed, 64 usage, 130/143 interrupted and stopped")
    ap.add_argument("--robot", default="rover", help="the robot's id on the bus (default rover)")
    ap.add_argument("--connect", metavar="HOST", help="the robot's host or endpoint (rover.local, 192.168.2.40:7447, "
                    "tcp/host:port), where multicast does not reach; default: ROBO_ZENOH_CONNECT, else scouting")
    ap.add_argument("--hear-s", type=float, default=HEAR_S, help="seconds to wait to hear from the mapper (default %(default)s)")
    ap.add_argument("--silent-s", type=float, default=mapcontrol.STATUS_STALE_S,
                    help="a run whose mapper says nothing for this long is lost (default %(default)s)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    ex = sub.add_parser("explore", help="start exploring")
    ex.add_argument("--box", nargs=4, type=float, metavar=("X0", "Y0", "X1", "Y1"),
                    help="optional: limit the run to this area, in the map frame, metres (at least 0.5 on a side); "
                         "default none (the whole map)")
    ex.add_argument("--time-limit", type=float, metavar="S", help="seconds, at most 3600 (default the robot's)")
    ex.add_argument("--speed", type=float, metavar="MPS", help="speed cap, 0.03 to 0.5 m/s (default the robot's)")
    ex.add_argument("--director", choices=sorted(DIRECTORS), metavar="onboard|external",
                    help="who chooses the next frontier: the robot's own rule (default), or an external director "
                         "(python -m robo.director; docs/director.md) that the robot waits a bounded time for")
    ex.add_argument("--goal", metavar="TEXT", help="first send this goal to the explore director and wait for it to say it holds "
                    "it (the same as `goal TEXT`); implies --director external. Nothing starts if no director takes it.")
    ex.add_argument("--wait", action="store_true", help="follow the run to its end; Ctrl-C or SIGTERM stops it first")
    gl = sub.add_parser("goal", help="tell the explore director what the run is for (replaces the goal sent from a console "
                        "or here; at most 400 characters); it prefers frontiers that serve it")
    gl.add_argument("text")
    hn = sub.add_parser("hint", help="add a hint to the goal (at most 200 characters; the director keeps the newest 6)")
    hn.add_argument("text")
    sub.add_parser("clear-goal", help="drop the goal and the hints sent from a console or here (the director's goal file or "
                   "--goal applies again)")
    ak = sub.add_parser("ask", help="ask the explore director's local model a question about what the robot and the lab cameras "
                        "see now, and print its answer (words only; a model's opinion, with the robot's measured values beside it)")
    ak.add_argument("text")
    ak.add_argument("--view", action="append", default=[], metavar="rover|lab|map|keyframes|all",
                    help="which pictures the model is shown (repeatable, or comma-separated; default all: rover, lab and map)")
    ak.add_argument("--keyframes", type=int, default=0, metavar="N",
                    help=f"with --view keyframes: how many of the newest (default {questions.KEYFRAMES_DEFAULT}, at most "
                         f"{questions.KEYFRAMES_MAX})")
    ak.add_argument("--timeout", type=float, default=questions.ASK_TIMEOUT_S, metavar="S",
                    help="how long to wait for the answer (default %(default)s)")
    gh =sub.add_parser("home", help="go to the map's origin (the home marker) and park on it")
    gh.add_argument("--time-limit", type=float, metavar="S", help="seconds, at most 3600 (default the robot's)")
    gh.add_argument("--speed", type=float, metavar="MPS", help="speed cap, 0.03 to 0.5 m/s (default the robot's)")
    gh.add_argument("--wait", action="store_true", help="follow the run to its end; Ctrl-C or SIGTERM stops it first")
    sub.add_parser("stop", help="end the run: zero, home, release")
    sub.add_parser("new-map", help="keep this map and begin another here")
    sv = sub.add_parser("save", help="keep the map as it is, under a name")
    sv.add_argument("name")
    ld = sub.add_parser("load", help="keep this map and go on with the saved map of this name (unverified until checked)")
    ld.add_argument("name")
    ld.add_argument("--at-home", action="store_true",
                    help="the robot is ON THE HOME MARKER, facing along its centre line (switched off and set there): the map's pose "
                         "is its origin and counts as verified, whatever pose the map was saved with")
    jn = sub.add_parser("join", help="join two saved maps into a NEW saved map (A and B are left as they were), or with --dry-run "
                                     "say what the join would do; prints B's transform into A's frame and the evidence")
    jn.add_argument("a", metavar="A", help="the saved map whose frame the joined map is in")
    jn.add_argument("b", metavar="B", help="the saved map joined to it")
    jn.add_argument("--name", default="", help="the joined map's name (default the robot's: join-A-B)")
    jn.add_argument("--dry-run", action="store_true", help="compute the join and say what it would do; save nothing")
    jn.add_argument("--load", action="store_true", help="go on with the joined map once it is saved (the mapper restarts; "
                                                       "the position is unverified until checked)")
    jn.add_argument("--align", nargs=3, type=float, metavar=("X", "Y", "DEG"),
                    help="about where B lies in A, by hand to decimetres and several degrees: B's origin at X, Y (m) in A's frame, "
                         "turned DEG counterclockwise, as the verdict prints B in A's frame. The robot's matches refine it and must "
                         "agree with it, else the join is refused; it helps where the matches alone are too few or leave two answers. "
                         "Where it decides, a wrong placement near a wrong match can pass: look at the walls before you use the map")
    jn.add_argument("--wait", type=float, default=JOIN_WAIT_S, metavar="S",
                    help="how long to wait for the robot to finish the join (default %(default)s)")
    co = sub.add_parser("continue", help="continue map A from here: save the map being built, join it to the saved map A and go on "
                                         "with the joined map, the robot's pose carried through the join (no position check needed)")
    co.add_argument("a", metavar="A", help="the saved map to continue (the joined map is in its frame)")
    co.add_argument("--here", default="", metavar="NAME",
                    help="the name the map being built is saved under (default: the name it has, else its map id)")
    co.add_argument("--name", default="", help="the joined map's name (default the robot's: join-A-B)")
    co.add_argument("--dry-run", action="store_true", help="save the map being built and compute the join, say where the robot "
                                                          "would be in the joined map; save nothing else, do not restart")
    co.add_argument("--align", nargs=3, type=float, metavar=("X", "Y", "DEG"),
                    help="about where the map being built lies in A, as for join --align")
    co.add_argument("--wait", type=float, default=JOIN_WAIT_S, metavar="S",
                    help="how long to wait for the robot to finish the join (default %(default)s)")
    cp = sub.add_parser("confirm-pose", help="say the robot is where the map says (ends 'unverified'; a person may have driven it by hand; "
                                             "also finds a LOST pose again, with the robot standing still)")
    cp.add_argument("--at-home", action="store_true",
                    help="the robot stands ON THE HOME MARKER, facing along its centre line (a map that began on the marker): its pose "
                         "becomes the map's origin, good to about 5 cm and 5 degrees, whatever pose the filter had")
    ol = sub.add_parser("off-limits", help="the rectangles the robot keeps out of, the whole list (none: clear it)")
    ol.add_argument("coords", nargs="*", type=float, metavar="X0 Y0 X1 Y1",
                    help="four numbers a rectangle, map frame, metres (corners in either order)")
    st = sub.add_parser("status", help="print the mapper's state once, and the director's goal and hints when one is heard")
    st.add_argument("--frontiers", action="store_true",
                    help="also list the frontiers the mapper offered at its newest decision (number, place, way, edge, unseen "
                         "floor, tries, stops, which was taken and why), waiting for the next decision if none has come yet")
    st.add_argument("--frontiers-wait", type=float, default=FRONTIERS_WAIT_S, metavar="S",
                    help="how long --frontiers listens for an offer (default %(default)s)")
    return ap


def main(argv: list[str] | None = None, out: TextIO | None = None) -> int:
    args = _parser().parse_args(argv)
    out = out or sys.stdout

    def emit(line: str) -> None:
        print(line, file=out, flush=True)

    limits = pb.ExploreLimits()
    align: tuple[float, float, float] | None = None      # join --align, its heading in radians
    if args.cmd == "explore" and args.goal is not None:
        if args.director == "onboard":
            print("maprun: --goal needs the external director: the robot's own rule never reads it", file=sys.stderr)
            return USAGE
        if not directorcontrol.normalised(args.goal):
            print("maprun: --goal has no text", file=sys.stderr)
            return USAGE
        args.director = "external"
    if args.cmd in ("explore", "home"):
        limits = _limits(args)          # (home has no box or director: _limits reads them off the namespace)
        if mapcontrol.limits_problem(limits):
            print(f"maprun: {mapcontrol.limits_problem(limits)}", file=sys.stderr)
            return USAGE
    elif args.cmd in ("save", "load") and mapcontrol.name_problem(args.name):
        print(f"maprun: {mapcontrol.name_problem(args.name)}", file=sys.stderr)
        return USAGE
    elif args.cmd == "join":
        for what, name in (("A", args.a), ("B", args.b)) + ((("--name", args.name),) if args.name else ()):
            if mapcontrol.name_problem(name):
                print(f"maprun: {what}: {mapcontrol.name_problem(name)}", file=sys.stderr)
                return USAGE
        if args.a.strip() == args.b.strip():
            print("maprun: A and B are the same map", file=sys.stderr)
            return USAGE
        if args.dry_run and args.load:
            print("maprun: --load with --dry-run: a dry run saves nothing to load", file=sys.stderr)
            return USAGE
    elif args.cmd == "continue":
        for what, name in (("A", args.a),) + tuple((w, n) for w, n in (("--here", args.here), ("--name", args.name)) if n):
            if mapcontrol.name_problem(name):
                print(f"maprun: {what}: {mapcontrol.name_problem(name)}", file=sys.stderr)
                return USAGE
        if args.here and args.here.strip() == args.a.strip():
            print("maprun: --here: the map being built cannot be saved under A's name", file=sys.stderr)
            return USAGE
    if args.cmd in ("join", "continue") and args.align is not None:
        align = (args.align[0], args.align[1], math.radians(args.align[2]))
        if mapcontrol.align_problem(align):
            print(f"maprun: --align: {mapcontrol.align_problem(align)}", file=sys.stderr)
            return USAGE
    views: list[int] = []
    if args.cmd == "ask":
        try:
            views = questions.parse_views(args.view)
        except ValueError as err:
            print(f"maprun: --view: {err}", file=sys.stderr)
            return USAGE
        if not 0 <= args.keyframes <= questions.KEYFRAMES_MAX:
            print(f"maprun: --keyframes: 0 to {questions.KEYFRAMES_MAX}", file=sys.stderr)
            return USAGE
        if args.keyframes and pb.ASK_VIEW_KEYFRAMES not in views:
            views = sorted(set(views or questions.DEFAULT_VIEWS) | {pb.ASK_VIEW_KEYFRAMES})
    rects: list[mapcontrol.Rect] = []
    if args.cmd == "off-limits":
        c = args.coords
        if len(c) % 4:
            print("maprun: off-limits takes four numbers a rectangle: X0 Y0 X1 Y1 ...", file=sys.stderr)
            return USAGE
        rects = [(min(c[i], c[i + 2]), min(c[i + 1], c[i + 3]), max(c[i], c[i + 2]), max(c[i + 1], c[i + 3]))
                 for i in range(0, len(c), 4)]
        if mapcontrol.off_limits_problem(rects):
            print(f"maprun: {mapcontrol.off_limits_problem(rects)}", file=sys.stderr)
            return USAGE
    connect = None
    if args.connect:
        try:
            connect = [robot_endpoint(args.connect) or args.connect]
        except ValueError as err:
            print(f"maprun: --connect: {err}", file=sys.stderr)
            return USAGE

    interrupt = threading.Event()
    signals: list[int] = []

    def on_signal(signum: int, _frame) -> None:
        signals.append(signum)
        interrupt.set()

    old = {s: signal.signal(s, on_signal) for s in (signal.SIGINT, signal.SIGTERM)}
    bus = robo_bus.Bus(connect=connect) if connect else robo_bus.Bus()
    try:
        run = MapRun(bus, args.robot, emit, interrupt, requester=f"{getpass.getuser()}@{socket.gethostname()} maprun",
                     signals=signals, silent_s=args.silent_s, hear_s=args.hear_s)
        try:
            if args.cmd in ("goal", "hint", "clear-goal"):          # for the director, not the mapper: no mapper needed
                return run.instruct({"goal": pb.INSTRUCTION_GOAL, "hint": pb.INSTRUCTION_HINT,
                                     "clear-goal": pb.INSTRUCTION_CLEAR}[args.cmd], getattr(args, "text", ""))
            if args.cmd == "ask":                                    # for the director too
                return run.question(args.text, views, args.keyframes, args.timeout)
            if not run.hear():
                emit(f"no mapper heard from on robot {args.robot} (namespace {robo_bus.namespace()}) within {args.hear_s:g} s")
                return LOST
            if args.cmd == "status":
                return run.status(args.frontiers, args.frontiers_wait)
            if args.cmd == "explore":
                return run.explore(limits, args.wait, args.goal or "")
            if args.cmd == "home":
                return run.go_home(limits, args.wait)
            if args.cmd == "stop":
                return run.stop()
            if args.cmd == "new-map":
                return run.plain(run.control.new_map)
            if args.cmd == "load":
                return run.plain(lambda: run.control.load_map(args.name, at_home=args.at_home))
            if args.cmd == "join":
                return run.join(args.a, args.b, args.name, args.dry_run, args.load, args.wait, align)
            if args.cmd == "continue":
                return run.continue_here(args.a, args.here, args.name, args.dry_run, args.wait, align)
            if args.cmd == "confirm-pose":
                return run.plain(lambda: run.control.confirm_pose(at_home=args.at_home))
            if args.cmd == "off-limits":
                return run.plain(lambda: run.control.set_off_limits(rects))
            return run.plain(lambda: run.control.save_map(args.name))
        except Interrupted:
            return run.stop_after_interrupt()
    finally:
        for s, h in old.items():
            signal.signal(s, h)
        bus.close()


if __name__ == "__main__":
    sys.exit(main())

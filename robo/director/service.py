"""The explore director: a robot's candidates in, a choice out (docs/director.md).

    python -m robo.director [--host URL] [--model NAME] [--robot ID] [--no-picture] ...

Follows `<ns>/robot/<id>/map/candidates` (the offer a robot's mapper makes before each choice in a run whose director is
external), and `map/tiles`, `pose`, `map/objects`, `map/status` of the same robot, and keeps the run's history. For each
offer it asks the local model (ask.py), validates the answer against the offered ids and publishes an `ExploreChoice`
on `<ns>/robot/<id>/map/choice` before the offer's `wait_s` runs out. It also follows `map/instruction` (an operator's goal
and hints, instructions.py) and publishes what it holds as `DirectorState` on `map/director`. It publishes nothing else, and
no command.

The rule that matters: a choice is sent only when it is valid and in time. A model that fails, answers late or answers
something that is not one of the offered ids is counted, and nothing is sent: the robot then takes its own choice
(docs/interfaces.md section 11). Never a late answer, never a made-up one. One request is in flight at a time, and only the
newest offer is worked on.
"""
from __future__ import annotations

import collections
import json
import sys
import threading
import time
import urllib.parse
from dataclasses import dataclass
from typing import Any

import robo_v1_pb2 as pb
from robo import bus as robo_bus
from robo import slam
from robo.director import ask, brief, goal, history, instructions, ollama

NOTE_AUTHOR = "director"
STATUS_LOG_S = 60.0
STATE_EVERY_S = 5.0             # DirectorState is published on change and at least this often
STATE_POLL_S = 0.5              # ... a change is noticed within this
_GOAL_SOURCES = {"file": pb.GOAL_SOURCE_FILE, "argument": pb.GOAL_SOURCE_ARGUMENT, "none": pb.GOAL_SOURCE_NONE}
_NOT_SENT = ("failed", "invalid", "late", "outdated", "no_time", "no_candidates")
TRAIL_STEP_M = 0.10
TRAIL_MAX = 600
RECENT = 20


@dataclass
class Settings:
    host: str = ollama.DEFAULT_HOST
    model: str = ollama.DEFAULT_MODEL
    num_ctx: int | None = ollama.DEFAULT_NUM_CTX
    num_predict: int = ollama.DEFAULT_NUM_PREDICT
    think: bool | str = False
    keep_alive: str = "10m"         # how long Ollama keeps the model loaded after the last decision
    picture: bool = True
    allow_end: bool = False
    show_own: bool = False
    history_lines: int = brief.HISTORY_LINES
    margin_s: float = 0.6           # kept back from the offer's wait_s
    min_budget_s: float = 1.0
    map_query_s: float = 1.5        # asking the robot for its whole map when an offer arrives and none is held
    robots: frozenset[str] | None = None     # None: every robot that offers candidates
    unload_on_stop: bool = True
    goal: str = ""                  # the operator's goal text (--goal); the goal file, if it has text, wins
    goal_file: str | None = None    # re-read when it changes (goal.py)
    state_file: str | None = None   # the console's goal and hints, kept across restarts (instructions.py); None: not kept


class _Robot:
    def __init__(self) -> None:
        self.known = False          # a mapper's status, an offer or an instruction has been heard: a DirectorState is published
        self.last_decision: tuple[int, int, bool, str] | None = None     # decision id, candidate, end, reason of the newest sent
        self.mirror = slam.MapMirror()
        self.assembler = slam.SnapshotAssembler("objects")
        self.objects: list[brief.Obj] = []
        self.objects_map = ""
        self.pose: pb.PoseEstimate | None = None
        self.trail: list[tuple[float, float]] = []
        self.history = history.History()
        self.pending: tuple[pb.ExploreCandidates, float] | None = None
        self.asked_map_at = 0.0


class Director:
    def __init__(self, bus: robo_bus.Bus, settings: Settings | None = None, *, model: ollama.Ollama | None = None) -> None:
        self.bus = bus
        self.s = settings or Settings()
        self.model = model or ollama.Ollama(self.s.host, self.s.model, num_ctx=self.s.num_ctx,
                                            num_predict=self.s.num_predict, think=self.s.think,
                                            keep_alive=self.s.keep_alive)
        host = urllib.parse.urlsplit(self.model.host).hostname or self.model.host
        self.who = f"{self.model.model}@{host}"
        self.goals = goal.GoalSource(self.s.goal_file, self.s.goal, log=self.log)
        self.book = instructions.InstructionBook(self.s.state_file, log=self.log)
        self._started_ns = time.time_ns()
        self._state_wake = threading.Event()
        self._state_thread: threading.Thread | None = None
        self._state_sent: dict[str, tuple[bytes, float]] = {}
        self._lock = threading.Condition()
        self._robots: dict[str, _Robot] = {}
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._busy = False
        self._failing = False
        self._last_error = ""
        self._last_status_log = 0.0
        self._counts: dict[str, int] = collections.Counter()
        self._seconds: list[float] = []
        self._recent: collections.deque[dict[str, Any]] = collections.deque(maxlen=RECENT)

    # -- bus ---------------------------------------------------------------------------------------------
    def start(self) -> "Director":
        key = robo_bus.robot_key
        self.bus.subscribe(key("*", "map/candidates"), self._on_candidates, pb.ExploreCandidates)
        self.bus.subscribe(key("*", "map/tiles"), self._on_tiles, pb.MapTiles)
        self.bus.subscribe(key("*", "pose"), self._on_pose, pb.PoseEstimate)
        self.bus.subscribe(key("*", "map/objects"), self._on_objects, pb.MapObjects)
        self.bus.subscribe(key("*", "map/status"), self._on_status, pb.MapStatus)
        self.bus.subscribe(key("*", "map/instruction"), self._on_instruction, pb.DirectorInstruction)
        self._thread = threading.Thread(target=self._work_loop, name="director-worker", daemon=True)
        self._thread.start()
        self._state_thread = threading.Thread(target=self._state_loop, name="director-state", daemon=True)
        self._state_thread.start()
        self.log(f"following {key('*', 'map/candidates')} and {key('*', 'map/instruction')} with {self.who} "
                 f"(picture {'on' if self.s.picture else 'off'})")
        if self.s.picture:
            # the map picture goes to the model: the endpoint and the model must be local (robo.egress); a refusal is
            # reported by every request (the model call fails, the robot's own rule decides)
            self.log(ollama.egress_status(self.model.host, self.model.model)[1])
        return self

    def stop(self) -> None:
        self._stop.set()
        self._state_wake.set()
        with self._lock:
            self._lock.notify_all()
        if self._thread:
            self._thread.join(timeout=5)
        if self._state_thread:
            self._state_thread.join(timeout=5)
        if self.s.unload_on_stop:
            self.model.unload()

    def _robot_of(self, key: str) -> str | None:
        rid = robo_bus.topic_of(key)[0]
        if not rid or (self.s.robots is not None and rid not in self.s.robots):
            return None
        return rid

    def _robot(self, rid: str) -> _Robot:
        rb = self._robots.get(rid)
        if rb is None:
            rb = self._robots[rid] = _Robot()
        return rb

    def _on_tiles(self, key: str, msg: pb.MapTiles) -> None:
        rid = self._robot_of(key)
        if rid:
            with self._lock:
                self._robot(rid).mirror.apply(msg)

    def _on_pose(self, key: str, msg: pb.PoseEstimate) -> None:
        rid = self._robot_of(key)
        if rid:
            with self._lock:
                rb = self._robot(rid)
                rb.pose = msg
                p = msg.map_pose
                if not rb.trail or (p.x_m - rb.trail[-1][0]) ** 2 + (p.y_m - rb.trail[-1][1]) ** 2 >= TRAIL_STEP_M ** 2:
                    rb.trail.append((p.x_m, p.y_m))
                    del rb.trail[:-TRAIL_MAX]

    def _on_objects(self, key: str, msg: pb.MapObjects) -> None:
        rid = self._robot_of(key)
        if rid:
            with self._lock:
                rb = self._robot(rid)
                whole = rb.assembler.add(msg)
                if whole is not None:
                    rb.objects_map = whole.map_id
                    rb.objects = [brief.Obj(o.label, o.x_m, o.y_m, o.confidence) for o in whole.objects]

    def _on_status(self, key: str, msg: pb.MapStatus) -> None:
        rid = self._robot_of(key)
        if rid:
            with self._lock:
                rb = self._robot(rid)
                rb.known = True
                rb.history.status(msg)
            self.book.note_map(rid, msg.map_id)

    def _on_instruction(self, key: str, msg: pb.DirectorInstruction) -> None:
        """An operator's goal, hint or clear (docs/director.md). Taken at once: the next decision's brief has it."""
        rid = self._robot_of(key)
        if not rid:
            return
        with self._lock:
            self._robot(rid).known = True
            self._counts["instructions"] += 1
        self.book.apply(rid, msg)
        self._state_wake.set()

    def _on_candidates(self, key: str, msg: pb.ExploreCandidates) -> None:
        rid = self._robot_of(key)
        if not rid:
            return
        if msg.for_information or msg.wait_s <= 0:
            return        # shown to people (the console's frontier layer), not asked of the director: nothing waits for a choice
        self.book.note_map(rid, msg.map_id)
        now = time.monotonic()
        with self._lock:
            rb = self._robot(rid)
            rb.known = True
            self._counts["offers"] += 1
            if rb.history.offer(msg, now):
                rb.trail = []
            if rb.pending is not None:
                self._counts["superseded"] += 1
            rb.pending = (msg, now)
            self._lock.notify_all()

    def idle(self) -> bool:
        with self._lock:
            return not self._busy and all(rb.pending is None for rb in self._robots.values())

    # -- the worker --------------------------------------------------------------------------------------
    def _work_loop(self) -> None:
        while not self._stop.is_set():
            with self._lock:
                job = None
                while job is None and not self._stop.is_set():
                    for rid, rb in self._robots.items():
                        if rb.pending is not None:
                            job = (rid, rb.pending[0], rb.pending[1])
                            rb.pending = None
                            break
                    else:
                        self._lock.wait(timeout=1.0)
                if job is None:
                    return
                self._busy = True
            try:
                self.decide(*job)
            except Exception as e:     # a bug in one decision must not end the service
                with self._lock:
                    self._counts["errors"] += 1
                    self._last_error = f"{type(e).__name__}: {e}"
                self.log(f"decision {job[1].decision_id} of {job[0]}: unexpected {type(e).__name__}: {e}")
            finally:
                with self._lock:
                    self._busy = False
                    self._lock.notify_all()
            self._maybe_log_status()

    def _finish(self, rb: _Robot, msg: pb.ExploreCandidates, outcome: str, **more: Any) -> None:
        """Count how a decision ended, keep it in the recent list and (for what was not sent) in the history."""
        with self._lock:
            self._counts[outcome] += 1
            self._recent.append({"decision_id": msg.decision_id, "outcome": outcome, **more})
            if outcome != "sent":
                rb.history.record_failed(msg.decision_id, outcome + (": " + str(more["why"]) if more.get("why") else ""))

    def decide(self, rid: str, msg: pb.ExploreCandidates, arrived: float) -> None:
        """One offer, whole path: the brief, the model, the validation, and the publish if (and only if) it is valid and in
        time. Public for the tests; the worker calls it."""
        with self._lock:
            rb = self._robot(rid)
        deadline = arrived + msg.wait_s - self.s.margin_s
        budget = deadline - time.monotonic()
        ids = [c.id for c in brief.offered(msg)]
        if not ids:
            return self._finish(rb, msg, "no_candidates")
        if budget < self.s.min_budget_s:
            return self._finish(rb, msg, "no_time", budget_s=round(budget, 2))
        with self._lock:
            map_ok = rb.mirror.revision and rb.mirror.map_id == msg.map_id
        if not map_ok and self.s.picture and time.monotonic() - rb.asked_map_at > 10.0:
            rb.asked_map_at = time.monotonic()
            self._fetch_map(rid, rb, min(self.s.map_query_s, budget / 3))
        with self._lock:
            have_map = bool(rb.mirror.revision and rb.mirror.map_id == msg.map_id)
            occ = rb.mirror.array("occupancy") if have_map else None
            cell_m = rb.mirror.cell_m
            objects = list(rb.objects) if rb.objects_map == msg.map_id else []
            past = rb.history.past(time.monotonic(), self.s.history_lines)
            trail = list(rb.trail)
            if not trail and rb.pose is not None:
                trail = [(rb.pose.map_pose.x_m, rb.pose.map_pose.y_m)]
        self.book.note_map(rid, msg.map_id)
        held = self.book.held(rid)
        text, _src, _who = self._goal_in_force(held)      # the file is re-read here if it changed
        settings = ask.Settings(picture=self.s.picture and occ is not None, allow_end=self.s.allow_end,
                                show_own=self.s.show_own, history_lines=self.s.history_lines, margin_s=self.s.margin_s,
                                goal=text, hints=[h.text for h in held.hints])
        if self.s.picture and occ is None:
            with self._lock:
                self._counts["text_only_no_map"] += 1
        res = ask.ask(self.model, msg, occupancy=occ, cell_m=cell_m, objects=objects, past=past, trail=trail,
                      settings=settings, timeout_s=deadline - time.monotonic())
        now = time.monotonic()
        with self._lock:
            self._counts["asked"] += 1
            newer = rb.pending is not None or rb.history.last_id > msg.decision_id
        if res.verdict is None:
            self._failed(res.error)
            return self._finish(rb, msg, "failed", why=res.error, seconds=round(res.wall_s, 2))
        self._recovered()
        with self._lock:
            self._seconds = (self._seconds + [res.wall_s])[-100:]
        if not res.verdict.ok:
            with self._lock:
                self._last_error = f"invalid answer: {res.verdict.why}: {res.answer.content[:120]!r}"
            return self._finish(rb, msg, "invalid", why=res.verdict.why, seconds=round(res.wall_s, 2))
        if newer:
            return self._finish(rb, msg, "outdated", seconds=round(res.wall_s, 2))
        if now > deadline:
            return self._finish(rb, msg, "late", seconds=round(res.wall_s, 2), over_s=round(now - deadline, 2))
        v = res.verdict
        took = now - arrived
        choice = pb.ExploreChoice(director=self.who, decision_id=msg.decision_id, candidate_id=v.candidate, end=v.end,
                                  reason=v.reason, took_s=took, map_id=msg.map_id)
        self.bus.publish(robo_bus.map_choice_key(rid), choice)
        with self._lock:
            rb.history.record_sent(msg.decision_id, v.candidate, v.end, v.reason, took)
            rb.last_decision = (msg.decision_id, v.candidate, v.end, v.reason)
        self._finish(rb, msg, "sent", candidate=v.candidate, end=v.end, reason=v.reason, seconds=round(took, 2))
        self._state_wake.set()

    def _fetch_map(self, rid: str, rb: _Robot, timeout_s: float) -> None:
        """The whole map, by the query of docs/interfaces.md section 9, for an offer that came before the first full map."""
        try:
            for m in self.bus.request_all(robo_bus.map_tiles_key(rid), pb.MapRequest(), pb.MapTiles, timeout_s):
                with self._lock:
                    rb.mirror.apply(m)
        except Exception as e:
            self.log(f"map query of {rid}: {type(e).__name__}: {e}")

    # -- status ------------------------------------------------------------------------------------------
    def _failed(self, error: str) -> None:
        with self._lock:
            self._counts["model_failures"] += 1
            first = not self._failing
            self._failing, self._last_error = True, error
        if first:
            self.log(f"model failing: {error}")
            self._note(f"model or endpoint failing, the robot takes its own choices: {error}")

    def _recovered(self) -> None:
        with self._lock:
            was, self._failing = self._failing, False
        if was:
            self.log("model answering again")
            self._note("model answering again")

    def _note(self, text: str) -> None:
        try:
            self.bus.publish(robo_bus.session_key("note"), pb.Note(author=NOTE_AUTHOR, text=text[:400]))
        except Exception as e:
            self.log(f"note not published: {e}")

    # -- what the operator wants, and the state published ------------------------------------------------
    def _goal_in_force(self, held: instructions.Held) -> tuple[str, int, str]:
        """(text, GoalSource, who set it): the console's goal, else the file's, else the argument's, else none."""
        if held.goal:
            return held.goal, pb.GOAL_SOURCE_CONSOLE, held.goal_sender
        g = self.goals.current()
        return g.text, _GOAL_SOURCES[g.source], ""

    def state_message(self, rid: str) -> pb.DirectorState:
        """What this director holds for the robot, as `DirectorState` (docs/interfaces.md section 11)."""
        held = self.book.held(rid)
        text, src, who = self._goal_in_force(held)
        base = self.goals.current()
        with self._lock:
            rb = self._robots.get(rid)
            last = rb.last_decision if rb else None
            counts = dict(self._counts)
            error = self._last_error
        msg = pb.DirectorState(director=self.who, model=self.model.model, goal=text, goal_source=src, goal_sender=who,
                               fallback_goal=base.text, fallback_source=_GOAL_SOURCES[base.source], map_id=held.map_id,
                               last_instruction=held.last, offers=counts.get("offers", 0), sent=counts.get("sent", 0),
                               not_sent=sum(counts.get(k, 0) for k in _NOT_SENT), last_error=error[:300],
                               started_ns=self._started_ns)
        for h in held.hints:
            msg.hints.add(text=h.text, sender=h.sender, time_ns=h.time_ns)
        if last:
            msg.last_decision_id, msg.last_candidate_id, msg.last_end, msg.last_reason = last
        return msg

    def _state_loop(self) -> None:
        while not self._stop.is_set():
            self._state_wake.wait(STATE_POLL_S)
            self._state_wake.clear()
            if self._stop.is_set():
                return
            try:
                self.publish_states()
            except Exception as e:       # publishing the view must never end the service
                self.log(f"state not published: {type(e).__name__}: {e}")

    def publish_states(self, now: float | None = None) -> int:
        """Publishes a robot's `DirectorState` when it differs from the last one sent or STATE_EVERY_S has passed; returns
        how many. The loop calls it; the tests do too."""
        now = time.monotonic() if now is None else now
        with self._lock:
            rids = [rid for rid, rb in self._robots.items() if rb.known]
        sent = 0
        for rid in rids:
            msg = self.state_message(rid)
            body = msg.SerializeToString()
            last = self._state_sent.get(rid)
            if last is not None and last[0] == body and now - last[1] < STATE_EVERY_S:
                continue
            self.bus.publish(robo_bus.map_director_key(rid), msg)
            self._state_sent[rid] = (body, now)
            sent += 1
        return sent

    def status(self) -> dict[str, Any]:
        g = self.goals.current()
        with self._lock:
            secs = sorted(self._seconds)
            return {"state": "failing" if self._failing else ("deciding" if self._busy else "idle"),
                    "model": self.model.model, "host": self.model.host, "director": self.who,
                    "think": self.model.think, "picture": self.s.picture, "allow_end": self.s.allow_end,
                    "goal": g.text, "goal_source": g.source,
                    "last_error": self._last_error, "counts": dict(self._counts),
                    "seconds_median": round(secs[len(secs) // 2], 2) if secs else None,
                    "seconds_p95": round(secs[min(len(secs) - 1, int(len(secs) * 0.95))], 2) if secs else None,
                    "robots": {rid: self._robot_status(rid, rb) for rid, rb in self._robots.items()},
                    "recent": list(self._recent)}

    def _robot_status(self, rid: str, rb: _Robot) -> dict[str, Any]:
        """One robot's part of `status()` (the lock is held). `goal` here is the goal in force for the robot (the console's,
        else the file's, else the argument's); the top level's `goal` is the file's or the argument's alone."""
        held = self.book.held(rid)
        text, src, who = self._goal_in_force(held)
        return {"decisions": len(rb.history.decisions), "map_id": rb.history.map_id, "goal": text,
                "goal_source": pb.GoalSource.Name(src).removeprefix("GOAL_SOURCE_").lower(), "goal_sender": who,
                "hints": [h.text for h in held.hints], "instructions_map_id": held.map_id}

    def _maybe_log_status(self) -> None:
        now = time.monotonic()
        if now - self._last_status_log >= STATUS_LOG_S:
            self._last_status_log = now
            self.log("status " + json.dumps(self.status(), sort_keys=True))

    @staticmethod
    def log(text: str) -> None:
        print(f"director: {text}", file=sys.stderr, flush=True)

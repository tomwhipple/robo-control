"""The explore director: a robot's candidates in, a choice out (docs/director.md).

    python -m robo.director [--host URL] [--model NAME] [--robot ID] [--no-picture] ...

Follows `<ns>/robot/<id>/map/candidates` (the offer a robot's mapper makes before each choice in a run whose director is
external), and `map/tiles`, `pose`, `map/objects`, `map/status` of the same robot, and keeps the run's history. For each
offer it asks the local model (ask.py), validates the answer against the offered ids and publishes an `ExploreChoice`
on `<ns>/robot/<id>/map/choice` before the offer's `wait_s` runs out. It also follows `map/instruction` (an operator's goal
and hints, instructions.py) and publishes what it holds as `DirectorState` on `map/director`. It answers questions about
what a robot and the lab cameras see (`map/ask`, questions.py), and publishes each answer on `map/answer` for the record. It
publishes nothing else, and no command.

The rule that matters: a choice is sent only when it is valid and in time. A model that fails, answers late or answers
something that is not one of the offered ids is counted, and nothing is sent: the robot then takes its own choice
(docs/interfaces.md section 11). Never a late answer, never a made-up one. One request is in flight at a time, and only the
newest offer is worked on; a question waits for the worker too, behind any offer.
"""
from __future__ import annotations

import collections
import json
import sys
import threading
import time
import urllib.parse
from dataclasses import dataclass, field
from typing import Any

import robo_v1_pb2 as pb
from robo import bus as robo_bus
from robo import egress, slam
from robo.director import ask, brief, goal, history, instructions, ollama, questions, render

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
    # Questions (questions.py)
    ask_timeout_s: float = 30.0     # a question's whole work: the pictures, the model, the reply
    ask_num_predict: int = questions.NUM_PREDICT
    lab_cameras: dict[str, str] = field(default_factory=dict)   # --camera NAME=URL
    lab_cameras_file: bool = True   # also the cameras of cameras.json in the settings directory, read at each question
    questions_max: int = 4          # questions waiting at once; more are answered "busy" at once


@dataclass
class _Question:
    rid: str
    msg: pb.DirectorQuestion
    arrived: float
    done: threading.Event = field(default_factory=threading.Event)
    answer: pb.DirectorAnswer | None = None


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
        # for questions: the robot's cameras (Info), its newest keyframes, what it measures
        self.cameras: dict[str, str] = {}
        self.keyframes: collections.deque[pb.Keyframe] = collections.deque(maxlen=questions.KEYFRAMES_MAX)
        self.pose_at = 0.0                                  # monotonic receipt of `pose`
        self.status: pb.MapStatus | None = None
        self.lab_pose: pb.LabPose | None = None
        self.lab_pose_at = 0.0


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
        self._questions: collections.deque[_Question] = collections.deque()

    # -- bus ---------------------------------------------------------------------------------------------
    def start(self) -> "Director":
        key = robo_bus.robot_key
        self.bus.subscribe(key("*", "map/candidates"), self._on_candidates, pb.ExploreCandidates)
        self.bus.subscribe(key("*", "map/tiles"), self._on_tiles, pb.MapTiles)
        self.bus.subscribe(key("*", "pose"), self._on_pose, pb.PoseEstimate)
        self.bus.subscribe(key("*", "map/objects"), self._on_objects, pb.MapObjects)
        self.bus.subscribe(key("*", "map/status"), self._on_status, pb.MapStatus)
        self.bus.subscribe(key("*", "map/instruction"), self._on_instruction, pb.DirectorInstruction)
        self.bus.subscribe(key("*", "info"), self._on_info, pb.Info)
        self.bus.subscribe(key("*", "map/keyframe"), self._on_keyframe, pb.Keyframe)
        self.bus.subscribe(robo_bus.lab_key("pose/*"), self._on_lab_pose, pb.LabPose)
        self.bus.serve(key("*", "map/ask"), self._on_question, pb.DirectorQuestion, keyed=True)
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
        if rid and msg.HasField("map_pose"):    # without one it is no pose (interfaces.md section 9): the last one ages
            with self._lock:
                rb = self._robot(rid)
                rb.pose = msg
                rb.pose_at = time.monotonic()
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
                rb.status = msg
                rb.history.status(msg)
            self.book.note_map(rid, msg.map_id)

    def _on_info(self, key: str, msg: pb.Info) -> None:
        rid = self._robot_of(key)
        if rid and rid != "lab":                # "lab" is the lab's own cameras' id, not a robot (interfaces.md section 6)
            with self._lock:
                self._robot(rid).cameras = dict(msg.cameras)

    def _on_keyframe(self, key: str, msg: pb.Keyframe) -> None:
        rid = self._robot_of(key)
        if rid:
            with self._lock:
                rb = self._robot(rid)
                if rb.keyframes and rb.keyframes[-1].map_id != msg.map_id:
                    rb.keyframes.clear()
                rb.keyframes.append(msg)

    def _on_lab_pose(self, key: str, msg: pb.LabPose) -> None:
        rid = msg.robot_id or key.rsplit("/", 1)[-1]
        if rid and (self.s.robots is None or rid in self.s.robots):
            with self._lock:
                rb = self._robot(rid)
                rb.lab_pose, rb.lab_pose_at = msg, time.monotonic()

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

    def _on_question(self, key: str, msg: pb.DirectorQuestion) -> list[pb.DirectorAnswer]:
        """A question (a query on `map/ask`): queued for the worker, answered when it is done. A robot this director does
        not serve (`--robot`) gets no reply from it."""
        rid = self._robot_of(key)
        if not rid:
            return []
        job = _Question(rid, msg, time.monotonic())
        with self._lock:
            self._counts["questions"] += 1
            full = len(self._questions) >= self.s.questions_max
            if not full:
                self._questions.append(job)
                self._lock.notify_all()
        if full:
            ans = self._answer_base(job)
            ans.error = f"busy: {self.s.questions_max} questions are waiting already; ask again in a moment"
            return [self._finish_question(job, ans)]
        if not job.done.wait(self.s.ask_timeout_s + 60.0):        # the worker is stuck behind something: say so
            ans = self._answer_base(job)
            ans.error = "the director did not get to the question in time"
            return [ans]
        return [job.answer] if job.answer is not None else []

    def idle(self) -> bool:
        with self._lock:
            return not self._busy and not self._questions and all(rb.pending is None for rb in self._robots.values())

    # -- the worker --------------------------------------------------------------------------------------
    def _work_loop(self) -> None:
        while not self._stop.is_set():
            with self._lock:
                job: Any = None
                while job is None and not self._stop.is_set():
                    for rid, rb in self._robots.items():        # an offer first: a robot is waiting for it
                        if rb.pending is not None:
                            job = (rid, rb.pending[0], rb.pending[1])
                            rb.pending = None
                            break
                    else:
                        if self._questions:
                            job = self._questions.popleft()
                        else:
                            self._lock.wait(timeout=1.0)
                if job is None:
                    return
                self._busy = True
            try:
                if isinstance(job, _Question):
                    self.answer_question(job)
                else:
                    self.decide(*job)
            except Exception as e:     # a bug in one decision must not end the service
                with self._lock:
                    self._counts["errors"] += 1
                    self._last_error = f"{type(e).__name__}: {e}"
                if isinstance(job, _Question):
                    self.log(f"question {job.msg.question_id} from {job.msg.sender!r}: unexpected {type(e).__name__}: {e}")
                    ans = self._answer_base(job)
                    ans.error = f"the director failed: {type(e).__name__}: {e}"[:300]
                    self._finish_question(job, ans)
                else:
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

    # -- questions (questions.py, docs/director.md "Questions") -----------------------------------------------
    def _answer_base(self, job: _Question) -> pb.DirectorAnswer:
        return pb.DirectorAnswer(question_id=job.msg.question_id, sender=goal.clean(job.msg.sender, None, 80),
                                 question=questions.clean_question(job.msg.text), director=self.who, model=self.model.model,
                                 seconds=time.monotonic() - job.arrived)

    def _finish_question(self, job: _Question, ans: pb.DirectorAnswer) -> pb.DirectorAnswer:
        """Count it, log it in words, publish it on `map/answer` (the record) and hand it to the waiting query."""
        ans.seconds = time.monotonic() - job.arrived
        with self._lock:
            self._counts["answered" if ans.ok else "question_failed"] += 1
        said = f"{ans.text[:160]!r}" if ans.ok else f"no answer: {ans.error[:160]}"
        self.log(f"question {ans.question_id} from {ans.sender!r} about {job.rid} answered in {ans.seconds:.1f} s: {said}")
        try:
            self.bus.publish(robo_bus.map_answer_key(job.rid), ans)
        except Exception as e:
            self.log(f"answer not published: {type(e).__name__}: {e}")
        job.answer = ans
        job.done.set()
        return ans

    def _lab_cameras(self) -> dict[str, str]:
        cams: dict[str, str] = {}
        if self.s.lab_cameras_file:
            try:
                from robo.console.cameras import load_cameras      # cameras.json; no Qt in that module's import
                cams.update(load_cameras())
            except Exception as e:
                self.log(f"lab cameras not read: {type(e).__name__}: {e}")
        cams.update(self.s.lab_cameras)
        return cams

    def _map_picture(self, rid: str, rb: _Robot, budget_s: float) -> questions.Picture:
        with self._lock:
            have = bool(rb.mirror.revision)
        if not have and time.monotonic() - rb.asked_map_at > 10.0:
            rb.asked_map_at = time.monotonic()
            self._fetch_map(rid, rb, min(self.s.map_query_s, budget_s))
        with self._lock:
            if not rb.mirror.revision:
                return questions.Picture(pb.ASK_VIEW_MAP, "map", note="no map heard from the robot")
            occ = rb.mirror.array("occupancy")
            cell_m, map_id, rev = rb.mirror.cell_m, rb.mirror.map_id, rb.mirror.revision
            pose = None                         # no pose on this map: the picture has no rover in it
            if rb.pose is not None and rb.pose.map_id == map_id:
                pose = pb.Pose2D()
                pose.CopyFrom(rb.pose.map_pose)
            trail = list(rb.trail)
            objects = list(rb.objects) if rb.objects_map == map_id else []
        png = render.render_png(occ, cell_m, pose, [], trail, objects)
        return questions.Picture(pb.ASK_VIEW_MAP, f"map {map_id} revision {rev}", png, time.time_ns(), "drawn",
                                 rover_drawn=pose is not None)

    def answer_question(self, job: _Question) -> pb.DirectorAnswer:
        """One question, whole path: the egress check, the pictures, the model, the reply and the record. Public for the
        tests; the worker calls it. Never sends a picture anywhere but the model, and only one that is local."""
        q, rid = job.msg, job.rid
        ans = self._answer_base(job)
        deadline = job.arrived + self.s.ask_timeout_s
        if not ans.question:
            ans.error = "no question: the text is empty"
            return self._finish_question(job, ans)
        views = questions.views_of(q)
        self.log(f"question {q.question_id} from {ans.sender!r} about {rid} "
                 f"({', '.join(questions.VIEW_TEXT[v] for v in views)}): {ans.question!r}")
        # Pictures go to the model only: it must be local (robo.egress) before a single frame is even fetched.
        try:
            egress.require_pictures_ok(self.model.host, self.model.model, "pictures", timeout_s=3.0)
        except egress.ImageEgressRefused as e:
            ans.error = str(e)[:300]
            return self._finish_question(job, ans)
        except egress.VerdictUnavailable as e:
            ans.error = f"the model's endpoint did not say whether the model is local, so no picture is sent: {e}"[:300]
            self._failed(str(e))
            return self._finish_question(job, ans)
        with self._lock:
            rb = self._robot(rid)
            robot_cams = sorted(rb.cameras.items())[:questions.ROBOT_CAMERAS_MAX]
            kfs = list(rb.keyframes)[-questions.keyframes_of(q):]
            ans.map_id = rb.status.map_id if rb.status is not None else (rb.pose.map_id if rb.pose is not None else "")
        jobs: list = []
        if pb.ASK_VIEW_ROBOT in views:
            jobs += [lambda n=n, u=u: questions.camera_frame(pb.ASK_VIEW_ROBOT, n, u) for n, u in robot_cams]
        if pb.ASK_VIEW_LAB in views:
            jobs += [lambda n=n, u=u: questions.camera_frame(pb.ASK_VIEW_LAB, n, u)
                     for n, u in sorted(self._lab_cameras().items())[:questions.LAB_CAMERAS_MAX]]
        if pb.ASK_VIEW_KEYFRAMES in views:
            jobs += [lambda k=k: questions.keyframe_picture(k) for k in reversed(kfs)]
        pics = questions.fetch_all(jobs, questions.FRAME_TIMEOUT_S) if jobs else []
        if pb.ASK_VIEW_ROBOT in views and not robot_cams:
            pics.insert(0, questions.Picture(pb.ASK_VIEW_ROBOT, "camera", note="the robot announces no camera (Info.cameras)"))
        if pb.ASK_VIEW_LAB in views and not any(p.view == pb.ASK_VIEW_LAB for p in pics):
            pics.append(questions.Picture(pb.ASK_VIEW_LAB, "cameras", note="no lab camera configured (cameras.json, --camera)"))
        if pb.ASK_VIEW_KEYFRAMES in views and not kfs:
            pics.append(questions.Picture(pb.ASK_VIEW_KEYFRAMES, "keyframes", note="no keyframe heard on this map"))
        if pb.ASK_VIEW_MAP in views:
            pics.append(self._map_picture(rid, rb, max(0.2, deadline - time.monotonic())))
        sent: list[questions.Picture] = []
        images: list[bytes] = []
        for p in pics:
            if p.data is not None:
                try:
                    images.append(questions.shrink(p.data))
                    sent.append(p)
                except Exception as e:
                    p.data, p.note = None, f"not a picture: {type(e).__name__}"
        ans.frames.extend(p.frame(any(p is s for s in sent)) for p in pics)
        with self._lock:
            now = time.monotonic()
            ans.measured.extend(questions.measured_lines(
                rb.pose, now - rb.pose_at if rb.pose is not None else None, rb.status,
                rb.lab_pose, now - rb.lab_pose_at if rb.lab_pose is not None else None))
        if not sent:
            ans.error = "no picture could be had: " + "; ".join(f"{p.name}: {p.note}" for p in pics)[:280]
            return self._finish_question(job, ans)
        left = deadline - time.monotonic()
        if left < 1.0:
            ans.error = f"no time left for the model after the pictures ({self.s.ask_timeout_s:g} s)"
            return self._finish_question(job, ans)
        prompt = questions.prompt_text(ans.question, rid, sent, time.time_ns())
        t0 = time.monotonic()
        try:
            reply = self.model.question(questions.system_text(), prompt, images, left, self.s.ask_num_predict)
        except ollama.ModelError as e:
            ans.model_s = time.monotonic() - t0
            ans.error = str(e)[:300]
            if not isinstance(e, ollama.PicturesRefused):
                self._failed(str(e))
            return self._finish_question(job, ans)
        self._recovered()
        ans.model_s = time.monotonic() - t0
        text = " ".join(reply.content.split())[:1200]
        if not text:
            ans.error = f"the model gave no words (done_reason {reply.done_reason or '?'})"
        else:
            ans.ok, ans.text = True, text
        return self._finish_question(job, ans)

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

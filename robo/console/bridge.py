"""Bus messages into the GUI thread: Zenoh callbacks emit Qt signals, delivered as queued calls."""
from __future__ import annotations

import threading

from PyQt6.QtCore import QObject, pyqtSignal

import robo_v1_pb2 as pb
from robo import bus as busmod
from robo.director import questions

ROBOT_TOPICS = ("state", "info", "event", "control/state", "control/request", "cmd/stop")
# A robot's own pose and map (docs/interfaces.md section 9); the Map tab shows once any of them arrives.
MAP_TOPICS = ("pose", "map/tiles", "map/stations", "map/keyframe", "map/objects")
FETCH_TIMEOUT_S = 4.0
SAVED_FETCH_TIMEOUT_S = 20.0      # a saved map is read from the robot's card first, one at a time (B's waits behind A's) (rover-bot#164)
# What the robot's mapper says about itself (docs/interfaces.md section 10); a robot without one never publishes it.
MAP_STATUS_TOPIC = "map/status"
SESSION_TOPICS = ("state", "note")


class BusBridge(QObject):
    state = pyqtSignal(object)
    info = pyqtSignal(object)
    event = pyqtSignal(object)
    control = pyqtSignal(object)
    request = pyqtSignal(object)
    stop = pyqtSignal(object)
    session = pyqtSignal(object)
    note = pyqtSignal(object)
    pose = pyqtSignal(object)
    map_tiles = pyqtSignal(object)
    map_stations = pyqtSignal(object)
    map_keyframe = pyqtSignal(object)
    map_objects = pyqtSignal(object)
    map_status = pyqtSignal(object)
    map_trail = pyqtSignal(object)           # the robot's own path history (MapTrail), pushed or answered
    saved_map_tiles = pyqtSignal(object)     # a saved map's grid asked for by name (MapTiles of an answer, never the live map's)
    saved_map_fetching = pyqtSignal(str, bool)   # (name, True) a fetch of it began, (name, False) it is over (after its answers)
    director_state = pyqtSignal(object)
    director_answer = pyqtSignal(object)     # a director's answer to a question, any asker's (the Map tab lists them)
    map_candidates = pyqtSignal(object)      # the frontiers the mapper offers before a choice (the Map tab draws them)
    map_choice = pyqtSignal(object)          # the director's answer to one
    map_camera_view = pyqtSignal(object)
    rec_events = pyqtSignal(object)          # the run's record: the time-of-flight frames are in it (tof.py)
    object_edit_ack = pyqtSignal(object)     # the labeller's answer to an ObjectEdit (any console's: the tab matches its own)
    object_edit_log = pyqtSignal(object)     # the labeller's list of the edits of this map
    lab_pose = pyqtSignal(object)

    def __init__(self, bus: busmod.Bus, robot_id: str, parent: QObject | None = None) -> None:
        super().__init__(parent)
        self._closed = False
        self._bus, self._robot_id = bus, robot_id
        self._fetching = False
        self._fetching_trail = False
        self._fetching_saved: set[str] = set()
        signals = {"state": self.state, "info": self.info, "event": self.event, "control/state": self.control,
                   "control/request": self.request, "cmd/stop": self.stop}
        for topic in ROBOT_TOPICS:
            bus.subscribe(busmod.robot_key(robot_id, topic), self._forward(signals[topic]))
        for topic, sig in zip(SESSION_TOPICS, (self.session, self.note)):
            bus.subscribe(busmod.session_key(topic), self._forward(sig))
        for topic, sig in zip(MAP_TOPICS, (self.pose, self.map_tiles, self.map_stations, self.map_keyframe,
                                           self.map_objects)):
            bus.subscribe(busmod.robot_key(robot_id, topic), self._forward(sig))
        bus.subscribe(busmod.map_status_key(robot_id), self._forward(self.map_status))
        bus.subscribe(busmod.map_trail_key(robot_id), self._forward(self.map_trail))
        bus.subscribe(busmod.map_director_key(robot_id), self._forward(self.director_state))   # the explore director's view
        bus.subscribe(busmod.map_answer_key(robot_id), self._forward(self.director_answer))
        bus.subscribe(busmod.map_candidates_key(robot_id), self._forward(self.map_candidates))
        bus.subscribe(busmod.map_choice_key(robot_id), self._forward(self.map_choice))
        bus.subscribe(busmod.map_camera_view_key(robot_id), self._forward(self.map_camera_view))
        bus.subscribe(busmod.rec_events_key(robot_id), self._forward(self.rec_events))
        bus.subscribe(busmod.lab_pose_key(robot_id), self._forward(self.lab_pose))
        bus.subscribe(busmod.map_object_edit_ack_key(robot_id), self._forward(self.object_edit_ack))
        bus.subscribe(busmod.robot_key(robot_id, "map/object_edits"), self._forward(self.object_edit_log))

    def send_object_edit(self, msg: pb.ObjectEdit) -> None:
        """An operator's combine, separate or undo for the labeller. Publishing is quick (the bus queues it); the answer
        comes back as `object_edit_ack`."""
        if not self._closed:
            self._bus.publish(busmod.map_object_edit_key(self._robot_id), msg)

    def send_instruction(self, msg: pb.DirectorInstruction) -> None:
        """An operator's goal, hint or clear for the explore director (docs/director.md). Not for the robot."""
        if not self._closed:
            self._bus.publish(busmod.map_instruction_key(self._robot_id), msg)

    def ask_director(self, q: pb.DirectorQuestion) -> None:
        """A question for the director (docs/director.md "Questions"): a query, on a thread of its own. The answer comes
        back through `director_answer` (the reply, and the copy the director publishes, which the tab takes once); no reply at
        all comes back as an answer that says so."""
        if self._closed:
            return
        key = busmod.map_ask_key(self._robot_id)

        def run() -> None:
            try:
                ans = self._bus.request(key, q, pb.DirectorAnswer, questions.ASK_TIMEOUT_S)
            except Exception:
                ans = None                 # the bus closed under it
            if ans is None:
                ans = pb.DirectorAnswer(question_id=q.question_id, sender=q.sender, question=q.text, ok=False,
                                        error=f"no director answered within {questions.ASK_TIMEOUT_S:g} s: python -m "
                                              "robo.director is not running, not on this bus, or not serving this robot")
            self._forward(self.director_answer)(key, ans)

        threading.Thread(target=run, name="director-ask", daemon=True).start()

    def send_map_command(self, cmd: pb.MapCommand) -> None:
        """A command to the robot's mapper (explore, stop exploring, new map, save). Publishing is quick and the
        robot's answer is the next MapStatus, so it is made on the caller's thread."""
        if not self._closed:
            self._bus.publish(busmod.map_command_key(self._robot_id), cmd)

    def _forward(self, signal):
        def cb(_key: str, msg: object) -> None:
            if self._closed:
                return
            try:
                signal.emit(msg)
            except RuntimeError:  # the window is gone
                self._closed = True
        return cb

    def fetch_map(self) -> bool:
        """Ask the robot for its whole map (a query on map/tiles); the replies come back through `map_tiles` like any
        other. On a thread of its own, one at a time; False when one is already out."""
        if self._closed or self._fetching:
            return False
        self._fetching = True

        def run() -> None:
            try:
                for msg in self._bus.request_all(busmod.map_tiles_key(self._robot_id), pb.MapRequest(),
                                                 pb.MapTiles, FETCH_TIMEOUT_S):
                    self._forward(self.map_tiles)(busmod.map_tiles_key(self._robot_id), msg)
            except Exception:
                pass                       # nobody answered or the bus closed: the next full message settles it
            finally:
                self._fetching = False

        threading.Thread(target=run, name="map-fetch", daemon=True).start()
        return True

    def fetch_trail(self) -> bool:
        """Ask the robot for its path history (a query on map/trail); the reply comes back through `map_trail`. On a thread of
        its own, one at a time; False when one is already out. No answer is not an error: the next push settles it."""
        if self._closed or self._fetching_trail:
            return False
        self._fetching_trail = True

        def run() -> None:
            try:
                key = busmod.map_trail_key(self._robot_id)
                for msg in self._bus.request_all(key, pb.MapRequest(), pb.MapTrail, FETCH_TIMEOUT_S):
                    self._forward(self.map_trail)(key, msg)
            except Exception:
                pass
            finally:
                self._fetching_trail = False

        threading.Thread(target=run, name="trail-fetch", daemon=True).start()
        return True

    def fetch_saved_map(self, name: str) -> bool:
        """Ask the robot for the grid of the saved map called `name` (a query on map/tiles with MapRequest.saved_map, rover-bot#164: the
        join preview). The replies come back through `saved_map_tiles`, apart from the live map's. On a thread of its own, one at a time a
        name; False when one is out for it. No answer (a robot without that map) is not an error: the asker asks again or gives up."""
        if self._closed or not name or name in self._fetching_saved:
            return False
        self._fetching_saved.add(name)
        self.saved_map_fetching.emit(name, True)

        def run() -> None:
            try:
                key = busmod.map_tiles_key(self._robot_id)
                req = pb.MapRequest(saved_map=name, layers=["occupancy"])
                for msg in self._bus.request_all(key, req, pb.MapTiles, SAVED_FETCH_TIMEOUT_S):
                    self._forward(self.saved_map_tiles)(key, msg)
            except Exception:
                pass
            finally:
                self._fetching_saved.discard(name)
                if not self._closed:
                    try:
                        self.saved_map_fetching.emit(name, False)   # (queued after the answers: the tab takes them first)
                    except RuntimeError:  # the window is gone
                        self._closed = True

        threading.Thread(target=run, name="saved-map-fetch", daemon=True).start()
        return True

    def close(self) -> None:
        self._closed = True

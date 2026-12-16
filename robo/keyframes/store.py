"""The keyframe store: JPEGs on disk by robot, map and keyframe id, and the lookups the HTTP side makes.

Two roots. The mirror's own store, `<store>/<robot>/<map_id>/<keyframe_id>.jpg`, which the service fills from the bus,
and the maps pulled from the rover (`make pull-maps` in rover-bot), `<maps>/<map_id>/objects/kf-<id, 6 digits>.jpg`.
The second is a copy of the rover's own files, read only as the fallback: a picture served from it says so (the
`X-Keyframe-Source: pulled-map` header, a log line for the first of each map, and `/health`'s `pulled_maps`).
Every name that reaches a path is checked against a strict character set first and the file is opened without
following a symlink and only if it is a regular file inside its root (`open_jpeg`).
"""
from __future__ import annotations

import io
import os
import re
import stat
import sys
import threading
import time
from pathlib import Path

DEFAULT_STORE = Path.home() / "rover-data" / "keyframe-mirror"
DEFAULT_MAPS = Path.home() / "rover-data" / "maps"
DEFAULT_CAP_BYTES = 5 << 30
MAX_JPEG_BYTES = 8 << 20

ROBOT_RE = re.compile(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}")
MAP_RE = re.compile(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}")
KID_RE = re.compile(r"[0-9]{1,9}")
PULLED_RE = re.compile(r"kf-([0-9]{1,9})\.jpg")
# Where a served picture came from (the X-Keyframe-Source header): the mirror's store, filled from the robot's stream,
# or a map pulled from the rover, read only as the fallback until rover-bot#163 step 10 retires pull-maps.
SOURCE_MIRROR = "mirror"
SOURCE_PULLED = "pulled-map"
PULLED_NOTE = "a copy of the rover's own map store (pull-maps), the fallback until rover-bot#163 step 10 retires it"


def log(text: str) -> None:
    print(f"keyframes: {text}", file=sys.stderr, flush=True)


def valid_names(robot: str, map_id: str, kid: str | int | None = None) -> bool:
    """Only plain names: a letter or digit first, then letters, digits, '-' and '_'; the keyframe id digits only."""
    if not (ROBOT_RE.fullmatch(robot) and MAP_RE.fullmatch(map_id)):
        return False
    return kid is None or bool(KID_RE.fullmatch(str(kid)))


def is_jpeg(data: bytes) -> bool:
    """A whole JPEG: its markers, and Pillow can read it through (a truncated file fails here)."""
    if not (0 < len(data) <= MAX_JPEG_BYTES) or data[:3] != b"\xff\xd8\xff" or data[-2:] != b"\xff\xd9":
        return False
    try:
        from PIL import Image
        with Image.open(io.BytesIO(data)) as im:
            if im.format != "JPEG":
                return False
            im.load()
    except Exception:
        return False
    return True


def _open_regular(root: Path, rel: tuple[str, ...]) -> int | None:
    """A file descriptor for root/rel..., or None. Walks the names one directory at a time without following a
    symlink at any step, so nothing outside `root` can be reached, and accepts a regular file only."""
    # O_NONBLOCK: opening a FIFO of that name must not wait for a writer (it is refused as not a regular file).
    flags = os.O_RDONLY | os.O_NOFOLLOW | os.O_CLOEXEC | os.O_NONBLOCK
    try:
        fd = os.open(root, flags | os.O_DIRECTORY)
    except OSError:
        return None
    try:
        for i, name in enumerate(rel):
            last = i == len(rel) - 1
            nxt = os.open(name, flags if last else flags | os.O_DIRECTORY, dir_fd=fd)
            os.close(fd)
            fd = nxt
        if not stat.S_ISREG(os.fstat(fd).st_mode):
            raise OSError("not a regular file")
        return fd
    except OSError:
        os.close(fd)
        return None


class Store:
    def __init__(self, store: Path = DEFAULT_STORE, maps: Path | None = DEFAULT_MAPS, cap_bytes: int = DEFAULT_CAP_BYTES,
                 clock=time.time) -> None:
        self.store, self.cap_bytes = Path(store), cap_bytes
        self.maps = Path(maps) if maps is not None else None     # None: no pulled maps, the mirror alone
        self.clock = clock
        self._lock = threading.Lock()
        self.dropped_maps: list[str] = []
        self._pulled_served: dict[str, int] = {}

    # -- reading ----------------------------------------------------------------------------------------
    def open_jpeg_from(self, robot: str, map_id: str, kid: str | int) -> tuple[int | None, str]:
        """A read-only descriptor for the keyframe's file and where it is: SOURCE_MIRROR (the mirror's store, first)
        or SOURCE_PULLED (a map pulled from the rover, the fallback); (None, "") when neither has it (or a name is
        not a plain one)."""
        if not valid_names(robot, map_id, kid):
            return None, ""
        n = int(kid)
        fd = _open_regular(self.store, (robot, map_id, f"{n}.jpg"))
        if fd is not None:
            return fd, SOURCE_MIRROR
        fd = _open_regular(self.maps, (map_id, "objects", f"kf-{n:06d}.jpg")) if self.maps is not None else None
        return (fd, SOURCE_PULLED) if fd is not None else (None, "")

    def open_jpeg(self, robot: str, map_id: str, kid: str | int) -> int | None:
        """A read-only descriptor for the keyframe's file: the mirror's store first, then the pulled maps; None when
        neither has it (or a name is not a plain one)."""
        return self.open_jpeg_from(robot, map_id, kid)[0]

    def note_pulled_served(self, robot: str, map_id: str, kid: int) -> None:
        """A picture went out from a pulled map (robo-control#137): counted per map for the health, and the first of
        each map logged, naming it as a copy of the rover's own files."""
        key = f"{robot}/{map_id}"
        with self._lock:
            first = key not in self._pulled_served
            self._pulled_served[key] = self._pulled_served.get(key, 0) + 1
        if first:
            log(f"served keyframe {kid} of {key} from a pulled map ({self.maps}), not from the mirror: {PULLED_NOTE} "
                "(further ones of this map are counted in /health, pulled_maps)")

    def pulled_health(self) -> dict:
        """What the HTTP side served from the pulled maps since it started: the count, and per map."""
        with self._lock:
            maps = dict(self._pulled_served)
        return {"served": sum(maps.values()), "maps": maps, "note": PULLED_NOTE}

    def has(self, robot: str, map_id: str, kid: int) -> bool:
        fd = self.open_jpeg(robot, map_id, kid)
        if fd is None:
            return False
        os.close(fd)
        return True

    def ids(self, robot: str, map_id: str) -> list[int] | None:
        """The keyframe ids held for a map, both roots together; None when the names are not plain or nothing is held."""
        if not valid_names(robot, map_id):
            return None
        found: set[int] = set()
        for root, rel, rx, group in ((self.store, (robot, map_id), re.compile(r"([0-9]{1,9})\.jpg"), 1),
                                     (self.maps, (map_id, "objects"), PULLED_RE, 1)):
            if root is None:
                continue
            d = root.joinpath(*rel)
            try:
                if d.is_symlink() or not d.is_dir():
                    continue
                for e in os.scandir(d):
                    m = rx.fullmatch(e.name)
                    if m and e.is_file(follow_symlinks=False):
                        found.add(int(m.group(group)))
            except OSError:
                continue
        return sorted(found) or None

    # -- writing ----------------------------------------------------------------------------------------
    def put(self, robot: str, map_id: str, kid: int, data: bytes) -> bool:
        """Keep a JPEG. False (and nothing changes) when the names are not plain, the data is not a whole JPEG, or a
        good file is already there (a keyframe is written once; a bad file is replaced)."""
        if not valid_names(robot, map_id, kid) or not is_jpeg(data):
            return False
        with self._lock:
            d = self.store / robot / map_id
            dest = d / f"{int(kid)}.jpg"
            if dest.exists() and not dest.is_symlink():
                try:
                    if is_jpeg(dest.read_bytes()):
                        return False
                except OSError:
                    pass
            d.mkdir(parents=True, exist_ok=True)
            tmp = d / f".{int(kid)}.jpg.part"
            try:
                with open(tmp, "wb") as f:
                    f.write(data)
                    f.flush()
                    os.fsync(f.fileno())
                os.replace(tmp, dest)
            except OSError:
                try:
                    tmp.unlink()
                except OSError:
                    pass
                raise
        self.enforce_cap(keep=(robot, map_id))
        return True

    def size_bytes(self) -> int:
        return sum(s for _, _, s in self._files())

    def _files(self):
        """(path, mtime, size) of every kept JPEG."""
        try:
            for robot in os.scandir(self.store):
                if not robot.is_dir(follow_symlinks=False):
                    continue
                for m in os.scandir(robot.path):
                    if not m.is_dir(follow_symlinks=False):
                        continue
                    for f in os.scandir(m.path):
                        if f.is_file(follow_symlinks=False) and f.name.endswith(".jpg"):
                            st = f.stat(follow_symlinks=False)
                            yield Path(f.path), st.st_mtime, st.st_size
        except OSError:
            return

    def enforce_cap(self, keep: tuple[str, str] | None = None) -> list[str]:
        """Drop whole maps, the one whose newest picture is oldest first, until the store fits `cap_bytes`; never the
        map in `keep` (the one being written). Each drop is logged."""
        with self._lock:
            maps: dict[Path, list[tuple[float, int]]] = {}
            for path, mtime, size in self._files():
                maps.setdefault(path.parent, []).append((mtime, size))
            total = sum(s for v in maps.values() for _, s in v)
            dropped = []
            for d in sorted(maps, key=lambda p: max(t for t, _ in maps[p])):
                if total <= self.cap_bytes:
                    break
                if keep is not None and d == self.store / keep[0] / keep[1]:
                    continue
                size = sum(s for _, s in maps[d])
                for f in list(d.glob("*.jpg")):
                    f.unlink(missing_ok=True)
                try:
                    d.rmdir()
                except OSError:
                    pass
                total -= size
                name = f"{d.parent.name}/{d.name}"
                dropped.append(name)
                self.dropped_maps.append(name)
                log(f"store over its cap of {self.cap_bytes} bytes: dropped map {name} ({size} bytes), the oldest")
            return dropped

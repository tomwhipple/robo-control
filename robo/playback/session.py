"""A recorded session read as a script: the Intents one controller sent, and the States the robot reported.

Times are seconds from the first Intent's receipt time (`Record.log_time`, the logger host's clock),
for Intents and States alike, so the two line up with a replay that starts at its first Intent.
"""
from __future__ import annotations

from collections import Counter
from dataclasses import dataclass, field
from pathlib import Path

import robo_v1_pb2 as pb
from robo.logger.reader import iter_messages


# A running controller sends an Intent every 50 ms and the rover's firmware stops 300 ms after the last
# one it relays. A longer silence in a recording is the robot stopped (a release, a lost link, a paused
# logger), not the last command still in force.
GAP_S = 0.5
MOTION = ("linear", "angular")


class SessionError(Exception):
    pass


@dataclass
class Script:
    robot: str
    controller_id: str
    times: list[float] = field(default_factory=list)                 # s from the first Intent
    channels: list[dict[str, float]] = field(default_factory=list)   # the Intent's channels at each time
    states: list[tuple[float, pb.State]] = field(default_factory=list)
    other_controllers: dict[str, int] = field(default_factory=dict)  # Intents the script leaves out
    stops: int = 0

    @property
    def span_s(self) -> float:
        return self.times[-1] if self.times else 0.0

    def at(self, t: float) -> dict[str, float] | None:
        """The channels in force at `t` (the last Intent at or before it); None before the first.
        More than GAP_S after that Intent no further one came, so the robot had stopped: motion is zero
        (the other channels, such as the pan, hold)."""
        from bisect import bisect_right
        i = bisect_right(self.times, t) - 1
        if i < 0:
            return None
        ch = self.channels[i]
        if t - self.times[i] > GAP_S:
            ch = {k: (0.0 if k in MOTION else v) for k, v in ch.items()}
        return ch


def _active(channels: dict[str, float], motion: set[str]) -> bool:
    return any(abs(v) > 1e-6 for k, v in channels.items() if k in motion)


def load(path: str | Path, robot: str | None = None, controller: str | None = None) -> Script:
    """The script of a session directory (or .mcap file).

    `robot` is needed only when the session recorded several. Of the controllers that sent Intents the
    one that moved the robot most (or `controller`) is replayed; the others are counted, not replayed."""
    try:
        recs = [r for r in iter_messages(path) if isinstance(r.message, (pb.Intent, pb.State, pb.Stop))]
    except (OSError, ValueError, KeyError, EOFError) as err:
        raise SessionError(f"cannot read the session: {err}") from err
    ids = {r.key.split("/robot/", 1)[1].split("/", 1)[0] for r in recs if "/robot/" in r.key}
    if robot is None:
        if len(ids) != 1:
            raise SessionError(f"the session has {len(ids)} robots ({', '.join(sorted(ids)) or 'none'}); name one")
        robot = next(iter(ids))
    suffix = f"/robot/{robot}/"
    mine = [r for r in recs if suffix in r.key]
    intents = [r for r in mine if isinstance(r.message, pb.Intent) and r.key.endswith("/cmd/intent")]
    if not intents:
        raise SessionError(f"the session holds no Intent for '{robot}'")
    motion_seen: Counter[str] = Counter()
    count: Counter[str] = Counter()
    for r in intents:
        cid = r.message.controller_id
        count[cid] += 1
        if any(abs(v) > 1e-6 for k, v in r.message.channels.items() if k != "pan"):
            motion_seen[cid] += 1
    if controller is None:
        controller = max(count, key=lambda c: (motion_seen[c], count[c]))
    elif controller not in count:
        raise SessionError(f"no Intent from controller '{controller}'; the session has {', '.join(sorted(count))}")
    mine_i = [r for r in intents if r.message.controller_id == controller]
    t0 = mine_i[0].log_time
    s = Script(robot=robot, controller_id=controller,
               other_controllers={c: n for c, n in count.items() if c != controller})
    for r in mine_i:
        s.times.append((r.log_time - t0) / 1e9)
        s.channels.append({k: float(v) for k, v in r.message.channels.items()})
    for r in mine:
        if isinstance(r.message, pb.State) and r.key.endswith("/state"):
            t = (r.log_time - t0) / 1e9
            if 0.0 <= t <= s.span_s + 1.0:
                s.states.append((t, r.message))
        elif isinstance(r.message, pb.Stop) and r.log_time >= t0:
            s.stops += 1
    return s

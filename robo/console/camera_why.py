"""Why a camera pane has no picture, in the operator's words, when the console can know (robo-control#153); and which
processes of a simulator's recipe its launcher left out, and why (the Map tab says its mapper is not available).

No Qt here: `why_no_picture` gets what the window knows (is the robot heard, is it simulated, did its simulator
start without rendering) and the stream reader's own status, and returns one line, or "" when there is nothing to
add (the stream is still connecting).
"""
from __future__ import annotations

import json

# ROBO_SIM_NO_RENDER=1 in the environment of a console window means its simulator was started without rendering
# (the launcher and the lab simulator service say so: robo/launch.py, robo/labsim): the twin serves no camera pictures.
NO_RENDER_ENV = "ROBO_SIM_NO_RENDER"


def no_render_from_env(env) -> bool:
    return str(env.get(NO_RENDER_ENV, "")).strip().lower() in ("1", "true", "yes")


def no_render_env(no_render: bool) -> dict[str, str]:
    """The environment variable a simulator's console window gets when the simulator makes no camera pictures."""
    return {NO_RENDER_ENV: "1"} if no_render else {}


# ROBO_SIM_LEFT_OUT in the environment of a console window: a JSON object {process name: why} of the processes of its
# simulator's `launch.sim` recipe the launcher left out because they are not built on that machine (an `optional` process,
# docs/interfaces.md §3: the rover's mapper, roverslam, is Linux-only).
LEFT_OUT_ENV = "ROBO_SIM_LEFT_OUT"


def left_out_env(left_out: dict[str, str]) -> dict[str, str]:
    """The environment variable a simulator's console window gets when its launcher left processes out."""
    return {LEFT_OUT_ENV: json.dumps(left_out, sort_keys=True)} if left_out else {}


def left_out_from_env(env) -> dict[str, str]:
    try:
        got = json.loads(env.get(LEFT_OUT_ENV) or "{}")
    except ValueError:
        return {}
    return {str(k): str(v) for k, v in got.items()} if isinstance(got, dict) else {}


def why_no_picture(status: str, *, heard: bool, simulated: bool, no_render: bool, host: str = "") -> str:
    """The reason a camera shows no picture. `status` is the stream reader's ("connecting", "live", "no signal (...), retrying")."""
    if not heard:
        return "the robot is not heard"
    if simulated and no_render:
        return "the simulator was started without rendering, so it makes no camera pictures"
    if status == "live":
        return "connected, waiting for the first picture"
    if status.startswith("no signal"):
        if simulated:
            return "the simulator's camera stream does not answer (it may still be starting)"
        where = f"on {host}" if host else "on the robot"
        return f"the camera service {where} does not answer"
    return ""


def why_no_cameras(*, heard: bool, simulated: bool, no_render: bool) -> str:
    """The reason the pane has no camera at all (the robot's Info lists none)."""
    if not heard:
        return "the robot is not heard"
    if simulated and no_render:
        return "the simulator was started without rendering, so it makes no camera pictures"
    return "the robot announces no cameras (no camera service)"

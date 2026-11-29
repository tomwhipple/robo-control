"""Replay a recorded session's commands into a robot's simulated twin and compare.

    python -m robo.playback SESSION_DIR [--robot rover] [--report-dir DIR]

Exit codes are the runner's (robo/autonomy/runner.py): 0 played to the end, 2 no simulator to attach to or
a target that is not simulated, 3 pre-empted or STOP, 4 robot unfit too long, 5 control held, 6 robot unfit
part-way (a replay with a gap is not a replay); and playback's own: 7 the session or an input file cannot be
used (checked before the robot is driven), 8 the replay was cut short (SIGINT/SIGTERM) or the comparison
covers too little of the recording. There is no way to point it at a real robot.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

from robo.autonomy import runner
from robo.playback import compare
from robo.playback.replay import Replay
from robo.playback.session import SessionError, load

EXIT_SESSION = 7
EXIT_INCOMPLETE = 8


def parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(prog="python -m robo.playback", description=(__doc__ or "").strip().splitlines()[0])
    ap.add_argument("session", type=Path, help="a session directory (bus.mcap, manifest.json) or a .mcap file")
    ap.add_argument("--robot", default=None, help="robot id (default: the session's, if it has one)")
    ap.add_argument("--controller", default=None, help="the controller id whose Intents to replay "
                                                       "(default: the one that moved the robot most)")
    ap.add_argument("--report-dir", type=Path, help="write report.json and report.txt here")
    ap.add_argument("--pose-file", type=Path, help="the twin's pose dump to sample during the replay "
                                                   "(rover_twin.py --dump-pose-file)")
    ap.add_argument("--recorded-path", type=Path, help="JSON [[t, x, y, yaw_deg], ...] of the recorded run, t from its "
                                                        "first Intent; with --pose-file, adds the path comparison")
    t = ap.add_argument_group("target (default: the one running simulator of the robot in the registry)")
    t.add_argument("--sim-pid", type=int, help="pick the simulator whose launcher has this pid")
    t.add_argument("--endpoint", help="a bus endpoint, tcp/host:port (needs --namespace)")
    t.add_argument("--namespace", help="the bus namespace at --endpoint")
    t.add_argument("--description", help="the robot's robot.json (default: the simulator's, else the robot repo's)")
    ap.add_argument("--speed", type=float, default=runner.HARD_MAX,
                    help=f"cap on linear and angular commands (default and limit {runner.HARD_MAX})")
    ap.add_argument("--wait-limit", type=float, default=5.0, metavar="SECONDS")
    ap.add_argument("--trace", type=Path)
    return ap


def runner_args(args: argparse.Namespace, replay: Replay) -> argparse.Namespace:
    """The arguments robo.autonomy.runner reads. `real` is fixed False: playback has no way to a real robot."""
    return argparse.Namespace(
        robot=replay.script.robot, duration=replay.duration_s, real=False, endpoint=args.endpoint,
        namespace=args.namespace, sim_pid=args.sim_pid, description=args.description, wait_limit=args.wait_limit,
        summary=None, trace=args.trace, label="playback", pan_min=None, pan_max=None,
        no_real_option=True)


def build_report(replay: Replay, session: Path, code: int, recorded_path: list[Any] | None) -> dict[str, Any]:
    s = replay.script
    report: dict[str, Any] = {
        "session": str(session), "robot": s.robot, "controller_replayed": s.controller_id, "intents": len(s.times),
        "span_s": s.span_s, "exit_code": code, "states": compare.compare_states(s.states, replay.states)}
    if replay.path and recorded_path:
        report["path"] = compare.compare_paths(recorded_path, replay.path)
    report["coverage"] = compare.coverage(report, s.span_s, replay.max_t)
    return report


def read_path(path: Path) -> list[compare.Pose]:
    """A JSON list of [t, x, y, yaw_deg]; ValueError if it is anything else."""
    try:
        data = json.loads(path.read_text())
        return [(float(t), float(x), float(y), float(yaw)) for t, x, y, yaw in data]
    except (OSError, TypeError, ValueError) as err:
        raise ValueError(f"{path}: not a JSON list of [t, x, y, yaw_deg]: {err}") from err


def check_pose_file(path: Path) -> None:
    """A pose dump the twin has written: {"x", "y", "yaw_deg"}; ValueError if not."""
    try:
        p = json.loads(path.read_text())
        float(p["x"]), float(p["y"]), float(p["yaw_deg"])
    except (OSError, TypeError, ValueError, KeyError) as err:
        raise ValueError(f"{path}: not a pose file with x, y and yaw_deg: {err}") from err


def main(argv: list[str] | None = None) -> int:
    args = parser().parse_args(argv)
    try:
        script = load(args.session, args.robot, args.controller)
    except (SessionError, OSError, ValueError) as err:
        print(f"playback: {err}", file=sys.stderr)
        return EXIT_SESSION
    recorded_path = None
    try:
        if args.recorded_path:
            recorded_path = read_path(args.recorded_path)
        if args.pose_file:
            check_pose_file(args.pose_file)
    except ValueError as err:
        print(f"playback: {err}", file=sys.stderr)
        return EXIT_SESSION
    replay = Replay(script, args.pose_file)
    cap = min(abs(args.speed), runner.HARD_MAX)
    code = runner.main(replay, runner_args(args, replay), speed=cap, turn_max=cap)
    report = build_report(replay, args.session, code, recorded_path)
    if code == runner.EXIT_OK and not report["coverage"]["complete"]:
        code = EXIT_INCOMPLETE
        report["exit_code"] = code
    text = compare.format_report(report)
    print(text, flush=True)
    if args.report_dir:
        args.report_dir.mkdir(parents=True, exist_ok=True)
        (args.report_dir / "report.json").write_text(json.dumps(report, indent=1, default=str))
        (args.report_dir / "report.txt").write_text(text + "\n")
        if replay.path:
            (args.report_dir / "replayed_path.json").write_text(json.dumps(replay.path))
    return code


if __name__ == "__main__":
    sys.exit(main())

"""The console against the fake adapter, on a private namespace and loopback endpoint (no robot repo needed).

    python -m robo.testing.fake_session [--demo-agent] [--no-cameras] [--slam] [-- <console arguments>]
"""
from __future__ import annotations

import argparse
import os
import subprocess
import sys
import uuid
from pathlib import Path

from robo import bus as busmod
from robo.testing.fake_adapter import DEFAULT_DESCRIPTION, FakeAdapter, World
from robo.testing.wire import free_port

ROOT = Path(__file__).resolve().parents[2]


def main(argv: list[str] | None = None, inspect=None) -> int:
    """`inspect(adapter)` is called once the console has exited, while the adapter still holds what it
    received."""
    argv = list(sys.argv[1:] if argv is None else argv)
    console_args: list[str] = []
    if "--" in argv:
        i = argv.index("--")
        argv, console_args = argv[:i], argv[i + 1:]
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--demo-agent", action="store_true", help="an agent drives the rover until you take control")
    ap.add_argument("--no-cameras", action="store_true")
    ap.add_argument("--no-sonar", action="store_true", help="the range sensor never hears an echo (reports 999, as the "
                    "rover's does since its sonar burned)")
    ap.add_argument("--slam", action="store_true", help="the robot also publishes a fake pose and map (robo/testing/slam_fake.py)")
    ap.add_argument("--slam-speed", type=float, default=2.0, help="how much faster than real time the fake room is driven")
    ap.add_argument("--slam-recording", metavar="FILE", help="instead of the fake room, play the pose and map a real roverslam published "
                    "(robo/testing/recorded_map.py; the speed is --slam-speed)")
    ap.add_argument("--mapper", action="store_true", help="the robot has a mapper that answers the Map tab's Explore, Stop, "
                    "New map and Save (robo/testing/slam_fake.py FakeMapper): idle until asked, then it drives the room")
    ap.add_argument("--mapper-speed", type=float, default=3.0, help="how much faster than real time the mapper's room is driven")
    ap.add_argument("--mapper-restart", type=float, default=0.0, metavar="S", help="New map and Load: the mapper says nothing "
                    "for S seconds first, as the rover's roverslam does while it is started again")
    ap.add_argument("--mapper-head-start", type=float, default=0.0, metavar="S", help="with --mapper: an explore run is started and the "
                    "console is launched only S seconds later, so it joins mid-run (it asks the mapper for its MapTrail)")
    ap.add_argument("--director", action="store_true", help="with --mapper: a real explore director (robo/director) answers "
                    "its offers, its model a stand-in that takes the last candidate (robo/testing/director_stub.py)")
    ap.add_argument("--description", default=str(DEFAULT_DESCRIPTION),
                    help="the robot description (robo/testing/fake_biped.json: the biped, against robo.testing.fake_biped)")
    ap.add_argument("--biped-fall", type=float, metavar="S", help="the biped only: S seconds in, it tips over, "
                    "faults its left elbow, warns of its battery and benches itself (DISARMED_FALL)")
    ap.add_argument("--console-module", default="robo.console", help="the module run as the console process")
    args = ap.parse_args(argv)

    endpoint = f"tcp/127.0.0.1:{free_port()}"
    os.environ.setdefault("ROBO_NS", f"fake_{uuid.uuid4().hex[:8]}")
    os.environ["ROBO_ZENOH_SCOUTING"] = "0"
    os.environ.pop("ROBO_ZENOH_CONNECT", None)
    os.environ["ROBO_ZENOH_LISTEN"] = endpoint
    bus = busmod.Bus()
    child_env = dict(os.environ, ROBO_ZENOH_CONNECT=endpoint)
    child_env.pop("ROBO_ZENOH_LISTEN")
    child_env["PYTHONPATH"] = os.pathsep.join([str(ROOT), str(ROOT / "build" / "gen" / "py")])

    from robo.controller import RobotDescription
    if RobotDescription.load(args.description).kind == "biped":
        from robo.testing.fake_biped import FakeBiped     # bipedd's stand-in: no cameras, no demo agent
        adapter = FakeBiped(args.description, bus)
        args.no_cameras, args.demo_agent = True, False
        if args.biped_fall is not None:
            def fall(after: float = args.biped_fall) -> None:
                import time
                time.sleep(after)
                adapter.tilt(0.72, -0.25)
                adapter.faults.add("L_elbow")
                adapter.batt_level = 1
                adapter.bench_self("DISARMED_FALL", "torso past 45 deg")

            import threading
            threading.Thread(target=fall, name="fake-fall", daemon=True).start()
    else:
        adapter = FakeAdapter(args.description, bus, world=World(), no_echo=args.no_sonar)
    sources = []
    if not args.no_cameras:
        from robo.testing.mjpeg_source import MjpegSource
        from robo.testing.scenes import mast_painter, overview_painter
        sources = [MjpegSource(mast_painter(adapter)).start(), MjpegSource(overview_painter(adapter)).start()]
        adapter.cameras = {"mast": sources[0].url, "overview": sources[1].url}
    adapter.start()
    agent = None
    if args.demo_agent:
        from robo.testing.demo_agent import DemoAgent
        agent = DemoAgent(bus, adapter.d).start()
    keyframes = None
    if (args.slam or args.mapper) and not args.no_cameras:
        from robo.testing.keyframe_server import KeyframeServer
        keyframes = KeyframeServer().start()          # the fake room's keyframe pictures (a mouse over an object)
    image_base = keyframes.base if keyframes else ""
    if args.slam or args.slam_recording:
        import threading
        import time

        from robo.testing import recorded_map
        from robo.testing.slam_fake import FakeSlam

        def publish_slam() -> None:
            time.sleep(4.0)                       # the console's first full map must find it listening
            if args.slam_recording:
                recorded_map.publish_live(bus, adapter.robot_id, args.slam_recording, args.slam_speed)
            else:
                FakeSlam(robot=adapter.robot_id, image_base=image_base).publish_live(bus, 40.0, args.slam_speed)

        threading.Thread(target=publish_slam, name="fake-slam", daemon=True).start()
    mapper = None
    if args.mapper:
        from robo.testing.slam_fake import FakeMapper
        mapper = FakeMapper(bus, adapter.d, speed=args.mapper_speed, image_base=image_base,
                            restart_s=args.mapper_restart).start()
        if args.mapper_head_start > 0:
            import time

            from robo import bus as robo_bus
            import robo_v1_pb2 as pb
            end = time.monotonic() + 8.0
            while mapper.controller.control_state is None and time.monotonic() < end:
                time.sleep(0.1)                     # the mapper must have heard the robot's ControlState, or a start is refused
            bus.publish(robo_bus.map_command_key(adapter.robot_id), pb.MapCommand(
                requester="fake_session", request_id=time.time_ns() // 1000, kind=pb.MAP_COMMAND_EXPLORE,
                limits=pb.ExploreLimits(time_limit_s=600, speed_cap_mps=0.15)))
            time.sleep(args.mapper_head_start)
    director = stub = None
    if args.director:
        from robo.director.service import Director, Settings
        from robo.testing.director_stub import StubOllama
        stub = StubOllama()
        director = Director(bus, Settings(host=stub.url, picture=False, margin_s=0.1, min_budget_s=0.5)).start()
    try:
        code = subprocess.call([sys.executable, "-m", args.console_module, "--robot", adapter.robot_id,
                                "--description", args.description, *console_args], env=child_env, cwd=ROOT)
    except KeyboardInterrupt:
        code = 130
    finally:
        if inspect is not None:
            inspect(adapter)
        if agent:
            agent.close()
        if director:
            director.stop()
        if stub:
            stub.close()
        if mapper:
            mapper.close()
        adapter.close()
        for s in sources:
            s.close()
        if keyframes:
            keyframes.close()
        bus.close()
    return code


if __name__ == "__main__":
    raise SystemExit(main())

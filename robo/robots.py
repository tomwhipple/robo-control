"""The robots this checkout knows (robots.json) and whether their repo and description are present."""
from __future__ import annotations

import json
import os
from dataclasses import dataclass
from pathlib import Path
from typing import Mapping

from robo import launch


@dataclass
class KnownRobot:
    id: str
    repo: Path
    description: Path     # <repo>/robo/robot.json
    name: str             # from the description; the id when there is none
    kind: str
    present: bool         # the description exists and reads
    has_sim: bool         # it lists a `launch.sim` recipe
    problem: str = ""     # why it is not present
    test_target: str = ""  # the description's `test_target`, if it says


def known_robots(robots_file: Path | None = None, *, env: Mapping[str, str] | None = None,
                 repos_base: Path | None = None) -> list[KnownRobot]:
    """Every robot in robots.json, in file order. A repo is `<repos_base>/<repo_dir>` (default: beside the
    main checkout) unless ROBO_ROBOT_PATH_<ID> names it."""
    env = os.environ if env is None else env
    robots_file = robots_file or launch.CHECKOUT / "robots.json"
    try:
        registry: dict[str, str] = json.loads(robots_file.read_text())
    except (OSError, ValueError):
        return []
    base = repos_base if repos_base is not None else launch.main_checkout().parent
    out = []
    for robot_id, repo_dir in registry.items():
        override = env.get(f"ROBO_ROBOT_PATH_{robot_id.upper()}")
        repo = (Path(override).expanduser() if override else base / repo_dir).resolve()
        path = repo / "robo" / "robot.json"
        try:
            d = json.loads(path.read_text())
        except OSError:
            out.append(KnownRobot(robot_id, repo, path, robot_id, "", False, False,
                                  f"no description at {path}"))
            continue
        except ValueError as err:
            out.append(KnownRobot(robot_id, repo, path, robot_id, "", False, False, f"{path}: {err}"))
            continue
        out.append(KnownRobot(robot_id, repo, path, str(d.get("name", robot_id)), str(d.get("kind", "")), True,
                              bool(d.get("launch", {}).get("sim")), test_target=str(d.get("test_target") or "")))
    return out


# What `make robots-test` runs in a robot's repo when its description does not say (`test_target`,
# docs/interfaces.md §3): its repo's own whole gate is `make test`, which for the biped is far more than
# the bus (firmware, policy, sim), so the biped's is its adapter's tests.
TEST_TARGETS = {"biped": "bipedd-test"}


def robot_test_target(robot: KnownRobot) -> str:
    """The make target in the robot's repo that tests it against this checkout."""
    return robot.test_target or TEST_TARGETS.get(robot.id, "test")


def main(argv: list[str] | None = None) -> int:
    """`python -m robo.robots ID`: prints `<present 0|1> <repo> <test target>` for make (mk/test.mk)."""
    import sys
    args = sys.argv[1:] if argv is None else argv
    for r in known_robots():
        if r.id == args[0]:
            print(f"{int(r.present)} {r.repo} {robot_test_target(r)}")
            return 0
    print(f"unknown robot {args[0]}", file=sys.stderr)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())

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
                              bool(d.get("launch", {}).get("sim"))))
    return out

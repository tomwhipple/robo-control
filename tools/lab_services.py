#!/usr/bin/env python3
"""The lab server's services: `systemd --user` units, installed from lab/systemd/ (docs/recording.md).

    tools/lab_services.py install [--ns robo] [--camera NAME=URL ...]   write the units, enable and (re)start them
    tools/lab_services.py status                                         what systemd says about each
    tools/lab_services.py uninstall                                      stop, disable and remove them
    tools/lab_services.py render DIR                                     only write the filled-in units to DIR

Each `lab/systemd/*.service` is a template: `@MAIN@` becomes the main checkout of this repo (the units run
from it, never from a worktree), `@PY@` its venv's Python, `@BIPED@` the biped repo (robots.json; the relay
lives there). A unit whose name ends in `@.service` is a template over the bus namespace and is enabled
as `<name>@<ns>.service`. Units of the user start at boot without a login only with lingering on
(`loginctl enable-linger`, which `install` checks). `--camera` adds a lab camera to cameras.json in the
settings directory, the list the bench recorder records.
"""
from __future__ import annotations

import argparse
import os
import re
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent.parent
TEMPLATES = HERE / "lab" / "systemd"
sys.path.insert(0, str(HERE))

from robo.console.cameras import load_cameras, parse_camera, save_cameras  # noqa: E402
from robo.launch import main_checkout, robot_repo  # noqa: E402


def unit_dir() -> Path:
    return Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config")) / "systemd" / "user"


def substitutions(main: Path | None = None, biped: Path | None = None) -> dict[str, str]:
    main = main or main_checkout()
    return {"@MAIN@": str(main), "@PY@": str(main / ".venv" / "bin" / "python"),
            "@BIPED@": str(biped or robot_repo("biped"))}


def render(text: str, subst: dict[str, str]) -> str:
    for k, v in subst.items():
        text = text.replace(k, v)
    left = sorted(set(re.findall(r"@[A-Z_]+@", text)))
    if left:
        raise ValueError(f"unfilled placeholders: {left}")
    return text


def templates() -> list[Path]:
    return sorted(TEMPLATES.glob("*.service"))


def instance(template: Path, ns: str) -> str:
    """The unit name to enable: a template over the namespace gets the namespace as its instance."""
    name = template.name
    return name.replace("@.service", f"@{ns}.service") if name.endswith("@.service") else name


def write_units(dest: Path, subst: dict[str, str]) -> list[Path]:
    dest.mkdir(parents=True, exist_ok=True)
    out = []
    for t in templates():
        path = dest / t.name
        path.write_text(render(t.read_text(), subst))
        out.append(path)
    return out


def systemctl(*args: str, check: bool = True) -> int:
    env = dict(os.environ)
    env.setdefault("XDG_RUNTIME_DIR", f"/run/user/{os.getuid()}")
    rc = subprocess.run(["systemctl", "--user", *args], env=env).returncode
    if check and rc:
        sys.exit(f"systemctl --user {' '.join(args)} failed ({rc})")
    return rc


def linger() -> bool:
    out = subprocess.run(["loginctl", "show-user", os.environ.get("USER", ""), "-p", "Linger", "--value"],
                         capture_output=True, text=True)
    return out.stdout.strip() == "yes"


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    ins = sub.add_parser("install", help="write the units, enable and (re)start them")
    ins.add_argument("--ns", default="robo", help="bus namespace of the namespaced units (default: robo)")
    ins.add_argument("--camera", action="append", default=[], type=parse_camera, metavar="NAME=URL",
                     help="add a lab camera to cameras.json (repeatable)")
    ins.add_argument("--no-start", action="store_true", help="enable only; start at the next boot")
    sub.add_parser("status", help="what systemd says about each unit")
    un = sub.add_parser("uninstall", help="stop, disable and remove the units")
    un.add_argument("--ns", default="robo")
    ren = sub.add_parser("render", help="write the filled-in units to DIR, nothing else")
    ren.add_argument("dir", type=Path)
    args = ap.parse_args(argv)

    if args.cmd == "render":
        for p in write_units(args.dir, substitutions()):
            print(p)
        return 0
    ns = getattr(args, "ns", "robo")
    names = [instance(t, ns) for t in templates()]
    if args.cmd == "status":
        systemctl("status", "--no-pager", "--lines=5", *[instance(t, "*") for t in templates()], check=False)
        return 0
    if args.cmd == "uninstall":
        systemctl("disable", "--now", *names, check=False)
        for t in templates():
            (unit_dir() / t.name).unlink(missing_ok=True)
        systemctl("daemon-reload")
        return 0

    if HERE != main_checkout():
        print(f"note: installing units that run the main checkout {main_checkout()}, not this worktree",
              file=sys.stderr)
    if args.camera:
        save_cameras({**load_cameras(), **dict(args.camera)})
    for p in write_units(unit_dir(), substitutions()):
        print(f"wrote {p}")
    systemctl("daemon-reload")
    systemctl("enable", *names)
    if not args.no_start:
        systemctl("restart", *names)
    if not linger():
        print("warning: lingering is off, so these start at boot only once the user logs in "
              "(as root: loginctl enable-linger $USER)", file=sys.stderr)
    cams = load_cameras()
    print(f"lab cameras (cameras.json): {', '.join(f'{k}={v}' for k, v in cams.items()) or 'none'}")
    if not cams:
        print("warning: no lab cameras listed; add one with --camera NAME=URL", file=sys.stderr)
    print("enabled: " + ", ".join(names))
    return 0


if __name__ == "__main__":
    sys.exit(main())

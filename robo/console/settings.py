"""Console settings: per robot in ~/.config/robo-control/<robot_id>.json, and this machine's, for every window
and robot, in ~/.config/robo-control/console.json (ROBO_CONFIG_DIR)."""
from __future__ import annotations

import json
import os
from pathlib import Path
from typing import Any

# Keys no longer used, dropped from the file at the next save.
RETIRED = ("robot_host",)
MACHINE_FILE = "console.json"


def config_dir() -> Path:
    return Path(os.environ.get("ROBO_CONFIG_DIR", Path.home() / ".config" / "robo-control"))


class Settings:
    def __init__(self, robot_id: str, directory: Path | None = None) -> None:
        self._load((directory or config_dir()) / f"{robot_id}.json")

    @classmethod
    def machine(cls, directory: Path | None = None) -> "Settings":
        """This machine's console settings, shared by every window and robot (`lab_server`)."""
        s = cls.__new__(cls)
        s._load((directory or config_dir()) / MACHINE_FILE)
        return s

    def _load(self, path: Path) -> None:
        self.path = path
        try:
            self.data: dict[str, Any] = json.loads(self.path.read_text())
        except (OSError, ValueError):
            self.data = {}
        for key in RETIRED:
            self.data.pop(key, None)

    def get(self, key: str, default: Any = None) -> Any:
        return self.data.get(key, default)

    def set(self, key: str, value: Any) -> None:
        if value is None:
            self.data.pop(key, None)
        else:
            self.data[key] = value
        self.save()

    def save(self) -> None:
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            tmp = self.path.with_suffix(".tmp")
            tmp.write_text(json.dumps(self.data, indent=2, sort_keys=True))
            tmp.replace(self.path)
        except OSError:
            pass

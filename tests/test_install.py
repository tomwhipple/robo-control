"""`make install`: the installed application (macOS bundle, XDG menu entry) and its launcher script."""
import json
import os
import plistlib
import subprocess
import sys
from pathlib import Path

import pytest

from robo.console import app_bundle, install
from robo.console.branding import ICON_PATH

ROOT = Path(__file__).resolve().parent.parent


@pytest.fixture
def fake_icns(monkeypatch):
    monkeypatch.setattr(app_bundle, "write_icns", lambda out: out.write_bytes(b"icns"))


@pytest.fixture
def checkout(tmp_path):
    """A stand-in checkout: `make venv proto` succeeds, and `-m robo.console` reports what it started with."""
    root = tmp_path / "checkout dir"
    (root / "robo" / "console").mkdir(parents=True)
    (root / "Makefile").write_text("venv proto:\n\t@echo built $@ >> made.txt\n")
    (root / "robo" / "__init__.py").write_text("")
    (root / "robo" / "console" / "__init__.py").write_text("")
    (root / "robo" / "console" / "__main__.py").write_text(
        "import json, os, sys\n"
        "keys = ('PYTHONPATH', 'ROBO_APP_BUNDLE', 'PYTHONEXECUTABLE')\n"
        "json.dump({'cwd': os.getcwd(), 'argv': sys.argv[1:], 'env': {k: os.environ.get(k) for k in keys}},\n"
        "          open('started.json', 'w'))\n")
    return root


def run_launcher(script: Path, home: Path) -> subprocess.CompletedProcess:
    env = {"HOME": str(home), "PATH": "/usr/bin:/bin"}
    return subprocess.run([str(script)], env=env, capture_output=True, text=True, timeout=60)


def test_launcher_script_is_valid_shell(tmp_path):
    text = install.launcher_script(tmp_path / "a b", "/py", "/usr/bin:/bin", log='"$HOME/x.log"',
                                   interpreter="/py", on_failure="echo \"$msg\"")
    assert subprocess.run(["sh", "-n"], input=text, text=True).returncode == 0


def test_xdg_install_writes_launcher_entry_and_icon(tmp_path, checkout):
    home = tmp_path / "home"
    env = {"HOME": str(home), "XDG_DATA_HOME": str(tmp_path / "data")}
    written = install.install_xdg(checkout, python=sys.executable, path_env=os.environ["PATH"], env=env)
    launcher = home / ".local" / "bin" / "robo-control"
    desktop = tmp_path / "data" / "applications" / "robo-control.desktop"
    icon = tmp_path / "data" / "icons" / "hicolor" / "scalable" / "apps" / "robo-control.svg"
    assert sorted(written) == sorted([launcher, desktop, icon])
    assert os.access(launcher, os.X_OK)
    assert icon.read_bytes() == ICON_PATH.read_bytes()
    entry = dict(line.split("=", 1) for line in desktop.read_text().splitlines()[1:])
    assert desktop.read_text().startswith("[Desktop Entry]\n")
    assert entry["Name"] == "Robo Control" and entry["Type"] == "Application" and entry["Icon"] == "robo-control"
    assert entry["Exec"] == f'"{launcher}"' and entry["Terminal"] == "false"

    proc = run_launcher(launcher, home)                                # the launcher starts the console
    assert proc.returncode == 0, proc
    started = json.loads((checkout / "started.json").read_text())
    assert Path(started["cwd"]).resolve() == checkout.resolve() and started["argv"] == []
    assert started["env"]["PYTHONPATH"] == f"{checkout}:{checkout / 'build' / 'gen' / 'py'}"
    assert started["env"]["ROBO_APP_BUNDLE"] == "1"
    assert (checkout / "made.txt").read_text().split() == ["built", "venv", "built", "proto"]
    assert "Robo Control starts" in (home / ".local" / "state" / "robo-control" / "launch.log").read_text()

    assert sorted(install.uninstall_xdg(env)) == sorted(written)
    assert not any(p.exists() for p in written)
    assert install.uninstall_xdg(env) == []


def test_launcher_stops_when_make_fails(tmp_path, checkout):
    home = tmp_path / "home"
    (checkout / "Makefile").write_text("venv proto:\n\t@exit 3\n")
    install.install_xdg(checkout, python=sys.executable, path_env=os.environ["PATH"],
                        env={"HOME": str(home), "XDG_DATA_HOME": str(tmp_path / "data")})
    proc = run_launcher(home / ".local" / "bin" / "robo-control", home)
    assert proc.returncode == 1
    assert not (checkout / "started.json").exists()


macos = pytest.mark.skipif(sys.platform != "darwin", reason="macOS only")


@macos
def test_macos_install_writes_a_launchable_bundle(tmp_path, checkout, fake_icns):
    apps = tmp_path / "Applications"
    app = install.install_macos(apps, checkout, python=sys.executable, path_env=os.environ["PATH"])
    assert app == apps / "Robo Control.app"
    macos_dir = app / "Contents" / "MacOS"
    assert sorted(p.name for p in macos_dir.iterdir()) == ["python", "robo-control"]
    assert os.readlink(macos_dir / "python") == sys.executable
    assert os.access(macos_dir / "robo-control", os.X_OK)
    info = plistlib.loads((app / "Contents" / "Info.plist").read_bytes())
    assert info["CFBundleExecutable"] == "robo-control" and info["CFBundleIdentifier"] == app_bundle.BUNDLE_ID
    assert [p.name for p in apps.iterdir()] == ["Robo Control.app"]         # no staging left

    proc = run_launcher(macos_dir / "robo-control", tmp_path / "home")
    assert proc.returncode == 0, proc
    started = json.loads((checkout / "started.json").read_text())
    assert started["env"]["ROBO_APP_BUNDLE"] == "1" and started["env"]["PYTHONEXECUTABLE"] == sys.executable

    install.install_macos(apps, checkout, python=sys.executable)            # again: replaced in place
    assert [p.name for p in apps.iterdir()] == ["Robo Control.app"]
    assert install.uninstall_macos(apps) == [app] and not app.exists()
    assert install.uninstall_macos(apps) == []


@macos
def test_macos_install_never_replaces_another_application(tmp_path, checkout, fake_icns):
    other = tmp_path / "Robo Control.app" / "Contents"
    other.mkdir(parents=True)
    (other / "Info.plist").write_bytes(plistlib.dumps({"CFBundleIdentifier": "com.example.other"}))
    with pytest.raises(SystemExit):
        install.install_macos(tmp_path, checkout, python=sys.executable)
    with pytest.raises(SystemExit):
        install.uninstall_macos(tmp_path)
    assert (other / "Info.plist").exists()


def test_make_install_refuses_a_worktree(tmp_path):
    if (ROOT / ".git").is_dir():
        pytest.skip("this is the main checkout")
    proc = subprocess.run(["make", "-s", "install", f"APPS={tmp_path}"], cwd=ROOT, capture_output=True, text=True)
    assert proc.returncode != 0 and "worktree" in proc.stdout + proc.stderr
    assert list(tmp_path.iterdir()) == []

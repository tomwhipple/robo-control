"""macOS app bundle: what it contains, when it is rebuilt, when a window re-executes through it."""
import json
import os
import plistlib
import subprocess
import sys
import textwrap
from pathlib import Path

import pytest

from robo.console import app_bundle, branding

ROOT = Path(__file__).resolve().parent.parent
macos = pytest.mark.skipif(sys.platform != "darwin", reason="macOS only")


@pytest.fixture
def fake_icns(monkeypatch):
    calls = []

    def write(out: Path) -> None:
        calls.append(out)
        out.write_bytes(b"icns")

    monkeypatch.setattr(app_bundle, "write_icns", write)
    return calls


def test_info_plist_names_the_application():
    info = plistlib.loads(app_bundle.info_plist())
    assert info["CFBundleName"] == info["CFBundleDisplayName"] == branding.APP_NAME == "Robo Control"
    assert info["CFBundleIdentifier"] == app_bundle.BUNDLE_ID
    assert info["CFBundleExecutable"] == app_bundle.EXECUTABLE
    assert info["CFBundleIconFile"] == app_bundle.ICON_FILE
    assert info["CFBundlePackageType"] == "APPL"
    assert info["NSHighResolutionCapable"] is True
    assert "LSUIElement" not in info   # a regular app: menu bar, Dock and Cmd-Tab


def test_bundle_is_inside_the_checkouts_build_directory():
    assert app_bundle.BUNDLE == ROOT / "build" / "Robo Control.app"


def test_build_writes_the_bundle(tmp_path, fake_icns):
    bundle = tmp_path / "Robo Control.app"
    exe = app_bundle.build(bundle, python=sys.executable)
    assert exe == bundle / "Contents" / "MacOS" / app_bundle.EXECUTABLE
    assert exe.is_symlink() and os.readlink(exe) == sys.executable
    assert (bundle / "Contents" / "Info.plist").read_bytes() == app_bundle.info_plist()
    assert (bundle / "Contents" / "Resources" / app_bundle.ICON_FILE).is_file()
    assert [p.name for p in (bundle / "Contents" / "MacOS").iterdir()] == [app_bundle.EXECUTABLE]  # no temp left


def test_build_rewrites_only_what_is_stale(tmp_path, fake_icns):
    bundle = tmp_path / "Robo Control.app"
    exe = app_bundle.build(bundle, python=sys.executable)
    plist = bundle / "Contents" / "Info.plist"
    icns = bundle / "Contents" / "Resources" / app_bundle.ICON_FILE
    before = plist.stat().st_ino, icns.stat().st_ino
    app_bundle.build(bundle, python=sys.executable)
    assert (plist.stat().st_ino, icns.stat().st_ino) == before and len(fake_icns) == 1   # nothing stale

    app_bundle.build(bundle, python="/elsewhere/python")   # another interpreter
    assert os.readlink(exe) == "/elsewhere/python"
    plist.write_bytes(b"old")
    app_bundle.build(bundle, python=sys.executable)
    assert plist.read_bytes() == app_bundle.info_plist()
    old = branding.ICON_PATH.stat().st_mtime - 10   # icon.svg newer than the .icns
    os.utime(icns, (old, old))
    app_bundle.build(bundle, python=sys.executable)
    assert len(fake_icns) == 2


@macos
def test_icns_is_rendered_from_the_svg(tmp_path):
    out = tmp_path / "icon.icns"
    app_bundle.write_icns(out)
    data = out.read_bytes()
    assert data[:4] == b"icns" and len(data) > 20_000


def test_wanted_only_for_a_cocoa_window_on_macos(monkeypatch):
    monkeypatch.delenv(app_bundle.DISABLE, raising=False)
    monkeypatch.delenv("QT_QPA_PLATFORM", raising=False)
    monkeypatch.setattr(sys, "platform", "darwin")
    assert app_bundle.wanted()
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    assert not app_bundle.wanted()
    monkeypatch.setenv("QT_QPA_PLATFORM", "cocoa")
    monkeypatch.setenv(app_bundle.DISABLE, "1")
    assert not app_bundle.wanted()
    monkeypatch.delenv(app_bundle.DISABLE)
    monkeypatch.setattr(sys, "platform", "linux")
    assert not app_bundle.wanted()


def test_enter_does_nothing_when_not_wanted(monkeypatch):
    monkeypatch.setattr(app_bundle, "wanted", lambda: False)
    monkeypatch.setattr(app_bundle, "build", lambda *a, **k: pytest.fail("built a bundle"))
    monkeypatch.setattr(os, "execve", lambda *a: pytest.fail("re-executed"))
    app_bundle.enter()


def test_enter_inside_the_bundle_clears_what_the_re_exec_set(monkeypatch):
    monkeypatch.setattr(app_bundle, "wanted", lambda: True)
    monkeypatch.setattr(os, "execve", lambda *a: pytest.fail("re-executed twice"))
    monkeypatch.setenv(app_bundle.INSIDE, "1")
    monkeypatch.setenv("PYTHONEXECUTABLE", sys.executable)
    app_bundle.enter()
    assert app_bundle.INSIDE not in os.environ and "PYTHONEXECUTABLE" not in os.environ


def test_enter_keeps_going_when_the_bundle_cannot_be_built(monkeypatch, capsys):
    monkeypatch.setattr(app_bundle, "wanted", lambda: True)
    monkeypatch.delenv(app_bundle.INSIDE, raising=False)

    def fail(*a, **k):
        raise OSError("read-only")

    monkeypatch.setattr(app_bundle, "build", fail)
    monkeypatch.setattr(os, "execve", lambda *a: pytest.fail("re-executed"))
    app_bundle.enter()
    assert "named Python" in capsys.readouterr().err


@macos
def test_enter_re_executes_as_the_bundle_with_the_same_interpreter(tmp_path):
    """No window is opened: the process only reports what macOS and Python see after the re-exec."""
    bundle = tmp_path / "Robo Control.app"
    script = tmp_path / "probe.py"
    script.write_text(textwrap.dedent(f"""
        import ctypes, json, os, sys
        from robo.console import app_bundle
        app_bundle.BUNDLE = app_bundle.Path({str(bundle)!r})
        app_bundle.enter()
        cf = ctypes.CDLL("/System/Library/Frameworks/CoreFoundation.framework/CoreFoundation")
        cf.CFBundleGetMainBundle.restype = ctypes.c_void_p
        cf.CFBundleCopyBundleURL.restype = ctypes.c_void_p
        cf.CFBundleCopyBundleURL.argtypes = [ctypes.c_void_p]
        cf.CFURLGetFileSystemRepresentation.argtypes = [ctypes.c_void_p, ctypes.c_bool, ctypes.c_char_p, ctypes.c_long]
        buf = ctypes.create_string_buffer(4096)
        cf.CFURLGetFileSystemRepresentation(cf.CFBundleCopyBundleURL(cf.CFBundleGetMainBundle()), True, buf, 4096)
        import PyQt6   # the virtual environment's packages
        print(json.dumps({{"main_bundle": buf.value.decode(), "executable": sys.executable, "prefix": sys.prefix,
                          "argv": sys.argv[1:], "pid": os.getpid(), "cwd": os.getcwd(),
                          "env": [k for k in ("PYTHONEXECUTABLE", app_bundle.INSIDE) if k in os.environ]}}))
        sys.exit(7)
    """))
    env = dict(os.environ, QT_QPA_PLATFORM="cocoa", PYTHONPATH=os.pathsep.join([str(ROOT), str(ROOT / "build" / "gen" / "py")]))
    env.pop(app_bundle.DISABLE, None)
    proc = subprocess.Popen([sys.executable, str(script), "one", "two words"], env=env, cwd=tmp_path,
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    out, err = proc.communicate(timeout=60)
    assert proc.returncode == 7, err
    seen = json.loads(out)
    assert seen["main_bundle"] == str(bundle)
    assert seen["executable"] == sys.executable and seen["prefix"] == sys.prefix
    assert seen["argv"] == ["one", "two words"] and seen["pid"] == proc.pid
    assert Path(seen["cwd"]).resolve() == tmp_path.resolve()
    assert seen["env"] == []

"""The lab server's systemd units (lab/systemd, tools/lab_services.py): filled in, valid, and running what exists."""
import importlib.util
import shlex
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
spec = importlib.util.spec_from_file_location("lab_services", ROOT / "tools" / "lab_services.py")
lab = importlib.util.module_from_spec(spec)
spec.loader.exec_module(lab)


def rendered(tmp_path):
    subst = lab.substitutions(main=Path("/srv/robo-control"), biped=Path("/srv/robot"))
    return {p.name: p.read_text() for p in lab.write_units(tmp_path, subst)}


def exec_start(text):
    (line,) = [x for x in text.splitlines() if x.startswith("ExecStart=")]
    return shlex.split(line.split("=", 1)[1])


def test_every_placeholder_is_filled(tmp_path):
    units = rendered(tmp_path)
    assert set(units) == {"robo-cam-relay.service", "robo-bench-video@.service", "robo-logger@.service",
                          "robo-labsim@.service", "robo-lab-tags@.service", "robo-sessions@.service",
                          "robo-robot-video@.service", "robo-labeller@.service", "robo-director@.service",
                          "robo-keyframes@.service", "robo-maps@.service"}
    for text in units.values():
        assert "@MAIN@" not in text and "@BIPED@" not in text and "@PY@" not in text
        assert "[Install]" in text and "WantedBy=default.target" in text and "Restart=always" in text
    with pytest.raises(ValueError, match="@NOPE@"):
        lab.render("ExecStart=@NOPE@/x", {})


def test_units_run_the_main_checkout_and_the_biped_relay(tmp_path):
    units = rendered(tmp_path)
    assert exec_start(units["robo-cam-relay.service"])[1:] == ["-u", "/srv/robot/tools/cam_relay.py"]
    video = units["robo-bench-video@.service"]
    argv = exec_start(video)
    assert argv[:3] == ["/srv/robo-control/.venv/bin/python", "-m", "robo.logger.video"]
    args = __import__("robo.logger.video", fromlist=["parser"]).parser().parse_args(argv[3:])
    assert args.lab_cameras and args.no_robots and args.max_fps == 10, "the relay's rate (the EMEET sends ~20 fps)"
    assert "Environment=ROBO_NS=%i" in video
    assert "PYTHONPATH=/srv/robo-control:/srv/robo-control/build/gen/py" in video


def test_the_robot_camera_unit(tmp_path):
    unit = rendered(tmp_path)["robo-robot-video@.service"]
    argv = exec_start(unit)
    assert argv[:3] == ["/srv/robo-control/.venv/bin/python", "-m", "robo.logger.video"]
    args = __import__("robo.logger.video", fromlist=["parser"]).parser().parse_args(argv[3:])
    assert args.real_only and not args.no_robots and not args.lab_cameras and not args.camera, \
        "real robots' cameras only: the simulated ones render on demand, the bench ones have their own unit"
    assert "Environment=ROBO_NS=%i" in unit and "PYTHONPATH=/srv/robo-control:/srv/robo-control/build/gen/py" in unit


def test_the_logger_service_unit(tmp_path):
    unit = rendered(tmp_path)["robo-logger@.service"]
    argv = exec_start(unit)
    assert argv == ["/srv/robo-control/.venv/bin/python", "-m", "robo.logger", "--service", "--dir", "%h/lab-sessions/%i"]
    assert "Environment=ROBO_NS=%i" in unit and "Environment=ROBO_ZENOH_LISTEN=tcp/[::]:7448" in unit
    # the instance's own file comes last, so it can move a second namespace's logger off the lab port
    env_files = [ln for ln in unit.splitlines() if ln.startswith("EnvironmentFile=")]
    assert env_files[-1] == "EnvironmentFile=-%h/.config/robo-control/logger-%i.env"


def test_the_simulator_service_unit(tmp_path):
    unit = rendered(tmp_path)["robo-labsim@.service"]
    argv = exec_start(unit)
    assert argv[:3] == ["/srv/robo-control/.venv/bin/python", "-m", "robo.labsim.service"]
    from robo.labsim import service
    ap_args = argv[3:]
    assert "--loopback" not in ap_args, "lab simulators are for other machines: they listen on every interface"
    assert ap_args[ap_args.index("--max") + 1] == "3"
    assert "Environment=ROBO_NS=%i" in unit and "Environment=ROBO_ZENOH_LISTEN=tcp/[::]:7449" in unit
    # SIGTERM to the service alone, which stops each simulator in order; the cgroup catches what is left.
    assert "KillMode=mixed" in unit and "MemoryMax=" in unit and "TasksMax=" in unit
    timeout = int(next(ln for ln in unit.splitlines() if ln.startswith("TimeoutStopSec=")).split("=")[1])
    assert timeout > service.TERM_GRACE_S + 5, "time for the launchers to stop their stacks"
    env_files = [ln for ln in unit.splitlines() if ln.startswith("EnvironmentFile=")]
    assert env_files[-1] == "EnvironmentFile=-%h/.config/robo-control/labsim-%i.env"


def test_the_tag_service_unit(tmp_path):
    unit = rendered(tmp_path)["robo-lab-tags@.service"]
    argv = exec_start(unit)
    assert argv[:3] == ["/srv/robo-control/.venv/bin/python", "-m", "robo.lab.tags"]
    args = __import__("robo.lab.tags", fromlist=["parser"]).parser().parse_args(argv[3:])
    assert args.lab_cameras and not args.always, "the cameras in cameras.json, only while the logger records"
    assert "Environment=ROBO_NS=%i" in unit and "PYTHONPATH=/srv/robo-control:/srv/robo-control/build/gen/py" in unit


def test_the_session_service_unit(tmp_path):
    unit = rendered(tmp_path)["robo-sessions@.service"]
    argv = exec_start(unit)
    assert argv == ["/srv/robo-control/.venv/bin/python", "-m", "robo.labsessions.service",
                    "--dir", "%h/lab-sessions/%i"], "the logger service's directory, the same instance's"
    assert "Environment=ROBO_NS=%i" in unit and "Environment=ROBO_ZENOH_LISTEN=tcp/[::]:7450" in unit
    assert "Nice=10" in unit, "serving a session must not slow the logger"
    env_files = [ln for ln in unit.splitlines() if ln.startswith("EnvironmentFile=")]
    assert env_files[-1] == "EnvironmentFile=-%h/.config/robo-control/sessions-%i.env"


def test_the_labeller_unit(tmp_path):
    unit = rendered(tmp_path)["robo-labeller@.service"]
    argv = exec_start(unit)
    assert argv == ["/srv/robo-control/.venv/bin/python", "-m", "robo.labeller"], "the defaults: mira's Ollama, qwen3.5:ctx96k"
    from robo.labeller import __main__ as labeller_main
    args = labeller_main.parser().parse_args(argv[3:])
    assert args.model == "qwen3.5:ctx96k" and args.host == "http://127.0.0.1:11434" and not args.robot
    assert "Environment=ROBO_NS=%i" in unit and "Environment=ROBO_ZENOH_LISTEN=tcp/[::]:7451" in unit
    assert "PYTHONPATH=/srv/robo-control:/srv/robo-control/build/gen/py" in unit
    assert "cloud" not in "".join(ln for ln in unit.splitlines() if ln.startswith(("Environment", "ExecStart")))
    env_files = [ln for ln in unit.splitlines() if ln.startswith("EnvironmentFile=")]
    assert env_files[-1] == "EnvironmentFile=-%h/.config/robo-control/labeller-%i.env"
    assert "Nice=5" in unit and "MemoryMax=" in unit and "KillSignal=SIGTERM" in unit


def test_the_director_unit(tmp_path):
    unit = rendered(tmp_path)["robo-director@.service"]
    argv = exec_start(unit)
    assert argv == ["/srv/robo-control/.venv/bin/python", "-m", "robo.director"], "the defaults: the Mac's Ollama, qwen4"
    from robo.director import __main__ as director_main
    args = director_main.parser().parse_args(argv[3:])
    assert args.model == "qwen4:35b-a3b-nvfp4" and args.host == "http://100.122.143.78:11434" and not args.robot
    assert "Environment=ROBO_NS=%i" in unit and "Environment=ROBO_ZENOH_LISTEN=tcp/[::]:7452" in unit
    assert "PYTHONPATH=/srv/robo-control:/srv/robo-control/build/gen/py" in unit
    assert "cloud" not in "".join(ln for ln in unit.splitlines() if ln.startswith(("Environment", "ExecStart")))
    env_files = [ln for ln in unit.splitlines() if ln.startswith("EnvironmentFile=")]
    assert env_files[-1] == "EnvironmentFile=-%h/.config/robo-control/director-%i.env"
    assert "Nice=5" in unit and "MemoryMax=" in unit and "KillSignal=SIGTERM" in unit


def test_the_keyframes_unit(tmp_path):
    unit = rendered(tmp_path)["robo-keyframes@.service"]
    argv = exec_start(unit)
    assert argv == ["/srv/robo-control/.venv/bin/python", "-m", "robo.keyframes"]
    from robo.keyframes import __main__ as keyframes_main
    args = keyframes_main.parser().parse_args(argv[3:])
    assert args.port == 7453 and args.host == "0.0.0.0" and args.cap_gb == 5 and not args.robot and not args.no_follow
    assert "Environment=ROBO_NS=%i" in unit and "PYTHONPATH=/srv/robo-control:/srv/robo-control/build/gen/py" in unit
    assert "ROBO_ZENOH_LISTEN" not in "".join(ln for ln in unit.splitlines() if ln.startswith("Environment"))
    env_files = [ln for ln in unit.splitlines() if ln.startswith("EnvironmentFile=")]
    assert env_files[-1] == "EnvironmentFile=-%h/.config/robo-control/keyframes-%i.env"
    assert "MemoryMax=" in unit and "KillSignal=SIGTERM" in unit


def test_the_maps_unit(tmp_path):
    unit = rendered(tmp_path)["robo-maps@.service"]
    argv = exec_start(unit)
    assert argv == ["/srv/robo-control/.venv/bin/python", "-m", "robo.maps", "serve"]
    from robo.maps import __main__ as maps_main
    args = maps_main.parser().parse_args(argv[3:])
    assert args.port == 7454 and args.host == "0.0.0.0" and args.interval_s == 180 and not args.robot and not args.no_follow
    assert args.archive.name == "map-archive"
    assert "Environment=ROBO_NS=%i" in unit and "PYTHONPATH=/srv/robo-control:/srv/robo-control/build/gen/py" in unit
    assert "ROBO_ZENOH_LISTEN" not in "".join(ln for ln in unit.splitlines() if ln.startswith("Environment"))
    env_files = [ln for ln in unit.splitlines() if ln.startswith("EnvironmentFile=")]
    assert env_files[-1] == "EnvironmentFile=-%h/.config/robo-control/maps-%i.env"
    assert "MemoryMax=" in unit and "KillSignal=SIGTERM" in unit


def test_namespaced_units_are_enabled_per_namespace():
    names = [lab.instance(t, "robo") for t in lab.templates()]
    assert sorted(names) == ["robo-bench-video@robo.service", "robo-cam-relay.service", "robo-director@robo.service",
                             "robo-keyframes@robo.service", "robo-lab-tags@robo.service",
                             "robo-labeller@robo.service", "robo-labsim@robo.service",
                             "robo-logger@robo.service", "robo-maps@robo.service", "robo-robot-video@robo.service",
                             "robo-sessions@robo.service"]


@pytest.mark.skipif(shutil.which("systemd-analyze") is None, reason="no systemd here")
def test_systemd_accepts_the_units(tmp_path):
    units = rendered(tmp_path)
    (tmp_path / "robo-bench-video@robo.service").write_text(units["robo-bench-video@.service"])
    (tmp_path / "robo-logger@robo.service").write_text(units["robo-logger@.service"])
    (tmp_path / "robo-labsim@robo.service").write_text(units["robo-labsim@.service"])
    (tmp_path / "robo-lab-tags@robo.service").write_text(units["robo-lab-tags@.service"])
    (tmp_path / "robo-sessions@robo.service").write_text(units["robo-sessions@.service"])
    (tmp_path / "robo-robot-video@robo.service").write_text(units["robo-robot-video@.service"])
    (tmp_path / "robo-labeller@robo.service").write_text(units["robo-labeller@.service"])
    (tmp_path / "robo-director@robo.service").write_text(units["robo-director@.service"])
    out = subprocess.run(["systemd-analyze", "verify", "--man=no", "robo-cam-relay.service", "robo-labeller@robo.service",
                          "robo-director@robo.service",
                          "robo-bench-video@robo.service", "robo-logger@robo.service", "robo-labsim@robo.service",
                          "robo-lab-tags@robo.service", "robo-sessions@robo.service", "robo-robot-video@robo.service"],
                         cwd=tmp_path,
                         capture_output=True, text=True)
    # Paths of this test (/srv/...) need not exist; anything else systemd complains about is a unit error.
    problems = [ln for ln in out.stderr.splitlines() if ln.strip() and "/srv/" not in ln
                and "RuntimeDirectory" not in ln and "initialize manager" not in ln]
    assert not problems, out.stderr

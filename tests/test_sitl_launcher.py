"""Ownership-based SITL launcher process cleanup tests (UNIT)."""
import inspect
import json
import signal
from pathlib import Path

import pytest

from sitl import sitl_launcher
from sitl.sitl_launcher import SitlLauncher


def test_sitl_launcher_does_not_use_broad_pkill():
    src = inspect.getsource(sitl_launcher)
    assert "pkill" not in src


def test_kill_existing_sitl_only_terminates_owned_processes(tmp_path, monkeypatch):
    launcher = SitlLauncher(1, use_gazebo=False, force_restart=True)
    launcher.repo_root = tmp_path
    runs_dir = tmp_path / "runs" / "console" / "sitl-abc" / "drone-01"
    runs_dir.mkdir(parents=True)
    launcher.pid_file = tmp_path / "runs" / "console" / "sitl_owned_pids.json"
    launcher.pid_file.write_text(json.dumps({"pids": [11111, 22222, 33333]}), encoding="utf-8")

    killed = []

    class FakeProc:
        def __init__(self, pid):
            self.pid = pid
            self.terminated = False
            self.waited = False

        def terminate(self):
            self.terminated = True

        def wait(self, timeout=1.0):
            self.waited = True

        def kill(self):
            pass

    direct_proc = FakeProc(11111)
    launcher.procs = [direct_proc]

    fake_proc_map = {
        22222: ("/opt/ardupilot/arducopter -I0", runs_dir),
        33333: ("/opt/ardupilot/arducopter -I0", tmp_path / "other-checkout" / "runs"),
        44444: ("python3 unrelated_script.py", tmp_path / "runs" / "console"),
    }

    monkeypatch.setattr(launcher, "_proc_cmdline_and_cwd", lambda pid: fake_proc_map.get(pid, (None, None)))
    monkeypatch.setattr(launcher, "_load_owned_pids", lambda: [11111, 22222, 33333, 44444])
    monkeypatch.setattr(launcher, "_terminate_pid", lambda pid, timeout=1.0: killed.append(pid))
    monkeypatch.setattr(sitl_launcher.time, "sleep", lambda _s: None)

    launcher.kill_existing_sitl()

    assert direct_proc.terminated and direct_proc.waited
    assert launcher.procs == []
    assert killed == [22222]
    assert not launcher.pid_file.exists()


def test_is_owned_arducopter_pid_rejects_foreign_or_non_arducopter(tmp_path, monkeypatch):
    launcher = SitlLauncher(1)
    launcher.repo_root = tmp_path
    owned_cwd = tmp_path / "runs" / "independent" / "r1" / "sitl-instances" / "drone-01"
    owned_cwd.mkdir(parents=True)
    foreign_cwd = tmp_path / "other" / "runs"
    foreign_cwd.mkdir(parents=True)

    mapping = {
        5001: ("/deps/arducopter -I0 --model X", owned_cwd),
        5002: ("/deps/arducopter -I0 --model X", foreign_cwd),
        5003: ("python3 -m sitl.swarm_console", owned_cwd),
    }
    monkeypatch.setattr(launcher, "_proc_cmdline_and_cwd", lambda pid: mapping.get(pid, (None, None)))

    assert launcher._is_owned_arducopter_pid(5001) is True
    assert launcher._is_owned_arducopter_pid(5002) is False
    assert launcher._is_owned_arducopter_pid(5003) is False


def test_launch_sitl_refuses_to_kill_foreign_arducopter_on_restart_or_mismatch(tmp_path, monkeypatch):
    for force_restart, use_gazebo, model_line in (
        (True, False, "99999 /deps/arducopter --model X"),
        (True, False, "99999 /deps/arducopter --model quad"),
        (False, True, "99999 /deps/arducopter --model X"),
        (False, True, "99999 /deps/arducopter --model x"),
        (False, True, "99999 /deps/arducopter --model=X"),
        (False, True, "99999 /deps/arducopter --model quad"),
        (False, True, "99999 /deps/arducopter --model=quad"),
        (False, False, "99999 /deps/arducopter --model JSON"),
        (False, False, "99999 /deps/arducopter --model=JSON"),
        (False, False, "99999 /deps/arducopter -M JSON"),
    ):
        launcher = SitlLauncher(1, use_gazebo=use_gazebo, force_restart=force_restart)
        launcher.repo_root = tmp_path
        launcher.pid_file = tmp_path / "runs" / "console" / "sitl_owned_pids.json"
        monkeypatch.setattr(launcher, "_running_sitl_models", lambda line=model_line: line)
        monkeypatch.setattr(launcher, "_load_owned_pids", lambda: [])
        monkeypatch.setattr(sitl_launcher.time, "sleep", lambda _s: None)

        with pytest.raises(RuntimeError, match="Refusing to kill foreign ArduCopter"):
            launcher.launch_sitl()


def test_terminate_pid_sends_sigterm_then_sigkill_only_if_still_alive(monkeypatch):
    signals = []
    alive = {"flag": True}

    def fake_kill(pid, sig):
        signals.append((pid, sig))
        if sig == 0 and not alive["flag"]:
            raise ProcessLookupError()

    monkeypatch.setattr(sitl_launcher.os, "kill", fake_kill)
    monkeypatch.setattr(sitl_launcher.time, "sleep", lambda _s: alive.__setitem__("flag", False))

    SitlLauncher._terminate_pid(12345, timeout=0.5)
    assert signals == [(12345, signal.SIGTERM), (12345, 0), (12345, 0)]

    signals.clear()
    ticks = iter([0.0, 0.0, 1.0])
    monkeypatch.setattr(sitl_launcher.os, "kill", lambda pid, sig: signals.append((pid, sig)))
    monkeypatch.setattr(sitl_launcher.time, "monotonic", lambda: next(ticks))
    monkeypatch.setattr(sitl_launcher.time, "sleep", lambda _s: None)
    SitlLauncher._terminate_pid(12345, timeout=0.5)
    assert signals == [(12345, signal.SIGTERM), (12345, 0), (12345, signal.SIGKILL)]


def test_standalone_launch_uses_x_model_matching_swarm_params_frame_type(tmp_path, monkeypatch):
    params_path = Path(__file__).resolve().parent.parent / "sitl" / "swarm_params.parm"
    frame_lines = [ln.split() for ln in params_path.read_text(encoding="utf-8").splitlines()
                   if ln.strip().startswith("FRAME_TYPE")]
    assert frame_lines and frame_lines[0][1] == "1", "swarm_params.parm configures X-frame (FRAME_TYPE 1)"

    spawned = []

    class FakeProc:
        def __init__(self, pid):
            self.pid = pid

        def poll(self):
            return None

    fake_bin = tmp_path / "arducopter"
    fake_bin.write_text("", encoding="utf-8")
    monkeypatch.setenv("ARDUCOPTER_BIN", str(fake_bin))

    launcher = SitlLauncher(1, use_gazebo=False, force_restart=False)
    launcher.repo_root = tmp_path
    launcher.sitl_run_dir = tmp_path / "runs" / "sitl-instances"
    launcher.pid_file = tmp_path / "runs" / "sitl_owned_pids.json"
    launcher.sitl_params_file = params_path

    class FakeProbe:
        def wait_heartbeat(self, timeout=1.0):
            return None

        def close(self):
            pass

    monkeypatch.setattr(launcher, "_running_sitl_models", lambda: "")
    monkeypatch.setattr(launcher, "tcp_endpoint_available", lambda *_a, **_kw: False)
    monkeypatch.setattr(sitl_launcher.mavutil, "mavlink_connection", lambda *_a, **_kw: FakeProbe())
    monkeypatch.setattr(sitl_launcher.atexit, "register", lambda *_a, **_kw: None)
    monkeypatch.setattr(sitl_launcher.time, "sleep", lambda _s: None)
    monkeypatch.setattr(sitl_launcher.subprocess, "Popen",
                        lambda cmd, **_kw: spawned.append(cmd) or FakeProc(4242))

    launcher.launch_sitl()

    assert len(spawned) == 1
    cmd = spawned[0]
    model_idx = cmd.index("--model")
    assert cmd[model_idx + 1] == "X"
    assert "quad" not in cmd and "+" not in cmd


def test_extract_models_and_matching_handles_variants_and_missing_values():
    for line in (
        "101 /deps/arducopter -I0 --model X --home -35,149,584,0",
        "102 /deps/arducopter -I0 --model x --home -35,149,584,0",
        "103 /deps/arducopter -I0 --model=X",
        "104 /deps/arducopter -I0 --model=x",
        "105 /deps/arducopter -I0 -M X",
        "106 /deps/arducopter -I0 -MX",
        "107 /deps/arducopter -I0 --model quad",
        "108 /deps/arducopter -I0 --model=quad",
        "109 /deps/arducopter -I0 --model +",
        "110 /deps/arducopter -I0 --model copter",
    ):
        assert SitlLauncher._has_standalone_model(line), f"expected standalone match for: {line}"
        assert not SitlLauncher._has_gazebo_model(line), f"unexpected gazebo match for: {line}"

    for line in (
        "201 /deps/arducopter -I0 --model JSON --sim-address 127.0.0.1",
        "202 /deps/arducopter -I0 --model=JSON",
        "203 /deps/arducopter -I0 --model json",
        "204 /deps/arducopter -I0 -M JSON",
        "205 /deps/arducopter -I0 -MJSON",
        "206 /deps/arducopter -I0 --model JSON:127.0.0.1",
    ):
        assert SitlLauncher._has_gazebo_model(line), f"expected gazebo match for: {line}"
        assert not SitlLauncher._has_standalone_model(line), f"unexpected standalone match for: {line}"

    for line in (
        "",
        "301 /deps/arducopter --model",
        "302 /deps/arducopter --model=",
        "303 /deps/arducopter --model --home -35,149,584,0",
        "304 /deps/arducopter -M",
        "305 /deps/arducopter --model xplane",
        "306 /deps/arducopter --model quadplane",
        "307 /deps/arducopter --defaults /tmp/--model-X/p.parm",
    ):
        assert not SitlLauncher._has_standalone_model(line), f"false positive standalone match: {line}"
        assert not SitlLauncher._has_gazebo_model(line), f"false positive gazebo match: {line}"


def test_gazebo_launch_uses_json_model_unchanged(tmp_path, monkeypatch):
    spawned = []

    class FakeProc:
        def __init__(self, pid):
            self.pid = pid

        def poll(self):
            return None

    fake_bin = tmp_path / "arducopter"
    fake_bin.write_text("", encoding="utf-8")
    monkeypatch.setenv("ARDUCOPTER_BIN", str(fake_bin))

    launcher = SitlLauncher(1, use_gazebo=True, force_restart=False)
    launcher.repo_root = tmp_path
    launcher.sitl_run_dir = tmp_path / "runs" / "sitl-instances"
    launcher.pid_file = tmp_path / "runs" / "sitl_owned_pids.json"
    launcher.sitl_params_file = Path(__file__).resolve().parent.parent / "sitl" / "swarm_params.parm"

    class FakeProbe:
        def wait_heartbeat(self, timeout=1.0):
            return None

        def close(self):
            pass

    monkeypatch.setattr(launcher, "_running_sitl_models", lambda: "")
    monkeypatch.setattr(launcher, "tcp_endpoint_available", lambda *_a, **_kw: False)
    monkeypatch.setattr(sitl_launcher.mavutil, "mavlink_connection", lambda *_a, **_kw: FakeProbe())
    monkeypatch.setattr(sitl_launcher.atexit, "register", lambda *_a, **_kw: None)
    monkeypatch.setattr(sitl_launcher.time, "sleep", lambda _s: None)
    monkeypatch.setattr(sitl_launcher.subprocess, "Popen",
                        lambda cmd, **_kw: spawned.append(cmd) or FakeProc(5252))

    launcher.launch_sitl()

    assert len(spawned) == 1
    cmd = spawned[0]
    model_idx = cmd.index("--model")
    assert cmd[model_idx + 1] == "JSON"
    home_idx = cmd.index("--home")
    assert cmd[home_idx + 1] == launcher.fleet[0].home_gazebo
    sim_idx = cmd.index("--sim-address")
    assert cmd[sim_idx + 1] == "127.0.0.1"

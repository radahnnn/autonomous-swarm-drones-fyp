import io
import json
import os
import signal

import pytest

from sitl import fleet_ctl
from sitl.fleet_ctl import Runner, Step, parse_scenario, write_checksums


def test_parse_all_step_kinds():
    steps = parse_scenario("""
# comment
wait swarm ready 900
send patrol square 12 0.3
sleep 2.5
status
kill-agent 3
expect (landed|Landed) 120   # trailing comment
health
""")
    assert [s.kind for s in steps] == ["wait", "send", "sleep", "status", "kill-agent", "expect", "health"]
    assert steps[0] == Step("wait", "swarm ready", 900.0, 3)
    assert steps[1].arg == "patrol square 12 0.3"
    assert steps[4].arg == "3" and steps[5].arg == "(landed|Landed)"


@pytest.mark.parametrize("bad", ["wait nothing", "wait x -1", "wait ( 5", "sleep abc", "sleep -1", "kill-agent 0",
                                 "kill-agent x", "send", "fly 1"])
def test_parse_rejects_malformed_steps(bad):
    with pytest.raises(ValueError):
        parse_scenario(bad)


def test_poll_step_parses_and_validates():
    step = parse_scenario("poll 10 300 airborne armed=yes")[0]
    assert (step.kind, step.arg, step.timeout_s) == ("poll", "10 airborne armed=yes", 300.0)
    for bad in ("poll", "poll x 5 a", "poll 0 5 a", "poll 3 -1 a", "poll 3 5"):
        with pytest.raises(ValueError):
            parse_scenario(bad)


def test_shipped_scenario_parses():
    from pathlib import Path
    assert parse_scenario(Path("scenarios/election_10.txt").read_text())


def test_checksums_cover_files_and_exclude_themselves(tmp_path):
    (tmp_path / "a.log").write_text("x")
    (tmp_path / "sub").mkdir()
    (tmp_path / "sub" / "b.log").write_text("y")
    path = write_checksums(tmp_path)
    write_checksums(tmp_path)                      # idempotent
    lines = path.read_text().strip().splitlines()
    assert len(lines) == 2 and all("SHA256SUMS" not in line for line in lines)


class _FakeProc:
    def __init__(self, pid=999999):
        self.pid = pid
        self.stdout = iter(())
        self._rc = None
        proc = self

        class _Stdin(io.StringIO):
            def write(self, s):
                if s.strip() in ("q", "land", "quit"):
                    proc._rc = 0
                return super().write(s)

        self.stdin = _Stdin()

    def poll(self):
        return self._rc


def _write_minimal_run(out, verdict_mode="PASS"):
    ev = out / "evidence" / "run1"
    ev.mkdir(parents=True, exist_ok=True)
    report = {
        "result": "FAIL" if verdict_mode == "FAIL" else "PASS",
        "drones": 1,
        "min_gap_m": 1.8 if verdict_mode == "FAIL" else 4.0,
        "true_min_gap_m": 1.8 if verdict_mode == "FAIL" else 4.0,
        "ground_contacts_while_armed": 0,
        "gate_metric": "horizontal",
    }
    (ev / "run_report.json").write_text(json.dumps(report))
    if verdict_mode == "INCOMPLETE":
        rows = []
    else:
        rows = [
            {"kind": "agent_status", "drone_id": 0, "airborne": True, "armed": True, "true_position_ne": [0.0, 0.0]},
            {"kind": "agent_status", "drone_id": 0, "airborne": False, "armed": False, "command": "landing:operator"},
        ]
    (ev / "events.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))


@pytest.mark.parametrize("mode,expected_ok", [("PASS", True), ("FAIL", False), ("INCOMPLETE", False)])
def test_runner_execute_requires_strict_grade_pass(tmp_path, monkeypatch, mode, expected_ok):
    monkeypatch.setattr(fleet_ctl.subprocess, "Popen", lambda *a, **kw: _FakeProc())
    monkeypatch.setattr(Runner, "_monitor", lambda self: None)
    monkeypatch.setattr(Runner, "_group_pids", lambda self: [])
    monkeypatch.setattr(Runner, "agents", lambda self: {1: 999999})
    out = tmp_path / mode.lower()
    runner = Runner([Step("health", line_no=1)], ["--standalone"], out)
    runner.count = 1
    _write_minimal_run(out, mode)
    ok = runner.execute()
    assert ok is expected_ok
    assert runner.grade["verdict"] == mode
    assert (out / "GRADE.json").is_file()
    assert (out / "SHA256SUMS").is_file()


def test_fleet_ctl_main_handles_sigterm_writes_grade_and_exits_nonzero(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(fleet_ctl.subprocess, "Popen", lambda *a, **kw: _FakeProc())
    monkeypatch.setattr(Runner, "_monitor", lambda self: None)
    monkeypatch.setattr(Runner, "_group_pids", lambda self: [])
    fired = []
    def fake_sleep(_s):
        if not fired:
            fired.append(True)
            os.kill(os.getpid(), signal.SIGTERM)
    monkeypatch.setattr(fleet_ctl.time, "sleep", fake_sleep)
    scenario = tmp_path / "s.txt"
    scenario.write_text("sleep 5\n")
    out = tmp_path / "sigterm_run"
    rc = fleet_ctl.main([str(scenario), "--drones", "1", "--out", str(out)])
    assert rc == 1
    assert (out / "GRADE.json").is_file()
    assert (out / "SHA256SUMS").is_file()
    assert "FAILED" in capsys.readouterr().out

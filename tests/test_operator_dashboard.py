import json
import socket
import threading
import time
from types import SimpleNamespace
from urllib.error import HTTPError
from urllib.request import ProxyHandler, Request, build_opener

import numpy as np

from sitl.independent_swarm_console import IndependentSwarmConsole
from sitl.operator_dashboard import PAGE, dashboard_state


def make_session(*, airborne=False):
    now = time.time()
    return SimpleNamespace(
        lock=threading.Lock(),
        latest={
            0: {
                "operator_received_at": now,
                "safety_state": "nominal",
                "airborne": airborne,
                "armed": airborne,
                "position": [1.0, 2.0, -5.0 if airborne else 0.0],
                "elected_leader_id": 0,
                "active_member_ids": [0, 1],
                "peer_ids": [1],
                "peer_live_ids": [1],
            },
            1: {
                "operator_received_at": now,
                "safety_state": "nominal",
                "airborne": airborne,
                "armed": airborne,
                "position": [1.0, -2.0, -5.0 if airborne else 0.0],
                "elected_leader_id": 0,
                "active_member_ids": [0, 1],
                "peer_ids": [0],
                "peer_live_ids": [0],
            },
        },
        count=2,
        control_mode="decentralized",
        formation="v",
        goal_ne=np.array([5.0, 0.0]),
        target_alt_m=5.0,
        intent_enabled=True,
        args=SimpleNamespace(obstacle=["8,0,2"], dashboard_port=8765),
    )


def test_dashboard_state_summarizes_agents_and_obstacles():
    state = dashboard_state(make_session(airborne=True))
    assert state["control_mode"] == "decentralized"
    assert state["healthy"] == 2
    assert state["airborne"] == 2
    assert state["leader"] == 1
    assert state["obstacles"] == [[8.0, 0.0, 2.0]]
    assert state["agents"][1]["peers"] == [1]
    assert state["minimum_separation_m"] == 4.0


def test_dashboard_exposes_all_modes_and_locks_switching_in_flight():
    assert all(f'data-mode="{mode}"' in PAGE
               for mode in ("centralized", "decentralized", "hybrid"))
    assert "Land and disarm all drones before changing architecture" in PAGE
    # Locked in flight only when the session cannot switch live (mode_switch_enabled=false).
    assert "((state.airborne>0||state.armed>0)&&!state.mode_switch_enabled)" in PAGE
    assert "mode_switching" in PAGE
    assert "Formation shape" in PAGE
    assert "Kill agent" in PAGE
    assert "Revive / restart" in PAGE


def test_dashboard_routes_preflight_to_controller():
    session = SimpleNamespace(count=2, last_command_result=None)
    def handle(command):
        assert command == "preflight"
        session.last_command_result = {
            "accepted": False, "message": "Network preflight blocked launch.",
            "preflight": {"passed": False, "minimum_separation_m": 1.3},
        }
    session.handle = handle
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    from sitl.operator_dashboard import start_dashboard
    server = start_dashboard(session, port)
    opener = build_opener(ProxyHandler({}))
    try:
        request = Request(
            f"http://127.0.0.1:{port}/command",
            data=json.dumps({"command": "preflight"}).encode(),
            headers={"Content-Type": "application/json"}, method="POST",
        )
        try:
            opener.open(request, timeout=2)
            assert False, "failed preflight should return a conflict response"
        except HTTPError as response:
            payload = json.loads(response.read())
            assert response.code == 409
            assert payload["preflight"]["minimum_separation_m"] == 1.3
    finally:
        server.shutdown()
        server.server_close()


def test_dashboard_reports_grounded_shape_and_agent_controls():
    session = make_session()
    session.args.adaptive_swarm = True
    state = dashboard_state(session)
    assert state["formation_change_enabled"] is True
    assert state["formation"] == "v"
    assert state["armed"] == 0
    assert state["formations"]
    assert state["agents"][0]["agent_action_enabled"] is True
    assert state["minimum_separation_m"] == 4.0
    assert "Check safety" in PAGE
    assert "path clearance" in PAGE


def test_independent_formation_change_requires_all_agents_grounded():
    console = object.__new__(IndependentSwarmConsole)
    console.args = SimpleNamespace(adaptive_swarm=True)
    console.count = 2
    console.lock = threading.Lock()
    received = time.time()
    console.latest = {
        0: {"armed": False, "airborne": False, "operator_received_at": received,
            "position_age_s": 0.0, "position": [0.0, -3.0, 0.0], "safety_state": "nominal"},
        1: {"armed": False, "airborne": False, "operator_received_at": received,
            "position_age_s": 0.0, "position": [0.0, 3.0, 0.0], "safety_state": "nominal"},
    }
    console.formation = "v"
    console.formation_transition_deadline = None
    console.formation_transition_started_at = None
    console.formation_slots = None
    console.formation_start_slots = None
    console.formation_transition_s = 0.0
    console.formation_resume_goal = None
    console.goal_ne = np.zeros(2)
    console._publish_intent = lambda: None
    console.event = lambda *_args, **_kwargs: None
    console._set_formation("line")
    assert console.formation == "line"

    console.latest[1]["armed"] = True
    console.latest[1]["airborne"] = True
    console._set_formation("ring")
    assert console.formation == "line"


def test_centralized_dashboard_state_uses_vehicle_telemetry():
    now = time.time()
    central = SimpleNamespace(
        n=2, control_mode="centralized", lock=threading.Lock(),
        last_pos=[np.array([1., 2., 0.]), np.array([1., -2., 0.])],
        last_pos_at=[now, now], is_airborne=[False, False],
        last_armed_state=[False, False], drone_health=[True, True],
        simulated_faults=[False, False], current_leader_idx=0,
        decentralized_guidance=None, current_formation_style="v",
        centroid_pos=np.array([3., 4., -5.]),
    )
    state = dashboard_state(central)
    assert state["control_mode"] == "centralized"
    assert state["formation_ready"] is True
    assert state["healthy"] == 2
    assert state["goal"] == [3., 4.]
    assert state["peer_fault_enabled"] is False


def test_dashboard_explains_persistent_grounded_mode_switch():
    assert "controller will restart" in PAGE
    assert "dashboard stays connected" in PAGE


def test_mode_relaunch_commands_match_controller_topology():
    console = object.__new__(IndependentSwarmConsole)
    console.count = 10
    console.args = SimpleNamespace(dashboard_port=8765)

    centralized = console.mode_relaunch_command("centralized")
    decentralized = console.mode_relaunch_command("decentralized")
    hybrid = console.mode_relaunch_command("hybrid")

    # Legacy runtimes retired 2026-11-04: centralized starts in hybrid and switches in flight.
    assert "--control-mode hybrid --agent-runtime independent" in centralized
    assert centralized.endswith("# then: mode centralized")
    assert "--control-mode decentralized --agent-runtime independent" in decentralized
    assert "--control-mode hybrid --agent-runtime independent" in hybrid
    assert decentralized.endswith("--dashboard-port 8765")


def test_dashboard_reports_in_flight_mode_switching_when_the_session_supports_it():
    session = make_session(airborne=True)
    assert dashboard_state(session)["mode_switch_enabled"] is False
    session.set_control_mode = lambda mode: {"accepted": True, "message": mode}
    session.mode_switch = SimpleNamespace(busy=True, state="SWITCHING",
                                          plan=SimpleNamespace(to_mode="hybrid"))
    state = dashboard_state(session)
    assert state["mode_switch_enabled"] is True and state["mode_switching"] is True
    assert state["mode_switch_state"] == "SWITCHING" and state["mode_switch_target"] == "hybrid"


def test_dashboard_state_carries_the_live_run_metrics_and_the_page_renders_them():
    from sitl.run_metrics import RunMetrics
    session = make_session(airborne=True)
    assert dashboard_state(session)["metrics"] is None
    session.metrics = RunMetrics(2)
    session.metrics.update(time.time(), session.latest)
    state = dashboard_state(session)
    assert state["metrics"]["gate_m"] == 2.5 and state["metrics"]["gap_m"] == 4.0
    assert state["metrics"]["state"] == "ok" and state["metrics"]["drones"][0]["id"] == 1
    json.dumps(state, allow_nan=False)                       # the dashboard serializes strictly
    assert "function renderMetrics" in PAGE and "renderMetrics();renderReplay();mode.textContent" in PAGE


def test_dashboard_extras_sensed_obstacles_realism_and_captures(tmp_path):
    import json as _json
    from sitl import operator_dashboard as od
    latest = {0: {"obstacle_sensing": {"items": [[5.0, -1.5, 0.6]]}},
              1: {"obstacle_sensing": {"items": [[5.2, -1.4, 0.6], [-13.0, -3.0, 0.5]]}}}
    assert od._sensed_obstacles(latest) == [[5.0, -1.5, 0.6], [-13.0, -3.0, 0.5]]     # merged across drones
    cap = tmp_path / "captures"
    cap.mkdir()
    (cap / "index.jsonl").write_text(_json.dumps({"label": "pairs_A", "utc": "x", "frames": [
        {"drone": 1, "file": "17000_pairs_A_D1.png"}, {"drone": 2, "file": "../../etc/passwd"},
        {"drone": 3, "file": None}]}) + "\n")
    session = type("S", (), {"run_dir": tmp_path, "args": type("A", (), {"sitl_sensor_profile": "realistic"})(),
                             "position_sigma_m": 1.0})()
    shots = od._latest_captures(session)
    assert shots["label"] == "pairs_A" and [f["drone"] for f in shots["frames"]] == [1]    # unsafe names dropped
    assert od._realism(session)["profile"] == "realistic"
    assert not od._CAPTURE_NAME.match("../x_D1.png") and not od._CAPTURE_NAME.match("1_a_D1.png/../../x")


def test_print_only_rejections_are_reported_as_rejected_codex_11():
    from sitl.operator_dashboard import _result_from_output, _run_capturing
    printed = _run_capturing(lambda: print(">> Move blocked: a route is active; use 'route stop' first."))
    result = _result_from_output("w 5", printed)
    assert result["accepted"] is False and "route is active" in result["message"]
    ok = _result_from_output("status", "D1: airborne armed=yes\n")
    assert ok["accepted"] is True


def test_dashboard_exposes_environment_and_formation_data_style_and_legacy_count():
    from sitl import operator_dashboard as od
    session = make_session(airborne=True)
    session.args.gazebo = True
    session.args.altitude_layers = 3
    session.args.gate_metric = "ellipsoid"
    realism = od._realism(session)
    assert realism["environment"] == "3D Gazebo"
    assert realism["altitude_layers"] == 3
    assert realism["gate_metric"] == "ellipsoid"
    assert 'data-style="' in PAGE and "b.dataset.style===state.formation" in PAGE

    central = SimpleNamespace(
        n=2, last_command_result=None,
        handle=lambda cmd: setattr(central, "last_command_result", {"accepted": True, "message": cmd}),
    )
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    server = od.start_dashboard(central, port)
    opener = build_opener(ProxyHandler({}))
    try:
        req = Request(
            f"http://127.0.0.1:{port}/command",
            data=json.dumps({"command": "fail 2"}).encode(),
            headers={"Content-Type": "application/json"}, method="POST",
        )
        with opener.open(req, timeout=2) as resp:
            assert resp.status == 200
            assert json.loads(resp.read())["message"] == "fail 2"
    finally:
        server.shutdown()
        server.server_close()

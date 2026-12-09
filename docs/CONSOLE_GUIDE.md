# Swarm flight console guide

One console replaces the former `interactive_flight_console.py` (3 drones), `interactive_flight_console_5drones.py`
and `self_healing_swarm_console.py`. Code: `sitl/swarm_console.py`; formation slots: `sitl/formation_library.py`;
ports, homes and labels: `sitl/fleet.py`; arming/takeoff helpers: `sitl/flight_prep.py`.

```bash
python3 -m sitl.swarm_console --drones 5 --gazebo        # 3D (needs cinewhoop_5drones.sdf running)
python3 -m sitl.swarm_console --drones 3 --standalone    # headless 2D SITL, fast arming
python3 -m sitl.swarm_console --drones 5 --auto-launch   # take off immediately
bash sitl/launch_console.sh --drones 5 --gazebo          # same, in its own terminal window
```
Options: `-n/--drones 1..10` (default 5), `--gazebo` / `--standalone` (auto-detected if omitted), `--restart`, `--auto-launch`,
`--ekf-timeout SECONDS` (default 300; 900 in Gazebo, which can run at only 5-30% real time), and `--evidence-dir PATH`.
Experimental agent modes: `--control-mode decentralized` or `--control-mode hybrid`; peer impairments can be set with
`--peer-loss 0.1`, `--peer-latency-ms 100`, `--peer-burst-loss`, `--peer-seed 42`, and `--peer-block 2:4`.
`--auto-recover` enables one automatic rejoin attempt after a heartbeat-timeout failure, only after 3 seconds of
stable heartbeats and confirmed disarm; otherwise use `r <id>` to request recovery manually.
Every run writes a dated `runs/console/` evidence folder; see [criteria and file format](RUN_EVIDENCE.md).

Recommended 2D demo command (10 drones, calm `matek-single-compass` profile, 3-layer ellipsoid separation):

```bash
python3 -m sitl.swarm_console --drones 10 --standalone \
  --control-mode hybrid --agent-runtime independent --adaptive-swarm \
  --transition-protocol --altitude-layers 3 --layer-spacing 1.5 \
  --gate-metric ellipsoid --vertical-radius 2.0 --dashboard-port 8765
```

Recommended 3D Gazebo demo commands (6 drones, in two terminals; see [DEMO_REHEARSAL_CHECKLIST.md](DEMO_REHEARSAL_CHECKLIST.md) for scripted `sitl.fleet_ctl` runs):

```bash
# Terminal 1
STEP_MS=1.25 bash sitl/launch_gazebo_world.sh 6
# Terminal 2
python3 -m sitl.swarm_console --drones 6 --gazebo --control-mode hybrid \
  --agent-runtime independent --adaptive-swarm --transition-protocol \
  --ekf-timeout 1800 --time-scale 0.2 \
  --altitude-layers 3 --layer-spacing 1.5 \
  --gate-metric ellipsoid --vertical-radius 2.0 --dashboard-port 8766
```

Open `http://127.0.0.1:8765` (or `8766`) for the visual operator dashboard. It shows the
vehicle map, mission target, active one-hop peer graph, elected leader, compact
health state, live run metrics (with horizontal/3-D/ellipsoid gate alignment), movement
controls, directed link-fault controls, and in-flight architecture switching
(`Centralized` / `Decentralized` / `Hybrid`, via synchronized blended mode switching).
When grounded, choosing another architecture restarts cleanly; in flight, `mode <name>`
(or the dashboard button) runs the synchronized switch protocol with automatic rollback
on failure. Note: `triangle` (n=5..10), odd `ring`, and `grid` (n=3,5,8) contain odd
nearest-neighbor cycles and require `--altitude-layers 3` (2 layers are rejected at CLI
startup).

Discovery packets reach all configured agents, while guidance uses a dynamically repaired
one-hop ring. Each node independently derives active membership, elects the lowest live ID as
its component leader, and redistributes the chosen formation across the active IDs. Circular
`north,east,radius` obstacles add bounded local repulsion. These are experimental software
behaviours; they do not establish sensor-based obstacle avoidance or physical flight safety.

## Commands
| Command | Action |
|---|---|
| `launch` | arm (EKF-gated), take off and form up every grounded drone together |
| `w s a d u j [metres]` | move North / South / West / East / up / down (e.g. `w 10`); `c` returns to centre |
| `v l k x o e tri` | morph to V, line, column, diamond, ring, echelon, triangle (Hungarian slot assignment) |
| `p` | square patrol demo |
| `f <id>` / `r <id>` / `lift <id>` | land a drone to simulate failure while reserving its slot / recover and rejoin / launch one drone |
| `coord off` / `coord on` | hybrid mode only: simulate loss and restoration of coordinator heartbeats |
| `status` | role and position table |
| `q` | synchronized landing |

## Conventions (shared with launchers and Gazebo worlds)
- Drone i = ArduPilot instance `-I<i>`, SYSID i+1. Existing MAVProxy-forwarded instances may be reached on UDP 14552 + 10*i; instances launched directly by this console expose TCP 5760 + 10*i. Gazebo FDM uses port 9002 + 10*i.
- Gazebo (`--gazebo`, `--model JSON`): all instances share one home (the world origin); the checked-in 3- and 5-drone worlds spawn drones on their V slots. For 6–10 vehicles, use the generated world launcher below.
- Standalone (`--standalone`, `--model X`, matching `FRAME_TYPE 1` in `sitl/swarm_params.parm`): each drone's home is its own V slot, so the swarm starts on the ground in formation.
- Slots are offsets [N, E, D] from the centroid; every style keeps drones at least 2.5 m apart for 1-10 drones
  (tested). Hand-tuned tables for up to 5 drones are preserved; larger swarms use generators.

## Old command mapping
Old 3/5-drone consoles took off automatically and used `t` = triangle, `x` = diamond (5 drones). Now: use `launch`
(or `--auto-launch`), `tri` = triangle, `x` = diamond, `o` = ring (was circle/pentagon). `t <id>` still means lift.

## Verification status
Tested live in standalone SITL with five drones (takeoff, formation changes, movement, square patrol, injected failure and
re-election, revive and rejoin, confirmed landing). The consolidated demo suite passed 161 tests on 12 October 2026.
The five-drone Gazebo world rendered on the NVIDIA GPU and SITL connected, but EKF readiness did not converge sufficiently
for this console to take off. Later instrumented standalone runs on 14 October landed but failed at least one recorded acceptance criterion; the 15 October defense demonstrated five vehicles in QGroundControl without a completed run summary.

On 20 October, a five-drone Gazebo 3D run completed takeoff, movement, V/line changes, an injected failure and revive,
and confirmed landing. Its [recorded criteria passed](reports/GAZEBO_5DRONE_VALIDATION_2026-10-20.md). For a repeat run,
close the prior Gazebo world and console, then start one world and one console:

```bash
bash sitl/launch_gazebo_5drones.sh
# In another terminal, from the repository root:
python3 -m sitl.swarm_console --drones 5 --gazebo --ekf-timeout 900
```

Wait for all five EKFs to report ready before typing `launch`. The successful run took about 220 seconds to reach
EKF ready on this laptop. Starting a second Gazebo world on the same ports disrupts the sensor link; if a prior
SITL session has ended, restart Gazebo before trying again.

### Prepared 6–10-drone Gazebo world

For ten vehicles, start the generated world first:

```bash
bash sitl/launch_gazebo_10drones.sh
# In another terminal, from the repository root:
python3 -m sitl.swarm_console --drones 10 --gazebo --ekf-timeout 900
```

The launcher creates temporary model copies for vehicles 6–10 with unique ArduPilot FDM ports,
uses the existing checked-in models for vehicles 1–5, and generates V slots from the shared
formation library. It removes only its own temporary generated files after Gazebo exits. The
generated ten-model world loaded in a headless one-iteration smoke test. A full ten-drone Gazebo
SITL takeoff and movement run remains unverified; the complete ten-drone mission results in this
project are for 2D SITL.

The experimental hybrid and decentralized paths passed the specific standalone runs listed in
[the decentralized guide](DECENTRALIZED_SITL.md). Those runs are not Gazebo or hardware validation.
See [the hardening report](reports/HYBRID_HARDENING_2026-10-20.md) for subsequent changes and new evidence.
The adaptive ten-agent run and visual controller are documented in
[the 24 October build report](reports/ADAPTIVE_DECENTRALIZED_BUILD_2026-10-24.md).

## Independent-agent runtime and recovery controls

- `--agent-runtime independent`: every drone runs its own agent process (`sitl/independent_agent_node.py`) with its own MAVLink link and peer UDP bus (older `local`/`process` runtimes are archived under `archive/legacy_runtimes/`).
- `status`: mode/blend, fresh peer count, telemetry age, recovery state and horizontal separation.
- `coord off` / `coord on`: simulated coordinator heartbeat loss/restore in hybrid mode.
- Movement and formation changes are blocked during a fault or recovery. Hybrid mission changes
  are also blocked while the coordinator is disconnected.
- Rejoin requires fresh fleet positions and a clear straight horizontal corridor with 2.5 m clearance;
  only one recovery runs at a time. This screening is not a collision-free trajectory guarantee.
- Scripted end-to-end runner (`sitl/fleet_ctl.py`): runs a scenario script, writes `SHA256SUMS` and `GRADE.json`, and exits non-zero unless both scenario steps and strict `GRADE.json` (`PASS`) succeed.
- Controller process failure in centralized/failsafe setups requests LAND; use `kill-agent`/`restart` or `q` for orderly teardown.

Protocol and limitations: [AGENT_PROTOCOL.md](AGENT_PROTOCOL.md).


## Synchronized formation transitions (opt-in)

Add `--transition-protocol` (independent runtime with `--adaptive-swarm`) to run formation changes through prepare -> acknowledge -> common start, with local supervision and HOLD (not LAND) on abort; see `docs/TRANSITION_PROTOCOL_SPEC.md`. Without the flag the original intent-driven morph is used. Evidence so far: unit and in-memory integration tests only; not yet validated in live SITL.

## In-flight mode switching, run metrics and replay

- `mode <centralized|decentralized|hybrid>` (or the dashboard's architecture buttons) switches **all** drones in flight: every drone acknowledges, they start together, the controllers blend over ~2 s, and any failure rolls the swarm back. Per-mode behaviour when the coordinator goes silent: centralized holds then lands after 20 s; decentralized and hybrid keep flying the last mission on their peers (up to 120 s). See `docs/reports/MODE_SWITCH_LIVE_SITL_2026-10-30.md`.
- The dashboard's **Run metrics** panel shows the live minimum drone-to-drone gap against the 2.5 m gate (sampled from ~1 Hz status), margin, low-margin and violation episodes, per-drone mode / link age / tracking error and event counters. At shutdown the console writes `run_report.json` and `RUN_REPORT.md` (PASS/FAIL against the gate) into the run's evidence folder.
- **Replay** any recorded run in the same dashboard, read-only: `python3 -m sitl.replay runs/independent/<run>/evidence --port 8766 --speed 4` (a folder or an `events.jsonl`). Play/pause, speed, a scrub slider and previous/next-event buttons (mode switches, formation transitions, coordinator stream on/off, launch/land) are at the bottom of the map.

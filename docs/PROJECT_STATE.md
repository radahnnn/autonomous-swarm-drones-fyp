# Project state — start here

**Last verified:** 2026-12-09 (night), branch `wip/decentralized-sitl-handoff-20261029` (committing standalone `--model X` fix on `2b61e04` and pushing to `origin`): `724` UNIT/INTEGRATION tests + `pyflakes` passed; 2D standalone demo (`reval-20261209-2d-demo`, `--model X`, `3.804 m`) & 3D headless Gazebo demo (`reval-20261209-3d-gazebo`, `--model JSON`, `4.157 m`) strict `PASS`; 5-seed exploratory `--realistic` campaign (`exploratory-20261209-modelX`) `4/5` strict `PASS` (`0` EKF warnings across all `48/48` airborne flights, `8.1 GB` free on `/`, `0` leftover processes).
**Rule for this file:** it is the single entry point. If it disagrees with an older document, this file wins; if it is wrong, fix it in the same commit that changes the facts.

Any assistant (Claude, Codex, or other) or teammate should read, in order:
1. this file
2. `docs/history/agent-handoffs/CLAUDE_CODEX_COLLABORATION_2026-10-29.md` (live work log — append, never rewrite)
3. `docs/SOFTWARE_ACCEPTANCE_MATRIX.md` (what counts as done) and `docs/AGENT_PROTOCOL.md` (message formats)

## 0. If you are an AI agent (Codex, Claude, or other): do this first

1. Read this file fully, then the collaboration log's rules and its **latest entry** (the "next step" there is your starting task).
2. Verify before trusting: `git rev-parse --abbrev-ref HEAD && git rev-parse HEAD && git status --short`, `df -h /`, and `python3 -m pytest -q tests`. If branch, HEAD or status differ from section 7's "Last known state", **stop and report the difference** before editing.
3. Check no other assistant is currently writing to this checkout. Only one writer at a time.
4. Work from the plan in section 8, one focused commit per fix. Describe results with the evidence labels (UNIT … PHYSICAL); never present mocked tests as SITL evidence.
5. **Before you finish, update the docs** (see "How to keep this file current" below) and append a session entry to the collaboration log. Leave the tree clean where practical.
6. Reviewer role (Codex while Claude writes): read the diff and the latest log entry, run the tests, and add review findings to the log as a new entry; do not edit code unless the user hands you the writer role.

### How to keep this file current

Update this file **in the same commit** whenever a change alters any of: branch/HEAD or test count (section 7), a defect's status (section 5), an evidence level or objective status (section 4), file/folder locations (section 2), or the plan (section 8). Rules:
- Change facts, don't append commentary. Delete a defect from section 5 when fixed and note it in the changelog at the bottom with the commit hash.
- Keep "Last verified" at the top accurate (date, branch, test count). Only write a status you have actually checked; mark anything unverified as such.
- Raise an objective's status only with the evidence label that supports it, and cite the report or log path.
- Don't copy long content here; link to the report. Keep this file under ~250 lines.
- Session-by-session detail belongs in `docs/history/agent-handoffs/CLAUDE_CODEX_COLLABORATION_2026-10-29.md`, not here.

## 1. The project in one paragraph

Final Year Project BEE-60 (Dept. of Electrical Engineering, supervisor Dr. Abdul Ghafoor, deadline 31 Dec 2026): software for a swarm of multirotors flying line/V/ring/grid-style formations under **centralized**, **decentralized** and **hybrid** control, validated in a numerical simulator, ArduPilot SITL, Gazebo, and across a host/VM network boundary. Target scale 5–10 vehicles. Physical flight is mandatory for the final grade (user decision 2026-11-04) and has not happened.

**Accurate wording for the current formation work:** distributed *execution* (each drone's agent flies its own assigned trajectory) with *centralized* transition planning. Do not claim decentralized formation negotiation yet.

## 2. Where things live

| What | Location | Rule |
|---|---|---|
| **Active development checkout (this repo)** | `/home/drone/Documents/Codex/FYP_Consolidated_2026-10-12/working-copies/decentralized-sitl-20261020`, branch `wip/decentralized-sitl-handoff-20261029` | Only place code is edited. One writer at a time. |
| Frozen demo baseline | `.../working-copies/demo-master` (`master`) | Read-only. Defense fallback. |
| Research lines (read-only archives) | `.../working-copies/hw-matched-identification`, `identification-phase2-20261020`, `experimental-hybrid-20261020` | Do not edit. Identification results are preliminary. |
| History shelf (checkpoints, backups, dependencies, references) | `/home/drone/Documents/Codex/FYP_Consolidated_2026-10-12/` (not a Git repo) | Archive only. Index: `START_HERE.md` there + `docs/history/ARCHIVE_INDEX.md` here. |
| Heavy evidence (ArduPilot `.BIN` logs, raw run output) | `/media/drone/SSDSAM/FYP_Archive/` (NTFS external SSD) | Checksummed; see archive index. |
| SITL VM (Ubuntu 24.04, QEMU/KVM) | `/media/drone/SSDSAM/drone-swarm-vm/` | Single copy; not yet backed up. |
| Matek H743 parameter exports and diagnostics | `hardware/` (repo; Oct 23 export and summary copied in 2026-10-29) | Do not change hardware files unless assigned. |
| GitHub | `https://github.com/radahnnn/autonomous-swarm-drones-fyp` | Do not push/merge/PR without the user's instruction. |

Git branches (remote): `master` (frozen demo), `work/decentralized-sitl-20261020` (parent), `wip/decentralized-sitl-handoff-20261029` (active WIP), `work/corrected-phase2-20261020`, `hw-matched-identification`, `archive/*`, `checkpoint/2d-working-savepoint`. The WIP branch diverges from `master`; a merge is a separate decision, and README conflicts are expected. The reviewed source tip on 2026-11-11 was `ec575ae`.

- ArduPilot `.BIN` logs up to 2026-11-04 and pre-2026-11-19 runs (additional 621 files / 17.02 GB moved 2026-11-19) are on SSD:
  `/media/drone/SSDSAM/FYP_Archive/Runs_BIN_2026-11-04/` and `Runs_BIN_2026-11-19/`; Nov 19–20 `.BIN`s stay local.
  `tools/ekf_events.py` falls back to `Runs_BIN_2026-11-04` automatically.

## 3. Code map (this checkout)

- `swarm_core/` — numerical foundation: config profiles, drone model, graph, network emulator, formations, the shared Hungarian assignment (`assignment.py`), wind model, controllers, safety.
- `simulator/` — fast pure-Python engine and plots.
- `sitl/` — live system (ArduPilot SITL / Gazebo). Independent runtime (used by all current work):
  - console: `independent_swarm_console.py` (lifecycle, status, operator REPL) + mixins `console_clock.py`, `console_protocols.py` (mode switch, formation transitions, settling), `console_mission.py` (patrol, goto, transit + tower gap, capture, geofence), `console_metrics.py`;
  - agent: `independent_agent_node.py` (MAVLink I/O, guidance, status) + mixins `agent_safety.py` (barrier neighbours, estimate health, geofence, obstacles, peer failsafe), `agent_protocols.py`, `agent_mission.py` (leases, election, coordinator-loss policy, routes, membership);
  - pure logic: `transition_protocol.py`, `mode_switch.py`, `coordinator_election.py`, `cbf_filter.py`, `estimate_health.py`, `obstacle_sensing.py`, `gap_manoeuvre.py`, `route.py`, `geofence.py`, `formation_library.py`, `formation_transition.py`, `adaptive_membership.py`, `run_metrics.py`, `clock_budget.py`, `separation_geometry.py`;
  - tools: `swarm_console.py` (entry point), `fleet_ctl.py` (scripted scenarios), `operator_dashboard.py`, `replay.py`, `generate_gazebo_world.py`, `gz_camera.py`, `patrol_layout.py`, launch scripts.
  - Older `local|process` runtimes are preserved under `archive/legacy_runtimes/`; `sitl/swarm_console.py` is the independent-runtime entry point and `sitl/sitl_launcher.py` handles SITL startup. The archive is historical, not the current launch path.
- `experiments/` — sweeps and validation scripts. `scenarios/` — scripted live missions for `sitl.fleet_ctl`.
- `tools/parameter_table.py` → `docs/PARAMETERS.md` (constants, `*Params` fields and selected constructor defaults; not CLI defaults or profile dictionaries; a test keeps it current).
- `docs/history/legacy-scripts/` — 13 archived early scripts (not maintained).
- `tests/` — 724 tests (UNIT/INTEGRATION on 2026-12-09; they do not prove live behaviour); CI runs `pyflakes sitl swarm_core simulator experiments tests tools` (0 warnings locally).

## 4. Progress against the proposal (evidence-labelled)

Labels: UNIT, INTEGRATION, SITL, QGC, GAZEBO, VM-NETWORK, PHYSICAL (see collaboration log). No completion percentage is given (Codex review 2026-11-03: it had no stated basis); see the rows and the open items in section 8.

| Objective | Status | Highest evidence | Gap |
|---|---|---|---|
| Mathematical model / simulator | Done | UNIT/INTEGRATION | Fitted SITL parameters are preliminary; old τ=0.992 s fit was a timestamp artifact; S4 cascade model not integrated into Phase 2. |
| Centralized control | Working | SITL, GAZEBO (5 drones, 20 Oct), QGC (15 Oct) | Repeated matched live runs. |
| Decentralized control | Working in SITL | SITL (same host), VM-NETWORK (5 and 10 agents, one clean mission each) | Repeated split-host fault runs; radio. |
| Hybrid switching + in-flight mode switching | Working in SITL | SITL (same host; 10 drones, 5 live switches, 2026-10-30) | Repeated live and separate-host evidence. Hybrid violated the 2.5 m guard in 1 of 10 burst-outage seeds. |
| Formations + reconfiguration | Working in SITL/Gazebo | SITL (10 drones; synchronized transition protocol, pairs, tower-gap column, grid), GAZEBO (6 drones) | Repeated matched reliability evidence is thin; under `--realistic` some transitions are cancelled/retried; see the 2026-11-11 review. |
| Gazebo 6-drone, independent runtime | Working in individual runs | GAZEBO: survey patrol and tower gap under `--realistic` passed on 2026-11-03 and each had one strict PASS on 2026-11-05 (local raw runs); RTF ~0.19 at the 1.25 ms step | No 10-drone / wind Gazebo evidence or statistically repeated final-code campaign; see `docs/reports/REALISTIC_SIMULATION_2026-11-03.md` and the local Nov 5 summary. |
| Scaling 5→10 | Partial | 30-seed point-mass pass (2 mm worst margin); one 10-agent VM mission; 10/10 calm 10-drone SITL campaign runs strict PASS on 2026-11-05 | Thin numerical margin; realistic and repeated split-host fault runs remain open. |
| Physical prototype | Bench-checked only | PHYSICAL (USB bench: FC, sensors, GPS fix; props off) | Never flown. **ESP32 ⇄ FC link over CAN working** (PHYSICAL, 2026-12-23/24, props off, disarmed): two-way DroneCAN, MAVLink via the DroneCAN serial tunnel, ESP32 Wi-Fi bridge (UDP 14552). Telemetry + read-only requests verified; GUIDED setpoints over it not tested (`hardware/ESP32_CAN_LINK.md`). |

## 5. Known defects and risks (current)

Tracked as the backlog in `docs/history/agent-handoffs/CLAUDE_ONE_WEEK_PROMPT_2026-10-29.md`. Confirmed on 2026-10-29 (the stale/out-of-order `MissionIntent` defect was fixed in the same session; see changelog):

1. **Closed 2026-11-19 (`ca43f65`)** — `install_tcp_eof_guard` in `sitl/flight_prep.py` stops `pymavlink` TCP EOF spin/log flood (UNIT loopback test; live smoke run had 0 EOF lines).
2. **CI dependency updated (`c1e0882`)** — `.github/workflows/ci.yml` installs `.[all]` (with `pymavlink`) and lints `tools`; Python 3.10–3.12 GitHub Actions matrix run awaits push.
3. Synchronized transition protocol (`sitl/transition_protocol.py`, agent + console wiring, opt-in `--transition-protocol`): UNIT + in-memory INTEGRATION tests, and **one live 5-drone standalone SITL run** (`docs/reports/TRANSITION_PROTOCOL_LIVE_SITL_2026-10-30.md`) in which a LINE transition completed and a COLUMN transition with a killed agent ended in a coordinated HOLD (no LAND). The run exposed and fixed two bugs the tests missed. Not repeated, no loss/latency/coordinator-kill/VM runs, not the default. Remaining limits: agent aborts reach peers through the coordinator relay; command gating covers REPL/dashboard `handle` and `_set_formation`.
4. Dashboard: `session.count` vs `SwarmConsole.n` mismatch; commands lack structured results.
5. **Updated 2026-11-19 (`c1e0882`):** mode-switch protocol now uses 3-D/ellipsoid separation checks, reconciles `mode_commit_unconfirmed`, refuses split-fleet switches, and preserves `formation_hold` on pre-start retry cancel (UNIT/INTEGRATION); partial-commit mode recovery still has limited live fault runs.
6. ~~Several slot-assignment implementations~~ — the Hungarian cost/latching code is now one function (`swarm_core/assignment.py`) used by the simulator, library and planner (2026-11-01). Formation *shape* generators are still two sets (`swarm_core/formations.py` for the simulator, `sitl/formation_library.py` for live); merging them would change recorded simulator results, so it is deliberately not done.
7. **Resolved 2026-12-09 (`README.md`, `docs/CONSOLE_GUIDE.md`, `docs/DEMO_REHEARSAL_CHECKLIST.md` updated):** live demo checklist added; legacy `--agent-runtime process` docs removed. Remaining tracked-log repo hygiene: some raw `.log` evidence files under `docs/reports/evidence/VM_SPLIT_*` are in Git.
8. Algorithm review (`docs/reports/ALGORITHM_REVIEW_2026-10-29.md`): guard priority, demo label, repulsion, assignment latching, recovery-rule pin and hybrid defaults are done (simulation). **Closed 2026-10-31:** route continuation (`sitl/route.py`, live SITL). **2026-11-19:** live `SIM_STATE` (108) 3-D truth & `--altitude-layers 3` verified in 10-drone SITL (`smoke-20261119-simstate-layers3-r2`: strict `PASS`, `true_3d_coverage_min=1.0`, ellipsoid min `3.271 m`); gain sweeps and hardware remain open.
9. **Membership-change near-collisions (found 2026-10-31, mitigated 2026-11-01):** after a drone's agent died, rank-based slot redistribution sent survivors across each other (min gap 0.10 m). Barrier filter (`sitl/cbf_filter.py`) + minimum-motion Hungarian slot reassignment (`sitl/adaptive_membership.py`): live 10-drone SITL, one dead agent (the V apex), min gap **3.62 m, PASS** (`docs/reports/SAFETY_FILTER_AND_MEMBERSHIP_LIVE_SITL_2026-10-31.md`). One run per configuration; other losses / two losses / rejoin are UNIT only.
11. **Position error dominates safety (SIMULATION, 2026-11-01):** with 1.5 m GPS error all three modes fell to 0.4-0.8 m median minimum gap with collisions in about half of 30-seed trials; wind of 3-5 m/s changed little (`docs/reports/STRESS_AND_SENSITIVITY_2026-10-31.md`). The 2.5 m gate and 2.8 m barrier distance are not justified for plain GNSS; re-derive from measured error (`docs/HARDWARE_READINESS_CHECKLIST.md`, gate 3.3).
10. Data at risk: the VM image has a single copy on an external NTFS drive; the VM's fallback console password is in its setup note.

## 6. Hardware facts

Verified over USB on 2026-10-06 (`hardware/README.md`, bench, propellers off, disarmed): Matek H743-SLIM V3 running **ArduCopter 4.6.2**; gyro, accel, compass, baro healthy; GPS healthy with a 3D fix (23 satellites); X-frame quad, DShot600. Expected pre-arm notices: RC not found, 3D accel calibration needed. The Oct 23 parameter export (`hardware/params/matek_h743_quad_20261023.param`) enables the CAN port (`CAN_P1_DRIVER=1`, DroneCAN node 10) — this is *configuration only*; no CAN message path to a companion has been demonstrated.

On 2026-10-29 the real ESP32 board enumerated over USB as a CP2102 UART bridge (`/dev/ttyUSB0`) (**PHYSICAL, passive enumeration only**). No Linux CAN interface was exposed, the Matek was not attached by USB, and no serial port or CAN traffic was opened/read. The active test stopped because propellers were installed and the flight battery was connected. The Oct 23 export further records DroneCAN at 250 kbit/s and `CAN_D1_UC_SER_EN=0`; node 10 is the autopilot's DroneCAN node ID, not evidence of an ESP32 node or MAVLink command channel. Detailed evidence and the propellers-off plan: `hardware/reports/PHYSICAL_ESP32_CAN_BENCH_PLAN_2026-10-29.md`.

**Update 2026-12-23/24 (PHYSICAL, propellers off, disarmed; supersedes the CAN statements above):** an ESP32 + 3.3 V SN65HVD230 transceiver on the Matek CAN connector (no soldering) talks DroneCAN at 250 kbit/s in both directions (autopilot node 10, ESP32 node 100). MAVLink runs through ArduPilot's DroneCAN serial tunnel (`CAN_D1_UC_SER_EN = 1`, `CAN_D1_UC_S1_NOD = 100`, `S1_IDX = 0`, `S1_PRO = 2`, `S1_BD = 115200`), and the ESP32 bridges it to Wi-Fi UDP (`udpin:0.0.0.0:14552` for drone 1). A laptop with no cable to the ESP32 received heartbeats and `PARAM_VALUE` replies over Wi-Fi. The MCP2551 module had a dead CRX output; the repo's 20261006 parameter file (`CAN_P1_DRIVER = 0`) and 20261023 file (`CAN_D1_UC_SER_EN = 0`) each break the link if loaded. Use `hardware/params/matek_h743_quad_20261224_can.param`. Measured ground⇄drone link: one-way latency 25 ms mean (median 18 ms), std 29 ms with a long tail, 0.56 % isolated loss, 10 Hz telemetry with gaps up to 0.44 s (> `neighbor_timeout` 0.30 s) (`hardware/test_results/link_data_20261224/`). Full details: `hardware/ESP32_CAN_LINK.md`, `hardware/LESSONS_LEARNED.md`.

Real FC safety settings as read on 2026-12-24 (`hardware/params/matek_h743_quad_20261224_can.param`): `FS_GCS_ENABLE = 0` (GCS failsafe **off**), `FS_OPTIONS = 16`, `FS_THR_ENABLE = 1`, `FS_EKF_ACTION = 1`, `FENCE_ENABLE = 0`, battery failsafes off (`BATT_FS_LOW_ACT = 0`, `BATT_LOW_VOLT = 0`), `ARMING_CHECK = 112`, `FRAME_TYPE = 12` (Betaflight X, not the SITL `FRAME_TYPE 1`), DShot600 without bidirectional-DShot firmware, harmonic notch throttle-based (`INS_HNTCH_MODE = 1`). These must be set and reviewed before any flight.

Not verified / open:
- No physical flight has been attempted; RC link and accel calibration not done. One quad is assembled; the department has 10 drones, the team has 2.
- **Decided and demonstrated 2026-12-24:** the ESP32 is a MAVLink relay (Wi-Fi ⇄ DroneCAN tunnel); the agent stays on a computer that connects over UDP. Link to the FC = CAN (DroneCAN serial tunnel), not UART. An onboard ESP32 agent remains a possible later port.
- ~~UART first~~ (Oct 29 recommendation) superseded: the CAN tunnel works without any UART harness. UART remains a fallback. **Not yet verified:** a GUIDED setpoint over the CAN link, and the loss-of-link failsafe (Gate 2.2).
- Free ports per the port-mapping PDF: UART4/6/7/8, I2C1/2, one CAN (from notes, not re-checked on the board).
- Department fleet count remains team-reported (10 total, team has 2); no per-aircraft inventory has been completed. Inventory and bench-check each aircraft before extrapolating results.
- Hardware files are configuration records, not approval to fly. Do not modify them unless assigned.
- Propellers-off bench test of the FC link: **done for telemetry and read-only requests on 2026-12-23/24** (`hardware/ESP32_CAN_LINK.md`); the command-path test (GUIDED setpoint, failsafe on link loss) is still open.
- Details: `hardware/README.md`, `docs/HARDWARE_SOFTWARE_MAPPING.md`, `docs/PHYSICAL_NETWORK_VALIDATION_PLAN.md`; the 30 Sep / 3 Oct notes in `docs/history/agent-handoffs/` are *superseded* where they say firmware/GPS are unknown.

## 7. Working agreements

**Last known state:** branch `wip/decentralized-sitl-handoff-20261029` committing `--model X` hardening on top of `2b61e04` (`9bdbc01`, `2b61e04`, and the model-fix commit pushed to `origin/wip/decentralized-sitl-handoff-20261029` from `356085c`). Frozen `master` (`11eccfc`) and `hw/integration` (`c177a39`) separate. Checkpoint tag: `wip-checkpoint-20261029`.

- Claude's week ended; the user handed the writer role to Codex on 2026-11-11. One writer at a time. Log every session in the collaboration log; give Antigravity the handoff in `docs/history/agent-handoffs/ANTIGRAVITY_HANDOFF_2026-11-11.md` before it begins.
- Focused commits; clean tree at handoff; no push/merge/PR/history rewrite without instruction.
- Never `git reset --hard`, `git clean`, force-push, auto-rebase, broad `pkill -9 -f`. Don't delete runs, logs, evidence, backups, branches or hardware files.
- Check disk (`df -h /` — 14 GB free on 2026-11-20 after SSD archive) before full tests, SITL, Gazebo, VM runs. Confirm process/port ownership first.
- Never present mocked/unit results as live SITL evidence.

## 8. Plan

Rule set by the user (2026-11-03): this section lists only what the user asked for or what testing found. Agent
recommendations are NOT written here; new items are added only after consulting the user, and results are recorded
only once tested and proven (with their evidence label). Hardware is on hold by the user's decision.

### Approved by the user (2026-11-04, after a separate critique review) — work in this order

Facts decided: physical flight is MANDATORY for the grade; defense = demo + report + viva. Feature freeze: no new
features except the items below. Results are recorded only once tested, with evidence labels.

1. **Done 2026-11-04 (UNIT-tested; applied to recorded runs):** `sitl/run_grade.py`, written by `fleet_ctl` as
   `GRADE.json` and used by `tools.campaign_report`. Re-grade of campaign f: tower-gap 2 PASS / 1 INCOMPLETE (D5 landed by
   the estimate guard, V re-form and transit-complete milestones missed; the live report had said PASS), realistic
   1 PASS / 2 FAIL. Gazebo re-check 2026-11-04 (patrol, gap): both strict PASS.
   Stricter run evaluator (Codex review point 4): PASS only if every configured drone completes the mission, lands
   normally (landed + disarmed), the mission milestones happened and true-position coverage is complete; a drone landed
   by the flyaway/estimate guard is not PASS. Re-grade `runs/independent/campaign-20261104f` with it.
2. **Implemented, limited live evidence (2026-11-04):** `sitl/formation_consensus.py` — followers keep formation from neighbours by
   leader-follower consensus on a shared formation reference (goal only from the elected leader) plus a bounded
   (1 m) correction from neighbours' measured positions; formation *changes* are still planned centrally. UNIT-tested
   (exact tracking of a constant-velocity leader with 30 % loss; leader hand-over; ~0.8 m lag at 5 hops on turns).
   Live SITL, 10 drones, operator link cut 90 s mid-patrol (`scenarios/decentralized_cut_10.txt`, 1 run each): calm
   true min 3.21 m (strict INCOMPLETE only from a scenario-order error, fixed); realistic run 1 FAIL 1.24 m (leader
   flyaway, consistent with the EKF mechanism; exposed that a runaway neighbour pulled the correction, fixed
   `8887bd8`); realistic run 2 strict PASS, true min 4.78 m. Reliability not established (needs item 3).
   Real decentralized control in live SITL: formation kept from neighbours' relative positions (today the consensus
   correction is capped at 0.25 m in `sitl/decentralized_guidance.py`), goal from the elected leader rather than the
   operator; prove with a 10-drone run with the operator link cut mid-mission. If it cannot be done well, reword the
   claim everywhere to "distributed execution, centralized planning".
3. Statistics: `runs/independent/night-20261119b/SUMMARY.md` (SITL, matched commit `2e6daeb`, 1.0 `SIM_STATE` coverage across all graded runs): `realistic-layers3` (`7 PASS / 2 FAIL`, 1 timeout `NO GRADE`; median true ellipsoid `4.77 m`, worst `1.515 m`) vs matched `realistic-base` (`5 PASS / 3 FAIL / 1 INCOMPLETE`, 1 timeout `NO GRADE`; median `2.81 m`, worst `1.302 m`); `gap-layers3` `2 PASS` (median `4.04 m`) + 3 timeouts on `peer_off_plan` column HOLDs; `cut-layers3` `3 PASS / 2 FAIL` (median `2.79 m`, worst `2.172 m`). Prior calm baseline: `10/10` strict PASS (`night-20261105`).
4. **Implemented:** grid formation; one 10-drone SITL grid-check strict PASS on 2026-11-05, not a reliability result.
5. **Done (UNIT):** old runtimes archived under `archive/legacy_runtimes/`; active independent runtime launcher (`sitl/sitl_launcher.py`, `41a4887`) replaced broad `pkill` with PID/cmdline ownership tracking and refuses to kill foreign ArduCopter processes.
6. **Partly done:** report wording narrowed; Nov 5 6-drone Gazebo patrol/gap each strict PASS once. Nov 19–20 clean `matek-single-compass` `8×` MP4 videos (`runs/independent/night-20261119b/gazebo-{patrol,gap}-clean/VIDEO_x8.mp4`): patrol live `PASS` (`3.356 m` true min, strict `INCOMPLETE` on final V return); gap crossed gap then timed out at 75 min returning to V (`yaw_reset: 2`).

7. Approved 2026-11-04 (after the realistic flyaway explanation): (a) tune the autopilot EKF to the injected GPS noise;
   (b) altitude layers between neighbours with 3-D separation; then (c) early flyaway detection from the autopilot's
   own EKF/yaw-reset messages. Each judged with item-3 statistics, not single runs.
   2026-11-04: (a) dropped after the first matched runs (EK3_VELNE_M_NSE 0.5: 10 yaw resets / 7 lane switches / 5
   guard landings vs 0 / 1 / 0 untuned, seed 1001; n=1, but large); profile `realistic-ekf` kept, unused. (b) and
   (c) implemented; the 10-seed campaign compares realistic vs realistic + layers (user decision).

Report/viva (in parallel, low effort): theory chapter draft (communication graph model, consensus convergence and the
connected-graph condition, why the safety filter keeps drones out of each other's keep-out zone, slot-tracking loop);
comparison table vs EGO-Swarm, Vasarhelyi 2018, Crazyswarm, Skybrush (key message: GPS error limits formation spacing,
so our spacing is derived from measured error).

Hardware (when the user starts; gated by `docs/HARDWARE_READINESS_CHECKLIST.md`): props-off bench (PC -> link -> FC,
failsafes) -> one drone manual hover with an RC pilot, 5 min of logs to measure real GPS error -> retune the realistic
sim to that -> one drone GUIDED under our agent -> two drones at >= 10 m spacing -> more drones with spacing derived
from the measured error. The user provides drone details and .BIN logs.

### Not done yet (open items, 2026-11-03)

Requested by the user, not finished:
- Leader-decided tower-gap / formation decisions (today the console decides).
- Gazebo: trees as real obstacles (now scenery only); wind in Gazebo.
- Campus world (Military College of Signals, Rawalpindi; EE and SE departments) — waiting for the user's photos.
- Hardware: PC/ESP32 -> Matek link bench-tested for telemetry (2026-12-24); next the command path with props off; RC + failsafes; first hover; then
  two drones; then the 5 new ones. Gated by `docs/HARDWARE_READINESS_CHECKLIST.md`.

Codex review findings accepted by the user for fixing (2026-11-04; details and dispositions in the collaboration-log reviews):
- Addressed #1/#8 (`c1e0882`, UNIT/INTEGRATION): `mode_commit_unconfirmed` sync, split-fleet guard, and pre-start HOLD preservation; #2 console mission state races and #4 revalidation after waits remain partial; #11 structured results partial.
- Still partial: #3 final transmitted-target safety under infeasible constraints; #6 whole-column swept-path obstacle clearance; #9 end-to-end LAND preemption; #5 3-D truth/grading now implemented (`2914e99`) and verified in 10-drone SITL smoke run (`smoke-20261119-simstate-layers3-r2`), full campaign pending.
- Closed for the original reproduced cases: #7 circle-boundary barrier solver; #10 acting-coordinator renewal. #12 CI extra, #13 vacuous test, #14 scoped parameter table, #15 state documentation and #16 report wording were addressed; evidence limits remain.

Found by testing, not yet resolved:
- Tower-gap near-miss (campaign 2026-11-04 d, true 2.04 m) had a different mechanism from the yaw resets: after the
  column formed every target jumped ~11 m to the pre-transition goal, the guard flagged the lagging D1 as a flyaway and
  froze it, and D2 closed from 8 m to 5 m. Fixed in `039b44c` (goal re-based to the plan centre; speed-scaled flyaway
  allowance). Campaign f (3 runs, 10 drones, realistic): tower-gap true worst 3.32 m (was 2.04 m). 3 runs only.
- Found & fixed root cause of standalone realistic SITL mag-bias / yaw-drift / `yaw_reset` / `peer_off_plan` failures (2026-12-09, committed on `2b61e04`): `sitl/sitl_launcher.py` launched `--model quad` (`+`) with `swarm_params.parm` `FRAME_TYPE 1` (`X`), causing ~5 Hz `±131 deg/s` oscillation, compass rejection (`SS=74559`), and yaw drift; switching to `--model X` (and token-parsing model flags) restored `min_SS=107327`, passed 3/3 matched seeds (`3202`/`3101`/`3004`), passed 2D/3D demo revalidations, and scored `4/5` strict `PASS` (`0` EKF warnings; 1 timeout `gap-s4102` when D7/D9 never armed on `launch` under packet loss) in exploratory 5-seed check (exploratory only, not reliability proof). Deferred: `gazebo-patrol-clean` sensed-obstacle `tid=4` planning vs CBF, and `gazebo-gap-clean` late Gazebo D5 yaw reset.
- Formation changes require all drones airborne: after the flyaway guard lands a drone, the remaining ones cannot change formation (partial-fleet planning is a design decision for the user).
- Realistic 10-drone 2D mission: under `--realistic` (seeds 3001–3010 on `2e6daeb`), 3-layer ellipsoid lifted median true minimum separation from `2.81 m` (1-layer `5 PASS / 3 FAIL / 1 INCOMPLETE`, 1 timeout) to `4.77 m` (`7 PASS / 2 FAIL`, 1 timeout) with `100%` live `SIM_STATE` 3-D coverage; EKF yaw resets / `peer_off_plan` aborts remain the main driver of failures and column-gap timeouts.
- Formation altitude layering (`79175e9`, UNIT): `formation_layer_index()` validates 2-layer bipartiteness against proximity edges and raises `ValueError` on non-bipartite templates (10-drone `triangle` has 6 edge-disjoint odd cycles; odd `ring`; 3,5,8-drone `grid`), while `--altitude-layers >= 3` uses conflict-free graph colouring across all templates.
- Battery endurance cannot be simulated with SITL's generic quad (drain disabled); must be measured on hardware.
- Disturbance values in `--realistic` are assumptions until measured on the team's drones.
- Most results are single runs.

Waiting on the user:
- Drone details: battery (cells, mAh), GPS module, who flies RC, RC receivers per drone, drone-to-PC link.
- Campus photos; the demo date; the idea the user mentioned and has not shared yet.

## Changelog (newest first; one line per change to this file)

- 2026-12-24 — Claude (hardware session) — Recorded the working ESP32 ⇄ Matek CAN link (DroneCAN serial tunnel + Wi-Fi bridge, PHYSICAL, props off), measured link data, real FC safety-parameter state, and superseded the Oct 29 UART-first / CAN-proposal statements.
- 2026-12-09 (night) — Antigravity — Hardened `--model X`/flag parsing (`sitl/sitl_launcher.py`, `724` tests, `pyflakes` 0); revalidated 2D (`reval-20261209-2d-demo` `PASS` `3.804 m`) & 3D headless Gazebo (`reval-20261209-3d-gazebo` `PASS` `4.157 m`); 5-seed exploratory `--realistic` campaign `4/5` strict `PASS` (`0` EKF warnings, `1` un-armed launch timeout `gap-s4102`); committed & pushed WIP branch.
- 2026-12-09 (pm) — Antigravity — Fixed `--model quad` (`+`) vs `FRAME_TYPE 1` (`X`) in `sitl/sitl_launcher.py` -> `--model X` (matched `--realistic` SITL seeds `3202`/`3101`/`3004` all strict `PASS`, 0 EKF warnings, 10/10 compasses healthy).
- 2026-12-09 — Antigravity — Hardened 2D/3D demos (`9bdbc01`: `fleet_ctl` strict GRADE gating + SIGTERM cleanup, `run_metrics`/`replay`/`operator_dashboard` active-metric & 3D fidelity, early CLI validation, `run_demo.py` sys.path, Gazebo Qt env unset); updated demo guides & `docs/DEMO_REHEARSAL_CHECKLIST.md`; verified 721 tests + 2D 10-drone SITL (`3.8 m` true min) + 3D 6-drone headless Gazebo (`4.169 m` true min) strict `PASS`.
- 2026-11-20 — Antigravity — Archived 621 old .BINs (17.02 GB) to SSD and completed 32-run overnight campaign night-20261119b on 2e6daeb (realistic-layers3 7/9 PASS 4.77 m median vs baseline 5/9 PASS 2.81 m; gap 2/2 PASS + 3 timeouts; cut 3/5 PASS; 8x Gazebo MP4s).
- 2026-11-19 — Antigravity — Added TCP EOF guard (ca43f65), 3-D mode-switch separation / unconfirmed sync / HOLD retry fix / CI lint (c1e0882), and verified live 10-drone SITL SIM_STATE + 3-layer smoke test PASS (3.271 m ellipsoid, 1.0 3-D coverage); 710 tests pass.
- 2026-11-15 — Antigravity — Wired live SIM_STATE 3-D truth & coverage gates (2914e99), bipartite check & >=3-layer colouring (79175e9), ownership-based SITL cleanup (41a4887), and .BIN SIM 3-D audit (0/10 ellipsoid violations on stats-layers2); 706 UNIT/INTEGRATION tests pass.
- 2026-11-11 — Codex — Rechecked 697 tests/lint, reconciled the Nov 5 campaign and archived runtimes with this state file, recorded horizontal-truth and layer limitations, and prepared an Antigravity handoff.
- 2026-11-04 — Claude — Item 2 decentralized consensus implemented; three live operator-cut runs recorded (1 PASS realistic, 1 FAIL realistic, 1 calm).
- 2026-11-04 — Claude — User-approved work list added to section 8 (items 1-6, report, hardware sequence); item 1 (strict run grade) done; tower-gap mechanism found and fixed; campaign f re-graded.

- 2026-11-04 — Claude — Overnight: evidence for an EKF-related flyaway mechanism behind realistic near-misses (EKF yaw resets with SITL GPS position-only wander + wind), GPS wander 0.5 m, onboard flyaway guard, gap re-plan, 4 repeat campaigns + Gazebo re-check; report `docs/reports/OVERNIGHT_CAMPAIGN_2026-11-04.md`.

- 2026-11-03 — Claude — Code efficiency (no behaviour change): 13 unused scripts archived; console and agent split into mixin modules; repo lint-clean (pyflakes in CI); generated parameter table.

- 2026-11-03 — Claude — Removed the agent's 10-step recommendation plan at the user's request; section 8 now holds only user-requested or test-found items; new items only after consulting the user.

- 2026-11-03 — Claude — Added the open backlog ("Not done yet") under section 8.

- 2026-11-03 — Claude — Tower-gap manoeuvre PASS in 2D (10) and Gazebo (6, real towers) under --realistic after widening the gap column (8 m), slower pass, 180 s cap, refusal handling.

- 2026-11-03 — Claude — Estimation-health guard, transient-cancellation retry, dashboard upgrade (mission buttons, camera gallery, sensed obstacles, per-drone status, realism badge), tower-gap manoeuvre (`transit`). Gazebo 6-drone survey patrol under --realistic PASS (4.81 m); 10-drone tower gap works up to the V re-form but FAIL (0.85 m between column members). See the report update.

- 2026-11-03 — Claude — `--realistic` simulation + attribution matrix (GPS error is the disturbance that matters); fixed: Gazebo arming (1.25 ms step), position-sigma tuning, formation scale 1.4, settle-before-plan, battery model (drain off, endurance to be measured on hardware), run report fails on ground contact. Final realistic 10-drone run: 3/4 formation changes completed, FAIL from one estimate-glitch near-miss -> estimation-health guard is next. Report `docs/reports/REALISTIC_SIMULATION_2026-11-03.md`.

- 2026-11-01 — Claude — Gazebo survey-patrol built (UNIT-tested, NOT yet flown end to end): drone cameras + PNG capture (`sitl/gz_camera.py`, console `capture`), ground/markers/poles/trees in generated worlds, simulated range sensing of obstacles shared over the peer link (`sitl/obstacle_sensing.py`), world-anchored `pairs`/`pairs_b` formations, `goto`, `--time-scale`, 2.5 ms physics step (RTF 0.14 -> 0.3-0.4), `sitl/patrol_layout.py`, `scenarios/gazebo_patrol.txt`. **Open blocker:** in the patrol world the drones would not arm: "Arm: Gyro 0 rate 403Hz < loop rate*1.8 720Hz" (run 4 at the same 2.5 ms step armed fine; cause unknown). Trees are scenery only; wind not in Gazebo yet.
- 2026-11-01 — Claude — Barrier filter + minimum-motion slot reassignment validated live (defect 9: min gap 0.10 -> 3.62 m, PASS); added wind model + 30-seed stress sweep, parameter-sensitivity sweep, min-jerk smoothing consolidation, clock-sync error budget (leads that cannot cover it are refused), ellipsoid separation gate, single assignment function, scenario runner `sitl/fleet_ctl.py`, hardware-readiness checklist; fixed relative `--evidence-dir` start failure. Test count 671. Gazebo 6-drone: world generator N/E swap fixed + 2.5 ms physics step (RTF 0.14 -> 0.3-0.4); run 4 PASS (3.22 m). Remaining: repeat Gazebo runs, routes/kill in Gazebo, 10 drones.
- 2026-10-31 — Claude — Acting-coordinator failover (`sitl/coordinator_election.py`) validated live with 10 drones (centralized survives operator loss; leader death hands over with a higher term); live run exposed near-collisions after a membership change (min gap 0.10 m among survivors) -> new defect 9; cached-intent expiry bug fixed; roadmap features 2, 3, 4, 5, 7 of 7 done (remaining: control-barrier filter, wind/GPS stress tests). Test count 618.
- 2026-10-31 — Claude — Mission routes (`sitl/route.py`, `patrol`/`route` commands): decentralized and hybrid swarms keep patrolling without a coordinator, centralized holds; live run exposed and fixed a route-speed vs setpoint-slew flaw (cap 0.4 m/s); roadmap features 2, 4, 5, 7 of 7 done (remaining: coordinator election, control-barrier filter, wind/GPS stress tests). Test count 595.
- 2026-10-31 — Claude — Geofence + altitude layers (`sitl/geofence.py`), operator altitude floor (2 m), metrics/replay validated live with 10 drones; roadmap features 4, 5, 7 of 7 done (remaining: mission continuation, coordinator election, control-barrier filter, wind/GPS stress tests). Test count 573.
- 2026-10-31 — Claude — Added live run-metrics panel + run report (`sitl/run_metrics.py`) and read-only replay (`python3 -m sitl.replay`); roadmap features 4 and 5 of 7 done (remaining: geofence + altitude staggering, mission continuation, coordinator election, control-barrier filter, wind/GPS stress tests). Test count 559.
- 2026-10-30 — Claude — In-flight synchronized control-mode switching (`sitl/mode_switch.py`, console `mode <name>`, dashboard buttons) validated live with 10 drones; per-mode coordinator-loss policy; 10-drone ring/CI/link-loss hardening; research report added; test count 543.
- 2026-10-30 — Claude — First live SITL run of the transition protocol; two fixes (peer memory, goal drift/pre-start abort); report + compact evidence added.
- 2026-10-30 — Claude — Wired the transition protocol into agent and console (opt-in flag) with INTEGRATION tests; defect 3 updated; test count 417.
- 2026-10-30 — Claude — Hybrid defaults changed (timeout 1.2 s, fallback dead_reckon) on sweep evidence; defect 8 updated; test count 412.
- 2026-10-30 — Claude — Algorithm fixes 3.1/3.2/3.6 committed (`17ad625`); hybrid mixed-mode diagnosis recorded; test count 409.
- 2026-10-29 — Claude — Added `docs/reports/ALGORITHM_REVIEW_2026-10-29.md` (numerical-simulation evidence) and its findings as defect 8.
- 2026-10-29 — Claude — Added `sitl/transition_protocol.py` + 41 UNIT/simulated-channel tests (not yet wired into the runtime). Test count 359.
- 2026-10-29 — Claude — Added `docs/TRANSITION_PROTOCOL_SPEC.md` (draft); sharpened defect 3 with the verified gating gap.
- 2026-10-29 — Codex — Recorded PHYSICAL passive ESP32 USB enumeration, clarified what the Oct 23 DroneCAN settings do not prove, selected UART/MAVLink as the first command-path recommendation, and linked the propellers-off CAN/fleet bench plan.
- 2026-10-29 — Claude — Fixed stale/out-of-order `MissionIntent` handling in `sitl/independent_agent_node.py` (sequence check moved before any state change); added `tests/test_mission_intent_ordering.py` (UNIT). Removed the defect from section 5.
- 2026-10-29 — Claude — Corrected hardware facts (firmware ArduCopter 4.6.2 and GPS fix were bench-verified Oct 6; CAN enabled in Oct 23 params); copied the Matek Oct 23 export and summary into `hardware/`.
- 2026-10-29 — Claude — Created. Consolidated scattered project state; archived the Antigravity checkout and moved heavy logs/runs to the SSD (see `docs/history/ARCHIVE_INDEX.md`).

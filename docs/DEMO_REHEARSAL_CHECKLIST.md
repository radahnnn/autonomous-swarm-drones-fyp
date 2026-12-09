# Demo Rehearsal Checklist (2D & 3D Software Demos)

Use this checklist before and during the software demonstration. All commands below run on simulated ArduPilot SITL / Gazebo environments (`SITL` / `GAZEBO`), **not** physical hardware.

---

## 1. Clean Pre-Flight Setup (2 minutes)

Run from the repository root (`/home/drone/Documents/Codex/FYP_Consolidated_2026-10-12/working-copies/decentralized-sitl-20261020`):

```bash
git rev-parse --abbrev-ref HEAD && git status --short -uno
df -h /                                 # keep >= 8 GB free before Gazebo / 10-drone SITL
pgrep -af 'arducopter|gz sim|independent_agent_node|swarm_console' || echo "Clean"
ss -H -lun | grep -E ':(9002|9012|9022|5760)' || echo "Ports free"
```

- If `pgrep` shows leftover processes from an earlier run, exit that console cleanly or stop only your own PIDs. **Never** run broad `pkill -9 -f`.
- Run fast unit sanity check if you just pulled changes: `python3 experiments/run_demo.py --profile assumed_baseline --seed 123 --output-dir /tmp/demo-sanity && rm -rf /tmp/demo-sanity`.

---

## 2. 2D Demo Path (10-Drone Standalone SITL `--model X` + Dashboard)

**Best reliability for live interactive demo:** calm `matek-single-compass` profile (default for independent runtime, `--model X` matching `FRAME_TYPE 1`) with 3 altitude layers and ellipsoid gating.

### Startup
- **Interactive demo (recommended for live operator control + browser map):**
  ```bash
  python3 -m sitl.swarm_console --drones 10 --standalone --control-mode hybrid \
    --agent-runtime independent --adaptive-swarm --transition-protocol \
    --altitude-layers 3 --layer-spacing 1.5 --gate-metric ellipsoid --vertical-radius 2.0 \
    --dashboard-port 8765
  ```
- **Scripted benchmark alternative (~10.5 min unattended):**
  ```bash
  python3 -m sitl.fleet_ctl scenarios/realistic_2d_10.txt --drones 10 \
    --out runs/independent/<demo-run-name> \
    --extra "--restart --altitude-layers 3 --layer-spacing 1.5 --gate-metric ellipsoid --vertical-radius 2.0 --dashboard-port 8765"
  ```
- Open **`http://127.0.0.1:8765`** in a browser. Confirm the realism line shows `2D Standalone · Simulation: ideal (no disturbances) · 3 alt layers` and metrics show `gate 2.5 m (ellipsoid)`.

### What to Show (3–5 minutes interactive)
1. Wait for `wait swarm ready` / `10 / 10 healthy agents`. Click **Launch all** (`launch`).
2. Start patrol (`patrol square 12 0.3`) and point out the live peer graph, leader star, and real-time separation trace.
3. Click **Decentralized**, then **Cut coordinator** (`coord off`) / **Restore coordinator** (`coord on`), or **Block link** `1 -> 2` to show the swarm stays flying and connected.
4. Click **Centralized** (`mode centralized`) or switch back to **Hybrid**, stop patrol (`route stop`), and morph formations: **Line** -> **V** -> **Column** -> **V** (`v`, `line`, `column`).
5. **Kill agent** on D1 while hovering to show elected leader failover + CBF collision barrier keeping peers clear (`fail 1` / `restart 1` or re-anchor before landing).
6. Click **Land all** (`land`) and wait for all 10 drones to report disarmed.

### Expected Outputs
- Folder under `runs/independent/<timestamp>/` (or `--out <dir>/evidence/<timestamp>/`):
  - `run_report.json` & `RUN_REPORT.md`: `result: "PASS"`, `evidence_coverage >= 0.95`, `true_3d_samples == true_samples`, `ground_contacts_while_armed: 0`.
  - If run with `fleet_ctl`: `GRADE.json` (`verdict: "PASS"`), `driver.log`, `SHA256SUMS`.

---

## 3. 3D Demo Path (6-Drone Gazebo Harmonic `--model JSON` + Dashboard)

**Note on speed:** Gazebo Harmonic runs at **~0.16–0.22× real time** on this laptop (`--time-scale 0.2`). Start the Gazebo window 2–3 minutes before your turn if showing it live, and keep `--ekf-timeout 1800`.

### Startup (Two Terminals)
1. **Terminal 1 — Gazebo 3D World** (choose either general 6-drone world or survey patrol with poles/cameras):
   ```bash
   STEP_MS=1.25 bash sitl/launch_gazebo_world.sh 6
   # OR survey patrol world (with obstacle pole + trees + camera feed):
   # bash sitl/launch_gazebo_patrol.sh
   ```
   *(If launching `cinewhoop_5drones.sdf`, use `bash sitl/launch_gazebo_5drones.sh` with `--drones 5`.)*
2. **Terminal 2 — Swarm Console** (after Gazebo viewport appears):
   ```bash
   python3 -m sitl.swarm_console --drones 6 --gazebo --control-mode hybrid \
     --agent-runtime independent --adaptive-swarm --transition-protocol \
     --ekf-timeout 1800 --time-scale 0.2 \
     --altitude-layers 3 --layer-spacing 1.5 --gate-metric ellipsoid --vertical-radius 2.0 \
     --dashboard-port 8766
   ```
   *(For scripted survey patrol, pass `$(python3 -m sitl.patrol_layout console-args)` as extra args with `scenarios/gazebo_patrol.txt`.)*
3. Open **`http://127.0.0.1:8766`** beside the Gazebo window.

### What to Show
1. Wait for EKF readiness (can take 2–4 min wall clock in Gazebo) and run `launch`.
2. Show the synchronized 3D takeoff in Gazebo mirrored on the 2D dashboard (`3D Gazebo` indicator).
3. Run a formation change (`formation line` -> wait complete -> `formation v`), `mode decentralized`, and `mode centralized`.
4. *(If using survey patrol world)*: `patrol square 10 0.4` + `capture corner_NE` to show live drone camera thumbnails in the dashboard.
5. Issue `land` and wait until all 6 drones land cleanly and disarm.

### Expected Outputs
- Same evidence artifacts as 2D (`run_report.json`, `RUN_REPORT.md`, `events.jsonl`, plus `captures/*.png` if patrol camera world was used).

---

## 4. Ownership-Safe Shutdown

1. Always end the flight with **`land`** (or click **Land all**) and wait for all agents to confirm disarmed.
2. Quit the console with **`q`**. The console stops only its own child agent processes and the ArduPilot SITL instances it launched (`processes.json` / `sitl-instances/*.pid`).
3. Close Terminal 1 Gazebo cleanly with **`Ctrl+C`** in that terminal (its trap cleans only its temporary `/tmp/swarm-gazebo-*` dir).
4. Double-check cleanliness:
   ```bash
   pgrep -af 'arducopter|gz sim|independent_agent_node' || echo "All clean"
   ```

---

## 5. Known Limitations (State Honestly During Q&A)

- **Software simulation only:** `SITL` and `GAZEBO` results do **not** establish physical-airframe flight readiness or hardware endurance (SITL battery drain is disabled).
- **Architecture:** Distributed flight execution + local CBF safety filtering + peer heartbeat consensus, paired with centralized transition planning on the console.
- **`--realistic` disturbance profile:** Synthetic GPS position-only circle wander (`SIM_GPS1_HNSE=0.5`) + 3 m/s wind + degraded peer radio. Historical `--model quad` runs (`night-20261119b`, `2e6daeb`) suffered ~5 Hz `+`/`X` mixer oscillations and EKF3 yaw resets (~2/10 FAIL); switching standalone SITL to `--model X` eliminated that compass/oscillation failure across 3 matched seeds and a 5-seed exploratory check (`4/5` strict `PASS`, `0` EKF warnings; 1 timeout `gap-s4102` when 2 drones missed arming on `launch` under packet loss). Five seeds are exploratory only, not reliability proof, and two Gazebo-only issues remain deferred (`gazebo-patrol-clean` sensed-obstacle `tid=4` planning vs CBF, and `gazebo-gap-clean` late D5 yaw reset). Use the calm default profile for interactive live demos unless demonstrating `--realistic`.
- **3-layer requirement for `triangle`:** Non-bipartite templates (`triangle` n=5–10, odd `ring`, odd `grid`) require `--altitude-layers 3` or higher.

---

## 6. Fallback Plan If Live Demo Fails or Runs Slow

1. **Interactive Replay in the Live Dashboard (zero SITL/Gazebo startup lag):**
   ```bash
   python3 -m sitl.replay runs/independent/smoke-20261119-simstate-layers3-r2/evidence --port 8767 --speed 4
   ```
   Open `http://127.0.0.1:8767` and scrub directly to mode switches, formation transitions, and separation metrics. (Also check `runs/independent/demo-check-20261209-2d-calm/evidence` if present.)
2. **Pre-recorded `8×` Gazebo 3D Showcase Videos:**
   - Survey patrol (6 drones, live `PASS`, `0` EKF warnings, 3.36 m true min gap): `runs/independent/night-20261119b/gazebo-patrol-clean/VIDEO_x8.mp4`
   - Tower-gap column squeeze (6 drones): `runs/independent/night-20261119b/gazebo-gap-clean/VIDEO_x8.mp4`
3. **Offline Statistics & Plot Regeneration:**
   ```bash
   python3 -m tools.campaign_report runs/independent/night-20261119b
   python3 experiments/run_demo.py --profile assumed_baseline --seed 123
   ```

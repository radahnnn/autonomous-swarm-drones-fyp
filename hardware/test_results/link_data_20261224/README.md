# Real link + telemetry data for the software side (2026-12-24)

Measured on the real hardware so the simulator's network and telemetry assumptions can be
replaced by measured values. Recorded with `hardware/scripts/record_link_data.py` (180 s).

**Path measured:** laptop ⇄ Wi-Fi (UDP 14552) ⇄ ESP32 ⇄ DroneCAN 250 kbit/s (MAVLink tunnel,
115200) ⇄ Matek H743-SLIM V3 (ArduCopter 4.6.2). A direct-USB link was measured at the same time
as a baseline.

**Conditions:** one drone on the bench, **disarmed, props off, stationary, indoors (no GPS fix)**.
Lab 2.4 GHz network shared with other devices, ESP32 RSSI about −66 to −73 dBm, laptop a few
metres away. Only TIMESYNC pings and telemetry-rate requests were sent (no arming, no commands,
no parameter writes).

## 1. Numbers for `swarm_core` (ground station ⇄ drone link)

| `swarm_core` parameter | Current value (assumed) | **Measured: Wi-Fi + ESP32 + CAN** | USB baseline |
|---|---|---|---|
| `latency_mean` (one-way, s) | 0.020 | **0.025** | 0.0059 |
| `latency_std` (s) | 0.005 (`WirelessChannel` default) | **0.029** (heavy tail, see below) | 0.0006 |
| `packet_loss_rate` | 0.0 | **0.0056** (5 of 900) | 0.0 |
| `p_g_to_b` | 0.05 per sim step (engine default) | **0.0056 per 0.2 s ≈ 0.0014 per 0.05 s step** | 0 |
| `p_b_to_g` | 0.20 per sim step | **every outage < 0.2 s → ≥ 0.25 per 0.05 s step** | n/a |
| `neighbor_timeout` (s) | 0.30 | **telemetry gaps up to 0.44 s seen at 10 Hz** (see §2) | |

One-way latency is estimated as RTT/2, which assumes a symmetric link. The pings ran at 5 Hz
(0.2 s steps). The simulator steps at `dt = 0.05` s, so the per-step values above are converted:
`p_step = 1 − (1 − p_0.2s)^(0.05/0.2)`.

**Round-trip time (ms), 900 pings at 5 Hz:**

| | mean | std | min | p50 | p95 | p99 | max |
|---|---|---|---|---|---|---|---|
| Wi-Fi + ESP32 + CAN | 50.0 | 58.3 | 14.4 | 36.2 | 114.0 | 293.9 | 713.9 |
| USB direct | 11.7 | 1.2 | 3.0 | 11.7 | 13.5 | 14.7 | 19.1 |

What this means for the models:
- The **median** is close to the assumed 20 ms one way (18 ms), but the link has a **long tail**.
  5 % of round trips take over 114 ms, and the worst took 714 ms. A Gaussian with std 5 ms
  underestimates this badly. A log-normal or empirical distribution (sample from
  `rtt_wifi_can.csv`) is more realistic.
- **Loss is low (0.56 %) and isolated.** No two consecutive pings were lost in this run. Bursty Gilbert-Elliott outages
  of the size used in the outage sweeps were **not** seen on the bench. (An earlier 180 s run the
  same night was overwritten, but its worst case was 2 lost in a row, 0.4 s.) Real outages would come
  from range, obstacles or interference in flight.
- The CAN tunnel + Wi-Fi adds roughly **+19 ms one-way on average** over USB.

## 2. Telemetry rates actually delivered (requested → achieved)

| Message | Requested | Achieved | Largest gap |
|---|---|---|---|
| GLOBAL_POSITION_INT | 10 Hz | 9.98 Hz | 444 ms |
| LOCAL_POSITION_NED | 10 Hz | not sent (no position estimate without GPS indoors) | – |
| ATTITUDE | 10 Hz | 9.98 Hz | 444 ms |
| GPS_RAW_INT | 5 Hz | 5.01 Hz | 609 ms |
| SYS_STATUS | 2 Hz | 1.99 Hz | 1233 ms |
| HEARTBEAT | 1 Hz (default) | 0.99 Hz | 2049 ms |

All streams together used well under the tunnel's 115200 baud. Gaps above about 2× the period
come from the same latency spikes as above. **`neighbor_timeout = 0.30` s is shorter than the
0.44 s gaps measured here**, so on real hardware drones would occasionally be dropped from
neighbour memory during normal operation. Consider raising it to about 0.5–0.6 s, or keep it and
treat this as a test case.

## 3. Not measured yet (needs outdoor or multi-drone tests)

- **`gps_noise_std`**: no GPS fix indoors. Re-run `record_link_data.py` outdoors with the drone
  stationary. `summary.json` then reports `gps_stationary.gps_noise_std` in metres.
- **Drone-to-drone (peer) links:** only one ESP32 exists so far. This data is ground ⇄ drone.
- **In-flight / range effects:** bench only.

## 4. Files

| File | Contents |
|---|---|
| `summary.json` | All the numbers above, machine-readable |
| `rtt_wifi_can.csv` | Every ping over Wi-Fi + CAN: `seq, t_send_unix, rtt_ms` (blank = lost) |
| `rtt_usb.csv` | Same, over direct USB (baseline) |
| `telemetry.csv` | Telemetry samples: `t` (s from start), `msg`, then fields a–g:<br>GLOBAL_POSITION_INT: lat, lon (1e-7 deg), alt, relative_alt (mm), vx, vy, vz (cm/s)<br>ATTITUDE: roll, pitch, yaw (rad), roll/pitch/yaw speed (rad/s)<br>GPS_RAW_INT: fix_type, satellites, lat, lon, alt, eph, epv<br>SYS_STATUS: voltage (mV), current (cA), remaining (%), drop_rate_comm, errors_comm |
| `arrivals.csv` | Receive time of every message (for rate / gap / jitter analysis) |
| `telemetry.tlog` | Raw MAVLink log. Opens in Mission Planner, MAVExplorer or pymavlink. |

Re-run (drone disarmed, ESP32 on Wi-Fi, FC on USB optional):

```bash
python hardware/scripts/record_link_data.py --udp 14552 --usb COM11 --seconds 180 --out hardware/test_results/link_data_YYYYMMDD
```

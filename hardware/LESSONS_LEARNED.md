# Hardware lessons learned and checklists (read before touching the drone)

Everything below was learned the hard way while getting the ESP32 ⇄ flight-controller CAN link
working (Dec 2026). Each rule says **what to do**, then **why** (what went wrong without it).
Full technical details are in [ESP32_CAN_LINK.md](ESP32_CAN_LINK.md). Measured link data is in
[test_results/link_data_20261224/](test_results/link_data_20261224/README.md).

---

## 1. Safety rules (always)

- **Propellers OFF for every bench test.** No exceptions.
- **Never arm** and never send motor, RC-override, mode or position commands during bench work.
  Test scripts in `scripts/` send only read requests (`PARAM_REQUEST_READ`, `TIMESYNC`,
  telemetry-rate requests), and `record_link_data.py` refuses to run if the drone is armed.
- **ESP32 pins are 3.3 V max.** Never connect any ESP32 pin to 5 V or the battery.
- **No soldering on the flight controller** (department rule). Use only its existing connectors.
- **Before any flight**, the open items in §8 must be cleared with the supervisor.

## 2. Flight controller parameters

| Do | Why |
|---|---|
| **Never load `params/matek_h743_quad_20261006.param`** into the FC | It has `CAN_P1_DRIVER = 0` and no tunnel settings. Loading it **switches the CAN link off**. This happened twice: the bus went completely silent and the tunnel stopped. |
| **Never load `params/matek_h743_quad_20261023.param`** either | CAN is on there, but `CAN_D1_UC_SER_EN = 0`, so the **MAVLink tunnel is off**: CAN link OK, but no MAVLink reaches the ESP32 |
| Use `params/matek_h743_quad_20261224_can.param` as the reference | It's the known-good dump with CAN + MAVLink tunnel enabled |
| **Back up all parameters before and after any change:** `python hardware/scripts/fc_params.py COM11 backup before_<date>.param` | Settings were lost without warning, and a backup is the only way to see what changed and restore it |
| After changing parameters, **reboot and read them back** (`fc_params.py COMx find CAN_`) | Some settings only take effect, or even appear, after a reboot |
| Set `CAN_D1_UC_SER_EN = 1`, **reboot**, *then* set `CAN_D1_UC_S1_*` | The `S1_*` parameters stay hidden until SER_EN is on and the FC has rebooted |
| Close Mission Planner / QGroundControl before running the Python scripts | Only one program can open the FC's COM port |
| Commit a fresh parameter dump to `params/` whenever the FC setup changes, with the date in the name | So the repo never again holds a stale file that silently undoes working settings |

The 9 parameters the CAN link needs are in [ESP32_CAN_LINK.md §3](ESP32_CAN_LINK.md#3-flight-controller-parameters).

## 3. CAN wiring and transceiver

| Do | Why |
|---|---|
| Use an **SN65HVD230** (3.3 V) transceiver, RX straight to GPIO18 | The first module, a 5 V MCP2551, had a **dead CRX (receive) output**. It also needs a resistor divider, which made debugging harder. |
| **Run `esp32/CAN_Link_Test` first** on any new drone or wiring change | It checks the RX pin, scans bit rates, and proves both directions in about 20 s, and its messages say what's wrong |
| Common ground between ESP32, transceiver and FC | CAN needs a shared reference |
| Do **not** connect the FC's 5 V CAN wire | The SN65HVD230 runs from the ESP32's 3.3 V |
| Quick meter checks (powered, idle bus): 3V3 ≈ 3.3 V, GPIO18 ≈ 3.3 V, CANH ≈ CANL ≈ 2.0 V. Power off: CANH–CANL ≈ 60 Ω (both ends terminated) or ≈ 120 Ω | These readings found most wiring faults quickly |
| **CANH/CANL both steady at 2.0 V with the FC powered means the FC isn't transmitting.** Check `CAN_P1_DRIVER` first. | We spent a long time on wiring when the real cause was CAN switched off in the FC |
| FC CAN health is in `@SYS/can0_stats.txt`, read with `scripts/fc_can_check.py COMx` (read-only) | `tx_success 0` + `ECR 0x80` means the FC sends but nobody acknowledges (receive side dead). Silence on the ESP32 means the FC isn't sending. |

## 4. ESP32 firmware

| Do | Why |
|---|---|
| **Never commit a real Wi-Fi password.** Keep `YOUR_WIFI_NAME` / `YOUR_WIFI_PASSWORD` in git and type the real values only on your own machine. | The repo is shared, and the password would be public forever in git history |
| Use a **2.4 GHz** network | The classic ESP32 has **no 5 GHz radio** (older docs in this repo say 5 GHz, which is wrong) |
| Give each drone's ESP32 a unique `DRONE_ID` (1, 2, 3…) | It sets the UDP port: `14552 + 10 × (DRONE_ID − 1)` |
| `MY_NODE_ID` (100) must equal `CAN_D1_UC_S1_NOD`, and `TUNNEL_PORT` (0) must equal `CAN_D1_UC_S1_IDX` | Otherwise the FC sends tunnel data to a node that ignores it, or the other way round |
| `CAN_TIMING` (250k) must equal `CAN_P1_BITRATE` | Wrong bit rate means bus errors and no link |
| After uploading, **close the Arduino Serial Monitor** before running scripts on that COM port | It holds the port and scripts fail with "Access denied" |
| Diagnose with `OUTPUT_MODE 0` (DIAG): look for `LINK ESP->FC: OK  FC->ESP: OK` and `tunnel pkts > 0` | `LINK` OK but `tunnel pkts 0` means the FC's tunnel settings (`CAN_D1_UC_SER_EN`, `S1_*`) are off. The FC sends a tunnel keepalive every 500 ms when they're set. |

## 5. Software side (connecting to the real drone)

| Do | Why |
|---|---|
| Connect with **`udpin:0.0.0.0:14552`** (drone 1; +10 per drone) | `127.0.0.1` (the SITL setting) only accepts packets from the laptop itself, so the drone's packets are ignored |
| **Request telemetry streams** (`SET_MESSAGE_INTERVAL` or `REQUEST_DATA_STREAM`) | Over this link the FC sends only HEARTBEAT until asked. QGC/Mission Planner request automatically, but custom code must. |
| Keep total telemetry modest | The tunnel runs at 115200 baud. Position + attitude at 10 Hz, GPS at 5 Hz and status at 2 Hz is fine. |
| **Raise `neighbor_timeout` from 0.30 s to about 0.5–0.6 s** (or treat it as a test case) | Real telemetry at 10 Hz showed gaps up to **0.44 s**, so drones would be dropped from neighbour memory during normal operation |
| Use measured link values, not the assumed ones: one-way latency **25 ms mean, 29 ms std (long tail)**, loss **0.56 %** | The assumed 20 ± 5 ms and 0 % loss are too optimistic. See `test_results/link_data_20261224/`. |
| Laptop on the **same Wi-Fi** as the ESP32, and Windows Firewall allowing Python/QGC on that network | Otherwise no packets arrive |
| Reset the ESP32 if you change which laptop is the ground station | It locks onto the first ground station that sends it a packet |

## 6. Laptop / USB / repo practicalities

| Do | Why |
|---|---|
| Expect **only one of FC or ESP32 on USB at a time** on the test laptop. Once FC parameters are set, the FC only needs **battery** power. | Plugging in the second device made the first disappear |
| Use a **data** USB cable | Charge-only cables give power but no COM port |
| FC ports on Windows: "ArduPilot MAVLink" (e.g. COM11) is for scripts and QGC, "ArduPilot SLCAN" is not | Scripts on the SLCAN port get no heartbeat |
| On Windows, clone with `git -c core.longpaths=true clone …` into a short path (e.g. `Documents\`) | Some file names exceed Windows' path limit, and the checkout breaks |
| Check the ESP32's **power wire** if it drops off Wi-Fi (`Test-Connection <ESP IP>`) | A loose power wire made the ESP32 disappear mid-test |
| If an ESP32 resets with **`Brownout detector was triggered`** as soon as Wi-Fi starts, change the USB cable/power source; if that fails, **use another ESP32 board** (or add 470–1000 µF across 3V3–GND) | Drone 2's first ESP32 ran CAN fine but reset ~40× in 25 s with Wi-Fi on, on every port and even at low TX power. A third board worked first time. Lowering `WIFI_TX_POWER` does not fix the start-up spike. |
| Give every flight controller its own **`SYSID_THISMAV`** (drone 1 = 1, drone 2 = 2) | Drone 2 had drone 1's settings loaded, including `SYSID_THISMAV = 1`, so the laptop could not tell the two apart |
| After loading another drone's parameter file, **recalibrate accelerometer and compass** | Calibration values are per board, and drone 2 appears to carry drone 1's |

## 7. Debug order that works (from symptom to cause)

1. **ESP32 on USB, run `CAN_Link_Test`.** If the RX pin fails, fix the wiring or transceiver first.
2. **All rates SILENT?** Then the FC isn't sending. Is the FC powered (battery)? Is `CAN_P1_DRIVER = 1`?
3. **ERRORS at every rate?** CANH/CANL are swapped or loose. **MATCH at another rate?** Fix `CAN_P1_BITRATE`.
4. **TWO-WAY CONFIRMED but `tunnel pkts 0` in `ESP32_DroneCAN_Node`?** Set the tunnel parameters (two reboots).
5. **Tunnel OK but no data at the laptop?** Check Wi-Fi (same network, 2.4 GHz), `udpin:0.0.0.0`, the firewall, and stream requests.

## 8. Open items before anyone flies

- **CrashDump / watchdog reset:** on 15 Dec the FC reported `Internal errors 0x800 … watchdog_rst`
  and `CrashDump data detected`. Cause unknown. It blocks arming and must be understood and cleared.
- **PreArm notices:** "RC not found" (transmitter needed) and "3D Accel calibration needed".
- **Battery:** read 21.1 V on 24 Dec. Charge it fully (low if it's a 6S pack).
- **Failsafe for Wi-Fi loss** (GCS failsafe), an **RC transmitter** as manual backup, and a geofence.
- **ESP32 power on the drone:** a USB power bank is simplest. Agree any supply from the flight
  battery with the supervisor. Mount the ESP32 antenna away from carbon fibre and power wires,
  and re-check RSSI.
- **GPS noise** hasn't been measured yet (indoors). Re-run `scripts/record_link_data.py` outdoors.
- Test every new command **props off** first.

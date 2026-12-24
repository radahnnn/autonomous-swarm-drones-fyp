# Physical Drone Hardware Integration (Matek H743-SLIM V3)

> 🛑 **Read [LESSONS_LEARNED.md](LESSONS_LEARNED.md) before working on the drone.** It lists the safety
> rules, the parameter files you must never load, and the mistakes that already cost us days.

This directory contains configuration, parameter backups, diagnostic scripts, and documentation for the physical swarm quadcopter hardware connected and verified via USB-C MAVLink.

---

## 1. Hardware Overview & Identification

* **Flight Controller:** **Matek Systems H743-SLIM V3**
  * **Processor:** STM32H743VIH6 @ 480 MHz
  * **IMU:** Dual InvenSense ICM-42688-P
  * **Barometer:** Infineon DPS368
  * **Hardware UUID / Serial:** `180041000F51333531333639`
  * **USB Vendor/Product ID:** VID `0x1209` / PID `0x5740`
* **Autopilot Firmware:** **ArduCopter v4.6.2** (Git hash: `31656264`, ArduPilot on ChibiOS)
* **Airframe:** **Quadcopter** (`MAV_TYPE_QUADROTOR`)
  * Layout: Betaflight-style X frame (`FRAME_CLASS = 1`, `FRAME_TYPE = 12`)
  * ESC Protocol: **DShot600** digital motor signaling (`MOT_PWM_TYPE = 6`)
  * Battery Monitoring: Analog current & voltage sensing (`BATT_MONITOR = 4`)

---

## 2. Diagnostics & Bench Verification Results (Oct 6, 2026)

* **Arming State:** `DISARMED` (powered safely via USB bus power, 0.00 V main battery reading).
* **Sensors Status:**
  * 3D Gyroscope: **HEALTHY**
  * 3D Accelerometer: **HEALTHY**
  * 3D Magnetometer / Compass: **HEALTHY**
  * Barometer (Pressure): **HEALTHY**
  * GPS Module: **HEALTHY** (Active **3D Fix** with **23 satellites** in view, altitude 467.1 m)
* **Pre-Arm Status:** Reported expected bench notices:
  * `PreArm: RC not found` (Transmitter unpowered)
  * `PreArm: 3D Accel calibration needed`

---

## 2a. ESP32 ⇄ Flight Controller Link over CAN (Dec 2026)

**Working and bench-verified on 2026-12-23/24.** An ESP32 + SN65HVD230 CAN transceiver connects to
the FC's CAN port (DroneCAN, 250 kbit/s, no soldering on the FC). ArduPilot's serial-over-DroneCAN
tunnel carries MAVLink both ways, and the ESP32 bridges it to Wi-Fi (UDP 14552 for drone 1).

➡️ **Full details, wiring, parameters, firmware, tests and debug history: [ESP32_CAN_LINK.md](ESP32_CAN_LINK.md)**

➡️ **Real measured link + telemetry data for the software models (latency, jitter, loss, message rates):
[test_results/link_data_20261224/README.md](test_results/link_data_20261224/README.md)**

> ⚠️ **Do not load the older parameter files into the FC:**
> - `params/matek_h743_quad_20261006.param` has `CAN_P1_DRIVER = 0`, which **switches CAN off**.
> - `params/matek_h743_quad_20261023.param` has CAN on but `CAN_D1_UC_SER_EN = 0`, which **switches the
>   MAVLink tunnel off**.
>
> Use `params/matek_h743_quad_20261224_can.param`.

---

## 3. MicroSD Card & Blackbox Logging Setup

* **Socket Location:** On the **Matek H743-SLIM V3**, the push-push MicroSD slot is soldered to the **UNDERSIDE (bottom)** of the blue flight controller board, inside the ~3–4 mm gap between the flight controller and the 4-in-1 ESC board.
* **Why QGroundControl Reported "List directory failed":**
  * Parameter `LOG_DISARMED = 0` means ArduPilot will **only create `/APM/LOGS` and record logs after the drone is armed**.
  * If the card slot is empty or the drone has never been armed, no `/APM/LOGS` directory exists on the SD card.
* **To Enable Flight Logging:**
  1. Insert a **FAT32-formatted** MicroSD card (8 GB to 32 GB, Class 10/U1) into the underside socket with the **gold contacts facing UPWARDS** toward the blue board.
  2. Once armed in flight, ArduPilot automatically creates `/APM/LOGS` and saves `.bin` flight logs.

---

## 4. Directory Structure

```text
hardware/
├── README.md                          # This hardware documentation
├── LESSONS_LEARNED.md                 # Do / don't checklists and debug order (read first)
├── ESP32_CAN_LINK.md                  # ESP32 <-> FC CAN/DroneCAN link + Wi-Fi bridge (full guide)
├── Matek_H743_Parameter_Configuration_Summary.docx # Parameter summary (generated Oct 14; its CAN section is outdated: CAN_P1_DRIVER 0)
├── esp32/
│   ├── CAN_Link_Test/                 # Wiring + two-way CAN link test sketch (run first)
│   └── ESP32_DroneCAN_Node/           # DroneCAN node + MAVLink bridge (DIAG / USB / Wi-Fi)
├── reports/
│   └── PHYSICAL_ESP32_CAN_BENCH_PLAN_2026-10-29.md # Oct 29 plan (superseded by ESP32_CAN_LINK.md)
├── params/
│   ├── matek_h743_quad_20261006.param # Old backup (Oct 6): CAN OFF, do not load
│   ├── matek_h743_quad_20261023.param # Oct 23 export: CAN on, MAVLink tunnel OFF, do not load
│   └── matek_h743_quad_20261224_can.param # Current (Dec 24): CAN + MAVLink tunnel enabled, use this
├── scripts/
│   ├── read_drone_info.py             # Live MAVLink telemetry & diagnostic reader
│   ├── export_parameters.py           # Tool to download and dump parameters from FC
│   ├── launch_qgroundcontrol.sh       # Wayland/X11 launcher for QGroundControl v5.1.5
│   ├── fc_params.py                   # Find / back up / set / verify FC params, reboot FC
│   ├── fc_can_check.py                # Read-only: FC CAN bus stats (@SYS/can0_stats.txt)
│   ├── read_serial.py                 # Reset ESP32 and capture its serial log
│   ├── tunnel_read_test.py            # Read-only MAVLink test through ESP32 USB + CAN
│   ├── wifi_read_test.py              # Read-only MAVLink test through Wi-Fi + ESP32 + CAN
│   └── record_link_data.py            # Records latency / loss / telemetry data for the software models
└── test_results/
    ├── can_link_evidence_2026-12-23.txt # Key log lines proving the CAN / tunnel / Wi-Fi link
    └── link_data_20261224/            # Real latency, loss, telemetry (.tlog/CSV) + summary for swarm_core
```

---

## 5. Usage Instructions

### Reading Live Telemetry & Health Checks
Connect the flight controller via USB-C (creates `/dev/ttyACM0`) and run:
```bash
python3 hardware/scripts/read_drone_info.py
```

### Backing Up / Exporting Parameters
To pull the latest parameters from the flight controller into a `.param` file:
```bash
python3 hardware/scripts/export_parameters.py
```

### Launching QGroundControl GUI
```bash
bash hardware/scripts/launch_qgroundcontrol.sh
```

---

## 6. ESP32/CAN Bench Status (Oct 29, 2026)

> **Superseded on 2026-12-23/24.** The CAN path has now been tested with real traffic: two-way
> DroneCAN, MAVLink through the DroneCAN serial tunnel, and Wi-Fi bridging all work. See §2a and
> [ESP32_CAN_LINK.md](ESP32_CAN_LINK.md). The open electrical questions below were answered by
> replacing the MCP2551 (dead CRX output) with a 3.3 V SN65HVD230. The text below is kept as the
> Oct 29 record.

**PHYSICAL, passive USB evidence:** the team's ESP32 board enumerated on Ubuntu as a Silicon Labs
CP2102 USB-to-UART bridge (`10c4:ea60`) at `/dev/ttyUSB0`, with a stable `/dev/serial/by-id/...`
name. No process held the port. Linux exposed no SocketCAN interface or USB-to-CAN adapter.

The serial port was deliberately not opened because the airframe still had propellers installed and
the flight battery was connected. No CAN frame, ESP32 firmware behavior, Matek node discovery, or
command path was verified. CAN remains **configuration only**: the Oct 23 export records DroneCAN on
CAN port 1 at 250 kbit/s with autopilot node 10, but contains no traffic evidence.

The recommended first command path is connectorized **UART/MAVLink** if an approved no-solder UART
harness is available. CAN should be validated separately as an experimental DroneCAN link with a
defined ESP32 protocol. See
[`reports/PHYSICAL_ESP32_CAN_BENCH_PLAN_2026-10-29.md`](reports/PHYSICAL_ESP32_CAN_BENCH_PLAN_2026-10-29.md).

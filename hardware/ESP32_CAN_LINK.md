# ESP32 ⇄ Flight Controller link over CAN (DroneCAN), bridged to Wi-Fi

**Status: working, bench-verified on 2026-12-23/24.** MAVLink flows in both directions
between a laptop and the Matek H743-SLIM V3 (ArduCopter 4.6.2) through this path:

```text
Laptop / GCS  ⇄  Wi-Fi (UDP 14552)  ⇄  ESP32  ⇄  SN65HVD230  ⇄  CAN bus (DroneCAN, 250 kbit/s)  ⇄  Flight controller
                                       (node 100)                                                 (node 10)
```

The flight controller's ArduPilot firmware tunnels a MAVLink serial port over DroneCAN
(`uavcan.tunnel.Targetted`, ArduPilot 4.5+). The ESP32 is a DroneCAN node that unpacks the
tunnel and forwards the bytes to Wi-Fi (or to USB). **Nothing is soldered to the flight
controller.** Only its existing CAN connector is used.

> **Safety.** Every test here ran with the propellers off. The test scripts send only
> `PARAM_REQUEST_READ` (read one parameter). They never arm, change mode, send motor/RC
> commands or write parameters. The drone reported `armed False` in every test.

---

## 1. Parts

| Part | Notes |
|---|---|
| ESP32 dev board (classic ESP32-WROOM, CP210x USB) | Built-in TWAI (CAN) controller. **2.4 GHz Wi-Fi only.** |
| **SN65HVD230** CAN transceiver module | 3.3 V part with a 120 Ω terminator on the board. Its RX output is 3.3 V, so it connects straight to the ESP32 with no divider. |
| Matek H743-SLIM V3 CAN connector | Wires used: CANH, CANL. **Its 5 V wire is not connected.** |
| Jumper wires | Common ground between ESP32, transceiver and FC. |

> **Do not use a 5 V MCP2551 module.** The first module we tried (MCP2551) had a dead CRX
> (receive) output, and it also needs a resistor divider because its 5 V output is too high
> for the ESP32 (3.3 V max on every pin). The SN65HVD230 avoids both problems.

## 2. Wiring

| SN65HVD230 pin | Connects to |
|---|---|
| 3.3V | ESP32 **3V3** |
| GND | ESP32 **GND** (and FC GND, a common ground is required) |
| TX (CTX / D) | ESP32 **GPIO5** |
| RX (CRX / R) | ESP32 **GPIO18** (direct, no divider) |
| CANH | FC CAN connector **CANH** |
| CANL | FC CAN connector **CANL** |

Expected meter readings with everything powered and the bus idle: 3V3 ≈ 3.3 V, GPIO18 ≈ 3.2–3.3 V,
CANH ≈ CANL ≈ 2.0 V (to GND). Resistance between CANH and CANL with power off: about 60 Ω if the FC
also terminates the bus, or about 120 Ω if only the module does.

## 3. Flight controller parameters

All of these must be set. **Two reboots are needed:** `CAN_D1_UC_S1_*` only appear after
`CAN_D1_UC_SER_EN = 1` and a reboot.

| Parameter | Value | Default | Purpose |
|---|---|---|---|
| `CAN_P1_DRIVER` | **1** | 0 | Turn on CAN port 1 (uses driver 1) |
| `CAN_P1_BITRATE` | **250000** | 1000000 | Must match the ESP32 (`CAN_TIMING` in the sketch) |
| `CAN_D1_PROTOCOL` | **1** | 1 | Driver 1 speaks DroneCAN |
| `CAN_D1_UC_NODE` | 10 | 10 | FC's own DroneCAN node ID (left at default) |
| `CAN_D1_UC_SER_EN` | **1** | 0 | Enable serial-over-DroneCAN ports → **reboot** |
| `CAN_D1_UC_S1_NOD` | **100** | 0 | Node ID of the ESP32 (`MY_NODE_ID`) |
| `CAN_D1_UC_S1_IDX` | **0** | -1 | Tunnel port number (`TUNNEL_PORT`) |
| `CAN_D1_UC_S1_PRO` | **2** | -1 | MAVLink 2 on this port |
| `CAN_D1_UC_S1_BD` | **115200** | 57600 | Tunnel baud rate |

A full parameter dump with these values is in
`params/matek_h743_quad_20261224_can.param`.

> ⚠️ **Do not load the older parameter files.** `params/matek_h743_quad_20261006.param` has
> `CAN_P1_DRIVER = 0` (CAN off), and `params/matek_h743_quad_20261023.param` has CAN on but
> `CAN_D1_UC_SER_EN = 0` (MAVLink tunnel off). Loading either into the flight controller
> (Mission Planner / QGC "load from file") breaks this link. Settings were lost twice during
> testing. Use the 20261224 file.

Setting them from the command line (flight controller on USB, close Mission Planner/QGC first):

```bash
python hardware/scripts/fc_params.py COM11 backup before.param                 # always back up first
python hardware/scripts/fc_params.py COM11 set CAN_P1_DRIVER=1 CAN_P1_BITRATE=250000 CAN_D1_PROTOCOL=1 CAN_D1_UC_SER_EN=1
python hardware/scripts/fc_params.py COM11 reboot                              # wait ~15 s
python hardware/scripts/fc_params.py COM11 set CAN_D1_UC_S1_NOD=100 CAN_D1_UC_S1_IDX=0 CAN_D1_UC_S1_PRO=2 CAN_D1_UC_S1_BD=115200
python hardware/scripts/fc_params.py COM11 reboot
python hardware/scripts/fc_params.py COM11 find CAN_                           # verify
```

(`COM11` is the FC's "ArduPilot MAVLink" port on Windows; on Linux it is usually `/dev/ttyACM0`.)

## 4. ESP32 firmware

Two Arduino sketches are in `esp32/`. Each folder already contains a copy of
[libcanard](https://github.com/dronecan/libcanard) (MIT licence, see `LICENSE`), so no extra
libraries are needed. Board package: **esp32 by Espressif, 3.3.x**, board **"ESP32 Dev Module"**
(FQBN `esp32:esp32:esp32`).

### 4.1 `CAN_Link_Test`: wiring and link test

Run this first on any new drone. It prints, over USB serial at 115200:

1. **RX pin check.** GPIO18 must idle HIGH. It reports `OK`, `STUCK LOW` or `FLOATING`.
2. **Bit-rate scan.** Listen-only at 250k / 1000k / 500k / 125k, reporting frames and errors at
   each rate. This step never transmits.
3. **DroneCAN node 42.** It broadcasts NodeStatus and answers GetNodeInfo, then prints
   `ESP32 -> FC : OK` (our frames are ACKed and the FC asks for our node info) and
   `FC -> ESP32 : OK` (we decode the FC's NodeStatus). When both are OK it prints
   `*** TWO-WAY COMMUNICATION CONFIRMED ***`.

| What it prints | Meaning / action |
|---|---|
| `RX PIN: STUCK LOW` / `FLOATING` | RX wire, transceiver power or ground problem. Try another GPIO. |
| All rates `SILENT`, `nobody acknowledges` | FC CAN off (`CAN_P1_DRIVER = 0`), FC unpowered, or CANH/CANL not reaching the FC |
| All rates `ERRORS` | CANH/CANL swapped, or a bad connection |
| `MATCH` at a rate other than 250k | Set `CAN_P1_BITRATE` to 250000 (or change `CAN_TIMING`) |

### 4.2 `ESP32_DroneCAN_Node`: the bridge (the firmware to fly)

DroneCAN node **100**, tunnel port **0**, 250 kbit/s, TX GPIO5 / RX GPIO18. Settings at the top
of the sketch:

| Setting | Meaning |
|---|---|
| `OUTPUT_MODE 0` (DIAG) | No MAVLink output. Prints link stats once a second, including `LINK ESP->FC: OK  FC->ESP: OK` |
| `OUTPUT_MODE 1` (USB) | Raw MAVLink on the USB serial port at 115200, for QGC/Mission Planner/pymavlink |
| `OUTPUT_MODE 2` (WIFI) | Raw MAVLink over UDP. USB still prints the DIAG lines plus Wi-Fi status. |
| `DRONE_ID` | 1, 2, 3… → UDP port `14552 + 10*(DRONE_ID-1)`, same as the SITL port layout |
| `WIFI_SSID`, `WIFI_PASS` | Your 2.4 GHz network. **Never commit a real password.** Keep the placeholders in git. |

How Wi-Fi mode behaves:
- The ESP32 gets its IP address by **DHCP**, so it works on any router or phone hotspot with no
  fixed addresses.
- Until a ground station sends it a packet, it **broadcasts** MAVLink to the whole subnet on its
  UDP port. After that it sends only to the address that answered. Reset the ESP32 to
  rediscover the ground station.
- The network must be **2.4 GHz**. The ESP32 has no 5 GHz radio.

Build and upload with the Arduino IDE, or with arduino-cli:

```bash
arduino-cli compile --fqbn esp32:esp32:esp32 -u -p COM6 hardware/esp32/ESP32_DroneCAN_Node
```

## 5. Connecting a ground station / the swarm software

| Mode | Connection string |
|---|---|
| Wi-Fi, drone N | `udpin:0.0.0.0:<14552 + 10*(N-1)>` (drone 1 → `udpin:0.0.0.0:14552`) |
| USB | the ESP32's COM port at 115200 |

- **Listen on `0.0.0.0`, not `127.0.0.1`.** The SITL setup uses `127.0.0.1`, which only accepts
  packets from the laptop itself.
- The laptop must be on the same Wi-Fi network. Windows Firewall must allow Python/QGC on that
  network profile.
- **Request the data you need.** Over this link the FC sends only HEARTBEAT until a ground
  station requests streams (`REQUEST_DATA_STREAM` / `SET_MESSAGE_INTERVAL`). QGC and Mission
  Planner do this automatically. Custom code must do it.
- In QGC, add the link under Application Settings → Comm Links → UDP, port 14552.

Read-only test scripts (they send only `PARAM_REQUEST_READ`):

```bash
python hardware/scripts/wifi_read_test.py 1        # over Wi-Fi, drone 1
python hardware/scripts/tunnel_read_test.py COM6   # over USB (sketch in OUTPUT_MODE 1)
```

## 6. Verified results (2026-12-23/24)

Full key lines are in `test_results/can_link_evidence_2026-12-23.txt`.

```text
RX PIN: OK (idles HIGH, and toggles: bus traffic present)
250k  frames  7459 (extended  7459)  bus errors     0  -> MATCH
ESP32 -> FC : OK (frames ACKed, FC requested node 42 info)
FC -> ESP32 : OK
*** TWO-WAY COMMUNICATION CONFIRMED ***
LINK ESP->FC: OK  FC->ESP: OK   (frames ACKed 79, FC NodeStatus 25)
tunnel pkts 2, MAVLink in 21 B/s | heartbeats 1/s (sysid 1) | FC node 10

# USB mode, laptop -> ESP32 (USB) -> CAN -> FC
HEARTBEAT via CAN tunnel: sysid 1 type 2 autopilot 3 armed False
PARAM_REQUEST_READ CAN_D1_UC_NODE   -> PARAM_VALUE 10   (548 ms round trip)
PARAM_REQUEST_READ CAN_D1_UC_S1_NOD -> PARAM_VALUE 100  (502 ms round trip)

# Wi-Fi mode, ESP32 powered from a different laptop (no cable to the test laptop)
HEARTBEAT over Wi-Fi+CAN: sysid 1 type 2 autopilot 3 armed False
PARAM_REQUEST_READ CAN_D1_UC_NODE   -> PARAM_VALUE 10   (211 ms round trip)
PARAM_REQUEST_READ CAN_D1_UC_S1_NOD -> PARAM_VALUE 100  (86 ms round trip)
```

Wi-Fi signal on the bench: −66 to −73 dBm.

### Measured link and telemetry data for the software side

`test_results/link_data_20261224/` has 3 minutes of real data: every ping round trip, telemetry
CSV, a `.tlog`, and `summary.json`. Its README maps the results onto `swarm_core` parameters.
Headline numbers (Wi-Fi + ESP32 + CAN, bench):

| | Assumed in `swarm_core` | Measured |
|---|---|---|
| One-way latency mean | 20 ms | **25 ms** (median 18 ms) |
| Latency jitter (std) | 5 ms | **29 ms**, long tail: p95 RTT 114 ms, max 714 ms |
| Packet loss | 0 % | **0.56 %**, isolated single losses |
| Position telemetry at 10 Hz | n/a | 9.98 Hz achieved, largest gap 0.44 s (> `neighbor_timeout` 0.30 s) |
| Direct USB baseline | n/a | 5.9 ms one-way |

GPS noise could not be measured indoors. Re-run `scripts/record_link_data.py` outdoors.

## 7. What went wrong, and the fixes (debug history)

| Problem | Evidence | Fix |
|---|---|---|
| MCP2551 module: **dead CRX output** | Voltage on every module pin except CRX. On 15 Dec the FC CAN stats showed thousands of `tx_requests`, `tx_success 0`, `ECR 0x80` (TEC 128, nobody ACKs). | Replaced with an SN65HVD230 (3.3 V, no divider) |
| **FC CAN switched off** (`CAN_P1_DRIVER = 0`) and bit rate back at 1 Mbit/s | Bus completely silent at every rate with the FC powered | Set the parameters in §3 |
| **Tunnel settings reset** (`CAN_D1_UC_SER_EN = 0`, `S1_*` at defaults) | CAN link OK but `tunnel pkts 0`. ArduPilot sends a tunnel keepalive every 500 ms when the port is set up, so seeing none means it isn't. | Set the parameters in §3 (two reboots) |
| Likely cause of the resets | The 20261006 parameter file in this repo has `CAN_P1_DRIVER = 0` | Added the 20261224 file and the warning above |

Other notes:
- The laptop used for testing detects only one of the FC or ESP32 on USB at a time. Once the
  parameters are set, the FC needs only battery power, so keep the ESP32 on USB.
- On Windows, clone this repo with `git -c core.longpaths=true clone …` into a short path.
  Some file names are too long for Windows' default limit.
- On 15 Dec the FC once reported `Internal errors 0x800 … watchdog_rst` and `CrashDump data
  detected` (PreArm). Cause not found. **This must be investigated and cleared before any
  flight.**

## 8. Limitations and next steps

- **Latency:** about 0.1–0.5 s round trip. That's fine for telemetry and high-level commands
  (waypoints, modes), but not for fast manual control.
- **Bandwidth:** the tunnel runs at 115200 baud. Request only the MAVLink streams the software
  uses.
- **Range:** normal 2.4 GHz Wi-Fi range. Check RSSI with the ESP32 mounted, and keep its antenna
  away from carbon fibre and power wiring.
- **Power on the drone:** the ESP32 needs its own supply when it isn't on a laptop. A small USB
  power bank in its USB socket is simplest. Agree any permanent supply from the flight battery
  with the supervisor first.
- **Before flight:** clear the CrashDump PreArm, set a GCS failsafe for Wi-Fi loss, keep an RC
  transmitter as manual backup, and test every command with the props off first.
- **More drones:** for each one, a new ESP32 with `DRONE_ID` = 2, 3, …, an SN65HVD230, the
  parameters in §3, and a parameter backup.

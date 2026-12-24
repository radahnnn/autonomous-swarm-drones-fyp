/*
 * ESP32_DroneCAN_Node: DroneCAN node + MAVLink bridge
 * Prints 'LINK ESP->FC: OK/FAIL  FC->ESP: OK/FAIL' every second.
 *  (serial-over-DroneCAN, ArduPilot 4.5+)
 * For: autonomous-swarm-drones-fyp, no soldering on the FC, uses the FC's CAN port.
 *
 * Wiring (your current setup):
 *   FC CAN port: VCC(5V) -> transceiver VCC,  GND -> transceiver GND AND ESP32 GND,
 *                CANH -> transceiver CANH,     CANL -> transceiver CANL
 *   Transceiver CTX -> ESP32 GPIO5
 *   Transceiver CRX -> 1k -> ESP32 GPIO18 -> 2k -> GND     (5 V module, divider to 3.3 V)
 *
 * FC parameters (already set on drone 1, Dec 14 2026):
 *   CAN_P1_DRIVER=1, CAN_P1_BITRATE=250000, CAN_D1_PROTOCOL=1 (DroneCAN), CAN_D1_UC_SER_EN=1,
 *   CAN_D1_UC_S1_NOD=100, CAN_D1_UC_S1_IDX=0, CAN_D1_UC_S1_PRO=2 (MAVLink2), CAN_D1_UC_S1_BD=115200
 *
 * The FC sends its MAVLink stream inside uavcan.tunnel.Targetted messages addressed to node 100,
 * port 0, and accepts MAVLink back the same way. This sketch unpacks that stream and sends it to:
 *   OUTPUT_MODE 0  DIAG : no MAVLink output; prints CAN / tunnel / heartbeat stats on USB once a second
 *   OUTPUT_MODE 1  USB  : raw MAVLink on the USB port (COM port, 115200) -> QGC or pymavlink on the laptop
 *   OUTPUT_MODE 2  WIFI : raw MAVLink over UDP, same port layout as the repo (14552 + 10*(DRONE_ID-1))
 */

#include <Arduino.h>
#include "driver/twai.h"
#include "esp_mac.h"
#include "canard.h"

// ---------------- settings ----------------
#define OUTPUT_MODE   2          // 0 = DIAG, 1 = USB, 2 = WIFI
#define DRONE_ID      1
#define MY_NODE_ID    100        // must equal CAN_D1_UC_S1_NOD on the FC
#define TUNNEL_PORT   0          // must equal CAN_D1_UC_S1_IDX on the FC
#define CAN_TX_PIN    GPIO_NUM_5
#define CAN_RX_PIN    GPIO_NUM_18
// CAN_P1_BITRATE on the FC is 250000; change the macro below if you change that.
#define CAN_TIMING    TWAI_TIMING_CONFIG_250KBITS()

#if OUTPUT_MODE == 2
#include <WiFi.h>
#include <WiFiUdp.h>
// >>> Type your own network name and password here (2.4 GHz only: the ESP32 has no 5 GHz radio) <<<
const char* WIFI_SSID = "YOUR_WIFI_NAME";
const char* WIFI_PASS = "YOUR_WIFI_PASSWORD";
// The IP address comes from the network (DHCP). Until the laptop sends something, MAVLink is
// broadcast to the whole network on UDP_PORT; after that it goes only to the laptop that answered.
bool gcsKnown = false;
// Wi-Fi transmit power. Lower it if the ESP32 keeps resetting with "Brownout detector was triggered"
// (weak USB supply). Options: WIFI_POWER_19_5dBm (max), _15dBm, _11dBm, _8_5dBm, _5dBm (shorter range).
#define WIFI_TX_POWER WIFI_POWER_19_5dBm
const uint16_t UDP_PORT = 14552 + 10 * (DRONE_ID - 1);
WiFiUDP udp;
IPAddress replyIp;
uint16_t  replyPort;
#endif
// ------------------------------------------

// DroneCAN data types (ids and signatures from the official DSDL / pydronecan 1.0.27)
#define NODESTATUS_ID       341
#define NODESTATUS_SIG      0x0f0868d0c1a7c6f1ULL
#define GETNODEINFO_ID      1
#define GETNODEINFO_SIG     0xee468a8121c46a9eULL
#define TARGETTED_ID        3001
#define TARGETTED_SIG       0xb138e7ea72a2a2e9ULL
#define TUNNEL_MAVLINK2     1
#define TUNNEL_MAX_BYTES    120

static CanardInstance canard;
static uint8_t canardPool[16384];
static uint8_t tidNodeStatus = 0, tidTunnel = 0;
static uint8_t fcNodeId = 10;             // learned from the first tunnel packet (FC's CAN_D1_UC_NODE)
static uint32_t startMs;

// stats
static uint32_t stRxFrames = 0, stTxFrames = 0, stTxFail = 0;
static uint32_t stTunnelIn = 0, stBytesIn = 0, stBytesOut = 0, stHeartbeats = 0, stNodeInfoReq = 0;
static uint32_t totalTunnelIn = 0, totalHeartbeats = 0;
static uint8_t  lastHbSysid = 0;
static uint32_t linkTxOk = 0, linkFcStatus = 0;   // totals since boot

// ---------- tiny MAVLink framer, only used to count heartbeats ----------
static uint8_t  mvState = 0, mvHdr[10], mvHdrLen = 0, mvNeed = 0;
static uint16_t mvSkip = 0;
static void mavCount(uint8_t c) {
  if (mvSkip) { mvSkip--; return; }
  if (mvState == 0) {
    if (c == 0xFD) { mvState = 2; mvHdrLen = 0; mvNeed = 9; }
    else if (c == 0xFE) { mvState = 1; mvHdrLen = 0; mvNeed = 5; }
    return;
  }
  mvHdr[mvHdrLen++] = c;
  if (mvHdrLen < mvNeed) return;
  uint8_t len = mvHdr[0];
  uint32_t msgid; uint8_t sysid;
  if (mvState == 2) {                       // len incompat compat seq sys comp id0 id1 id2
    msgid = mvHdr[6] | (mvHdr[7] << 8) | ((uint32_t)mvHdr[8] << 16);
    sysid = mvHdr[4];
    mvSkip = len + 2 + ((mvHdr[1] & 1) ? 13 : 0);
  } else {                                  // len seq sys comp id
    msgid = mvHdr[4]; sysid = mvHdr[2];
    mvSkip = len + 2;
  }
  if (msgid == 0) { stHeartbeats++; totalHeartbeats++; lastHbSysid = sysid; }
  mvState = 0;
}

// ---------- link output ----------
static void linkWrite(const uint8_t* d, size_t n) {
  for (size_t i = 0; i < n; i++) mavCount(d[i]);
#if OUTPUT_MODE == 1
  Serial.write(d, n);
#elif OUTPUT_MODE == 2
  if (WiFi.status() != WL_CONNECTED) return;
  if (!gcsKnown) { replyIp = WiFi.broadcastIP(); replyPort = UDP_PORT; }
  udp.beginPacket(replyIp, replyPort);
  udp.write(d, n);
  udp.endPacket();
#endif
}

// ---------- DroneCAN TX helpers ----------
static void sendTunnel(const uint8_t* data, size_t n) {
  while (n > 0) {
    size_t chunk = n > TUNNEL_MAX_BYTES ? TUNNEL_MAX_BYTES : n;
    uint8_t buf[6 + TUNNEL_MAX_BYTES];
    memset(buf, 0, 6);
    uint8_t  proto = TUNNEL_MAVLINK2, target = fcNodeId, options = 0;
    int8_t   serialId = TUNNEL_PORT;
    uint32_t baud = 115200;
    canardEncodeScalar(buf, 0, 8, &proto);
    canardEncodeScalar(buf, 8, 7, &target);
    canardEncodeScalar(buf, 15, 5, &serialId);
    canardEncodeScalar(buf, 20, 4, &options);
    canardEncodeScalar(buf, 24, 24, &baud);
    memcpy(buf + 6, data, chunk);           // tail array optimisation: no length field
    canardBroadcast(&canard, TARGETTED_SIG, TARGETTED_ID, &tidTunnel,
                    CANARD_TRANSFER_PRIORITY_MEDIUM, buf, 6 + chunk);
    stBytesOut += chunk;
    data += chunk; n -= chunk;
  }
}

static void encodeNodeStatus(uint8_t* buf) {
  uint32_t uptime = (millis() - startMs) / 1000;
  uint8_t health = 0, mode = 0, sub = 0;   // OK, OPERATIONAL
  uint16_t vendor = 0;
  canardEncodeScalar(buf, 0, 32, &uptime);
  canardEncodeScalar(buf, 32, 2, &health);
  canardEncodeScalar(buf, 34, 3, &mode);
  canardEncodeScalar(buf, 37, 3, &sub);
  canardEncodeScalar(buf, 40, 16, &vendor);
}

static void sendNodeStatus() {
  uint8_t buf[7];
  encodeNodeStatus(buf);
  canardBroadcast(&canard, NODESTATUS_SIG, NODESTATUS_ID, &tidNodeStatus,
                  CANARD_TRANSFER_PRIORITY_LOW, buf, sizeof(buf));
}

static void respondNodeInfo(CanardRxTransfer* t) {
  static const char NAME[] = "org.swarmfyp.esp32_mavlink_bridge";
  uint8_t buf[7 + 15 + 19 + sizeof(NAME)];
  memset(buf, 0, sizeof(buf));
  encodeNodeStatus(buf);                    // bytes 0..6
  buf[7] = 1; buf[8] = 0;                   // software version 1.0, flags 0, commit 0, crc 0
  uint8_t* hw = buf + 7 + 15;               // hardware version
  hw[0] = 1; hw[1] = 0;
  uint8_t mac[6];
  esp_efuse_mac_get_default(mac);
  memcpy(hw + 2, mac, 6);                   // unique_id[16]: MAC + padding
  hw[2 + 16] = 0;                           // certificate_of_authenticity length 0
  memcpy(buf + 7 + 15 + 19, NAME, sizeof(NAME) - 1);   // name, tail array
  uint8_t tid = t->transfer_id;
  canardRequestOrRespond(&canard, t->source_node_id, GETNODEINFO_SIG, GETNODEINFO_ID, &tid,
                         t->priority, CanardResponse, buf, sizeof(buf) - 1);
}

// ---------- DroneCAN RX callbacks ----------
static bool shouldAccept(const CanardInstance*, uint64_t* sig, uint16_t id,
                         CanardTransferType type, uint8_t) {
  if (type == CanardTransferTypeBroadcast && id == TARGETTED_ID) { *sig = TARGETTED_SIG; return true; }
  if (type == CanardTransferTypeBroadcast && id == NODESTATUS_ID) { *sig = NODESTATUS_SIG; return true; }
  if (type == CanardTransferTypeRequest && id == GETNODEINFO_ID) { *sig = GETNODEINFO_SIG; return true; }
  return false;
}

static void onTransfer(CanardInstance* ins, CanardRxTransfer* t) {
  if (t->transfer_type == CanardTransferTypeBroadcast && t->data_type_id == NODESTATUS_ID) {
    linkFcStatus++;
    return;
  }
  if (t->transfer_type == CanardTransferTypeRequest && t->data_type_id == GETNODEINFO_ID) {
    stNodeInfoReq++;
    canardReleaseRxTransferPayload(ins, t);
    respondNodeInfo(t);
    return;
  }
  if (t->transfer_type == CanardTransferTypeBroadcast && t->data_type_id == TARGETTED_ID) {
    if (t->payload_len < 6) return;
    uint8_t target = 0; int8_t serialId = 0;
    canardDecodeScalar(t, 8, 7, false, &target);
    canardDecodeScalar(t, 15, 5, true, &serialId);
    if (target != MY_NODE_ID || serialId != TUNNEL_PORT) return;
    fcNodeId = t->source_node_id;
    stTunnelIn++; totalTunnelIn++;
    uint16_t n = t->payload_len - 6;
    uint8_t data[TUNNEL_MAX_BYTES];
    if (n > sizeof(data)) n = sizeof(data);
    for (uint16_t i = 0; i < n; i++) canardDecodeScalar(t, 48 + 8 * i, 8, false, &data[i]);
    stBytesIn += n;
    if (n) linkWrite(data, n);
  }
}

// ---------- CAN driver ----------
static bool canStart() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
  g.rx_queue_len = 64;
  g.tx_queue_len = 32;
  g.alerts_enabled = TWAI_ALERT_TX_SUCCESS;
  twai_timing_config_t tm = CAN_TIMING;
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g, &tm, &f) != ESP_OK) return false;
  return twai_start() == ESP_OK;
}

static void canPoll() {
  twai_message_t m;
  while (twai_receive(&m, 0) == ESP_OK) {
    if (!(m.flags & TWAI_MSG_FLAG_EXTD) || (m.flags & TWAI_MSG_FLAG_RTR)) continue;
    stRxFrames++;
    CanardCANFrame fr = {};
    fr.id = m.identifier | CANARD_CAN_FRAME_EFF;
    fr.data_len = m.data_length_code;
    memcpy(fr.data, m.data, fr.data_len);
    canardHandleRxFrame(&canard, &fr, micros());
  }
  for (const CanardCANFrame* fr; (fr = canardPeekTxQueue(&canard)) != NULL;) {
    twai_message_t out = {};
    out.flags = TWAI_MSG_FLAG_EXTD;
    out.identifier = fr->id & CANARD_CAN_EXT_ID_MASK;
    out.data_length_code = fr->data_len;
    memcpy(out.data, fr->data, fr->data_len);
    if (twai_transmit(&out, 0) != ESP_OK) { stTxFail++; break; }   // TX queue full, retry next loop
    stTxFrames++;
    canardPopTxQueue(&canard);
  }
}

static const char* canStateName(twai_state_t s) {
  switch (s) {
    case TWAI_STATE_STOPPED: return "STOPPED";
    case TWAI_STATE_RUNNING: return "RUNNING";
    case TWAI_STATE_BUS_OFF: return "BUS_OFF";
    case TWAI_STATE_RECOVERING: return "RECOVERING";
  }
  return "?";
}

static void readAlerts() {
  uint32_t a;
  while (twai_read_alerts(&a, 0) == ESP_OK && a) if (a & TWAI_ALERT_TX_SUCCESS) linkTxOk++;
}

static void canHealth(bool print) {
  twai_status_info_t s;
  if (twai_get_status_info(&s) != ESP_OK) return;
  if (s.state == TWAI_STATE_BUS_OFF) twai_initiate_recovery();
  else if (s.state == TWAI_STATE_STOPPED) twai_start();
  if (print) {
    Serial.printf("CAN %s  tx_err %lu rx_err %lu  bus_err %lu  arb_lost %lu  tx_failed %lu  rx_missed %lu\n",
                  canStateName(s.state), (unsigned long)s.tx_error_counter, (unsigned long)s.rx_error_counter,
                  (unsigned long)s.bus_error_count, (unsigned long)s.arb_lost_count,
                  (unsigned long)s.tx_failed_count, (unsigned long)s.rx_missed_count);
  }
}

// ---------- main ----------
void setup() {
  Serial.begin(115200);
  Serial.setRxBufferSize(2048);
  startMs = millis();
  delay(300);

  canardInit(&canard, canardPool, sizeof(canardPool), onTransfer, shouldAccept, NULL);
  canardSetLocalNodeID(&canard, MY_NODE_ID);
  bool ok = canStart();

#if OUTPUT_MODE != 1
  Serial.printf("\nDroneCAN MAVLink bridge: node %d, port %d, CAN %s on TX%d/RX%d\n",
                MY_NODE_ID, TUNNEL_PORT, ok ? "started" : "FAILED TO START", CAN_TX_PIN, CAN_RX_PIN);
#endif

#if OUTPUT_MODE == 2
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_TX_POWER);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  WiFi.setTxPower(WIFI_TX_POWER);
  replyPort = UDP_PORT;
  udp.begin(UDP_PORT);
#endif
}

void loop() {
  static uint32_t lastStatus = 0, lastStats = 0;
  uint32_t now = millis();

  canPoll();
  readAlerts();

  // laptop -> FC
#if OUTPUT_MODE == 1
  uint8_t in[TUNNEL_MAX_BYTES];
  size_t n = 0;
  while (Serial.available() && n < sizeof(in)) in[n++] = Serial.read();
  if (n) sendTunnel(in, n);
#elif OUTPUT_MODE == 2
  int sz = udp.parsePacket();
  if (sz > 0) {
    uint8_t in[512];
    int len = udp.read(in, sizeof(in));
    if (len > 0) {
      sendTunnel(in, len);
      replyIp = udp.remoteIP();
      replyPort = udp.remotePort();
      gcsKnown = true;
    }
  }
#endif

  if (now - lastStatus >= 1000) {
    lastStatus = now;
    sendNodeStatus();
    canardCleanupStaleTransfers(&canard, (uint64_t)micros());
  }

  if (now - lastStats >= 1000) {
    lastStats = now;
#if OUTPUT_MODE == 1
    canHealth(false);
#else
    canHealth(true);
    Serial.printf("LINK ESP->FC: %s  FC->ESP: %s   (frames ACKed %lu, FC NodeStatus %lu)\n",
                  linkTxOk ? "OK" : "FAIL", linkFcStatus ? "OK" : "FAIL",
                  (unsigned long)linkTxOk, (unsigned long)linkFcStatus);
    Serial.printf("frames rx %lu tx %lu (txq full %lu) | tunnel pkts %lu, MAVLink in %lu B/s out %lu B/s | "
                  "heartbeats %lu/s (total %lu, sysid %u) | FC node %u | nodeinfo req %lu\n",
                  (unsigned long)stRxFrames, (unsigned long)stTxFrames, (unsigned long)stTxFail,
                  (unsigned long)stTunnelIn, (unsigned long)stBytesIn, (unsigned long)stBytesOut,
                  (unsigned long)stHeartbeats, (unsigned long)totalHeartbeats, lastHbSysid,
                  fcNodeId, (unsigned long)stNodeInfoReq);
#if OUTPUT_MODE == 2
    Serial.printf("WiFi %s  SSID %s  ESP IP %s  RSSI %d dBm  UDP port %u  laptop %s\n",
                  WiFi.status() == WL_CONNECTED ? "connected" : "connecting", WIFI_SSID,
                  WiFi.localIP().toString().c_str(), WiFi.RSSI(), UDP_PORT,
                  gcsKnown ? (replyIp.toString() + ":" + String(replyPort)).c_str() : "not yet (broadcasting)");
#endif
#endif
    stRxFrames = stTxFrames = stTxFail = stTunnelIn = stBytesIn = stBytesOut = stHeartbeats = stNodeInfoReq = 0;
  }
}

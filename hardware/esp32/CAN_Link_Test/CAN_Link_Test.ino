/*
 * CAN_Link_Test: proves two-way CAN between this ESP32 and an ArduPilot FC (DroneCAN).
 * Wiring: SN65HVD230  3.3V->3V3, GND->GND(+FC GND), TX->GPIO5, RX->GPIO18, CANH/CANL->FC CAN.
 *
 * 1. RX pin check   : GPIO18 must idle HIGH (transceiver RX output, bus recessive).
 * 2. Bit-rate scan  : listen-only at 250k, 1000k, 500k, 125k; counts good frames and bus errors.
 *                     (listen-only never transmits, so it cannot disturb the FC)
 * 3. DroneCAN node 42 at the matched rate (250k if none matched):
 *      ESP32 -> FC : OK when our frames are ACKed (FC is the only other node), and the FC asks
 *                    node 42 for its node info (proof the FC decoded our NodeStatus).
 *      FC -> ESP32 : OK when we decode NodeStatus broadcasts from the FC.
 *    Prints "TWO-WAY COMMUNICATION CONFIRMED" when both are OK.
 * Sends nothing except DroneCAN NodeStatus/GetNodeInfo replies. No flight or motor messages.
 */
#include <Arduino.h>
#include "driver/twai.h"
#include "esp_mac.h"
#include "canard.h"

#define CAN_TX_PIN  GPIO_NUM_5
#define CAN_RX_PIN  GPIO_NUM_18
#define NODE_ID     42

#define NODESTATUS_ID   341
#define NODESTATUS_SIG  0x0f0868d0c1a7c6f1ULL
#define GETNODEINFO_ID  1
#define GETNODEINFO_SIG 0xee468a8121c46a9eULL

struct Rate { const char* name; twai_timing_config_t t; };
static Rate RATES[] = {
  {"250k",  TWAI_TIMING_CONFIG_250KBITS()},
  {"1000k", TWAI_TIMING_CONFIG_1MBITS()},
  {"500k",  TWAI_TIMING_CONFIG_500KBITS()},
  {"125k",  TWAI_TIMING_CONFIG_125KBITS()},
};

static CanardInstance canard;
static uint8_t canardPool[8192];
static uint8_t tidStatus = 0;
static uint32_t startMs;

// evidence counters
static uint32_t txOk = 0, txFail = 0, busErr = 0, arbLost = 0, busOff = 0;
static uint32_t fcStatusRx = 0, fcInfoReq = 0, rxFrames = 0;
static uint8_t  fcNode = 0, fcHealth = 0, fcMode = 0;
static uint32_t fcUptime = 0;

// ---------------- CAN driver helpers ----------------
static bool canInstall(const twai_timing_config_t& t, twai_mode_t mode) {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, mode);
  g.rx_queue_len = 64;
  g.tx_queue_len = 16;
  g.alerts_enabled = TWAI_ALERT_TX_SUCCESS | TWAI_ALERT_TX_FAILED | TWAI_ALERT_BUS_ERROR |
                     TWAI_ALERT_ARB_LOST | TWAI_ALERT_BUS_OFF;
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g, &t, &f) != ESP_OK) return false;
  return twai_start() == ESP_OK;
}

static void canRemove() {
  twai_stop();
  twai_driver_uninstall();
}

static void readAlerts() {
  uint32_t a;
  while (twai_read_alerts(&a, 0) == ESP_OK && a) {
    if (a & TWAI_ALERT_TX_SUCCESS) txOk++;
    if (a & TWAI_ALERT_TX_FAILED)  txFail++;
    if (a & TWAI_ALERT_BUS_ERROR)  busErr++;
    if (a & TWAI_ALERT_ARB_LOST)   arbLost++;
    if (a & TWAI_ALERT_BUS_OFF)  { busOff++; twai_initiate_recovery(); }
  }
  twai_status_info_t s;
  if (twai_get_status_info(&s) == ESP_OK && s.state == TWAI_STATE_STOPPED) twai_start();
}

// ---------------- step 1 ----------------
static bool rxPinCheck() {
  Serial.println("\n[1] RX PIN CHECK (GPIO18, transceiver RX idle level)");
  pinMode(CAN_TX_PIN, OUTPUT);
  digitalWrite(CAN_TX_PIN, HIGH);          // recessive: transceiver must not drive the bus
  uint32_t hiPd = 0, hiPu = 0, edges = 0, n = 0;
  pinMode(CAN_RX_PIN, INPUT_PULLDOWN); delay(5);
  int last = digitalRead(CAN_RX_PIN);
  uint32_t t0 = millis();
  while (millis() - t0 < 500) { int v = digitalRead(CAN_RX_PIN); hiPd += v; edges += (v != last); last = v; n++; }
  uint32_t pd = 100ULL * hiPd / n;
  pinMode(CAN_RX_PIN, INPUT_PULLUP); delay(5); n = 0;
  t0 = millis();
  while (millis() - t0 < 200) { hiPu += digitalRead(CAN_RX_PIN); n++; }
  uint32_t pu = 100ULL * hiPu / n;
  pinMode(CAN_RX_PIN, INPUT);
  pinMode(CAN_TX_PIN, INPUT);
  Serial.printf("    GPIO18 high %lu%% (pull-down), %lu%% (pull-up), edges %lu in 0.5 s\n",
                (unsigned long)pd, (unsigned long)pu, (unsigned long)edges);
  if (pd >= 50) {
    Serial.printf("    RX PIN: OK (idles HIGH%s)\n", edges ? ", and toggles: bus traffic present" : "");
    return true;
  }
  if (pu >= 50) Serial.println("    RX PIN: FLOATING - GPIO18 is not connected to the transceiver RX");
  else          Serial.println("    RX PIN: STUCK LOW - check SN RX wire, SN power, CANH/CANL short");
  return false;
}

// ---------------- step 2 ----------------
static int rateScan() {
  Serial.println("\n[2] BIT-RATE SCAN (listen-only, 3 s each)");
  int match = -1;
  for (int i = 0; i < (int)(sizeof(RATES) / sizeof(RATES[0])); i++) {
    if (!canInstall(RATES[i].t, TWAI_MODE_LISTEN_ONLY)) { Serial.printf("    %-5s driver error\n", RATES[i].name); continue; }
    busErr = 0;
    uint32_t frames = 0, dronecan = 0, t0 = millis();
    while (millis() - t0 < 3000) {
      twai_message_t m;
      while (twai_receive(&m, 0) == ESP_OK) {
        frames++;
        if (m.flags & TWAI_MSG_FLAG_EXTD) dronecan++;
      }
      readAlerts();
      delay(1);
    }
    twai_status_info_t s; twai_get_status_info(&s);
    canRemove();
    const char* verdict = frames > 0 && busErr <= frames / 10 ? "MATCH"
                        : frames > 0 ? "frames + errors"
                        : busErr > 0 ? "ERRORS (wrong rate or wiring)" : "SILENT (no traffic)";
    Serial.printf("    %-5s frames %5lu (extended %5lu)  bus errors %5lu  rx_err %lu  -> %s\n", RATES[i].name,
                  (unsigned long)frames, (unsigned long)dronecan, (unsigned long)busErr,
                  (unsigned long)s.rx_error_counter, verdict);
    if (match < 0 && frames > 0 && busErr <= frames / 10) match = i;
  }
  if (match >= 0) Serial.printf("    RESULT: FC traffic decoded at %s\n", RATES[match].name);
  else Serial.println("    RESULT: no rate decoded traffic (FC CAN off, wiring, or CANH/CANL swapped)");
  return match;
}

// ---------------- step 3: DroneCAN node ----------------
static void encodeNodeStatus(uint8_t* buf) {
  uint32_t up = (millis() - startMs) / 1000;
  uint8_t health = 0, mode = 0, sub = 0; uint16_t vendor = 0;
  canardEncodeScalar(buf, 0, 32, &up);
  canardEncodeScalar(buf, 32, 2, &health);
  canardEncodeScalar(buf, 34, 3, &mode);
  canardEncodeScalar(buf, 37, 3, &sub);
  canardEncodeScalar(buf, 40, 16, &vendor);
}

static void respondNodeInfo(CanardRxTransfer* t) {
  static const char NAME[] = "org.swarmfyp.can_link_test";
  uint8_t buf[7 + 15 + 19 + sizeof(NAME)];
  memset(buf, 0, sizeof(buf));
  encodeNodeStatus(buf);
  buf[7] = 1;
  uint8_t* hw = buf + 7 + 15;
  hw[0] = 1;
  uint8_t mac[6]; esp_efuse_mac_get_default(mac);
  memcpy(hw + 2, mac, 6);
  memcpy(buf + 7 + 15 + 19, NAME, sizeof(NAME) - 1);
  uint8_t tid = t->transfer_id;
  canardRequestOrRespond(&canard, t->source_node_id, GETNODEINFO_SIG, GETNODEINFO_ID, &tid,
                         t->priority, CanardResponse, buf, sizeof(buf) - 1);
}

static bool shouldAccept(const CanardInstance*, uint64_t* sig, uint16_t id, CanardTransferType type, uint8_t) {
  if (type == CanardTransferTypeBroadcast && id == NODESTATUS_ID) { *sig = NODESTATUS_SIG; return true; }
  if (type == CanardTransferTypeRequest && id == GETNODEINFO_ID) { *sig = GETNODEINFO_SIG; return true; }
  return false;
}

static void onTransfer(CanardInstance* ins, CanardRxTransfer* t) {
  if (t->transfer_type == CanardTransferTypeBroadcast && t->data_type_id == NODESTATUS_ID) {
    fcStatusRx++;
    fcNode = t->source_node_id;
    canardDecodeScalar(t, 0, 32, false, &fcUptime);
    canardDecodeScalar(t, 32, 2, false, &fcHealth);
    canardDecodeScalar(t, 34, 3, false, &fcMode);
  } else if (t->transfer_type == CanardTransferTypeRequest && t->data_type_id == GETNODEINFO_ID) {
    fcInfoReq++;
    canardReleaseRxTransferPayload(ins, t);
    respondNodeInfo(t);
  }
}

static void nodePoll() {
  twai_message_t m;
  while (twai_receive(&m, 0) == ESP_OK) {
    if (!(m.flags & TWAI_MSG_FLAG_EXTD) || (m.flags & TWAI_MSG_FLAG_RTR)) continue;
    rxFrames++;
    CanardCANFrame fr = {};
    fr.id = m.identifier | CANARD_CAN_FRAME_EFF;
    fr.data_len = m.data_length_code;
    memcpy(fr.data, m.data, fr.data_len);
    canardHandleRxFrame(&canard, &fr, micros());
  }
  for (const CanardCANFrame* fr; (fr = canardPeekTxQueue(&canard)) != NULL;) {
    twai_message_t o = {};
    o.flags = TWAI_MSG_FLAG_EXTD;
    o.identifier = fr->id & CANARD_CAN_EXT_ID_MASK;
    o.data_length_code = fr->data_len;
    memcpy(o.data, fr->data, fr->data_len);
    if (twai_transmit(&o, 0) != ESP_OK) break;
    canardPopTxQueue(&canard);
  }
  readAlerts();
}

static int matchedRate = -1;
static bool confirmed = false;

void setup() {
  Serial.begin(115200);
  delay(1500);
  startMs = millis();
  Serial.println("\n================ CAN_Link_Test (ESP32 <-> ArduPilot DroneCAN) ================");
  Serial.printf("TX GPIO%d  RX GPIO%d  node %d\n", CAN_TX_PIN, CAN_RX_PIN, NODE_ID);

  if (!rxPinCheck()) {
    Serial.println("\nSTOPPED: fix the RX pin wiring first (test repeats every 5 s).");
    while (!rxPinCheck()) delay(5000);
  }
  matchedRate = rateScan();
  int use = matchedRate >= 0 ? matchedRate : 0;

  Serial.printf("\n[3] DRONECAN NODE %d at %s (normal mode)\n", NODE_ID, RATES[use].name);
  canardInit(&canard, canardPool, sizeof(canardPool), onTransfer, shouldAccept, NULL);
  canardSetLocalNodeID(&canard, NODE_ID);
  if (!canInstall(RATES[use].t, TWAI_MODE_NORMAL)) Serial.println("    driver error");
  txOk = txFail = busErr = arbLost = busOff = 0;
}

void loop() {
  static uint32_t lastStatus = 0, lastReport = 0, reports = 0;
  uint32_t now = millis();
  nodePoll();
  if (now - lastStatus >= 1000) {
    lastStatus = now;
    uint8_t buf[7];
    encodeNodeStatus(buf);
    canardBroadcast(&canard, NODESTATUS_SIG, NODESTATUS_ID, &tidStatus, CANARD_TRANSFER_PRIORITY_LOW, buf, 7);
    canardCleanupStaleTransfers(&canard, (uint64_t)micros());
  }
  if (now - lastReport >= 2000) {
    lastReport = now;
    reports++;
    twai_status_info_t s; twai_get_status_info(&s);
    bool espToFc = txOk > 0;               // ACK from the FC (only other node on the bus)
    bool fcToEsp = fcStatusRx > 0;         // decoded FC NodeStatus
    Serial.printf("    t=%2lus  tx ACKed %lu  tx failed %lu  bus err %lu  arb lost %lu  bus-off %lu | "
                  "rx frames %lu  FC NodeStatus %lu (node %u, health %u, mode %u, up %lus)  FC asked our info %lu\n",
                  (unsigned long)(now - startMs) / 1000, (unsigned long)txOk, (unsigned long)txFail,
                  (unsigned long)busErr, (unsigned long)arbLost, (unsigned long)busOff,
                  (unsigned long)rxFrames, (unsigned long)fcStatusRx, fcNode, fcHealth, fcMode,
                  (unsigned long)fcUptime, (unsigned long)fcInfoReq);
    Serial.printf("    ESP32 -> FC : %s%s\n", espToFc ? "OK" : "FAIL",
                  espToFc ? (fcInfoReq ? " (frames ACKed, FC requested node 42 info)" : " (frames ACKed by FC)")
                          : (s.tx_error_counter >= 128 ? " (nobody acknowledges)" : ""));
    Serial.printf("    FC -> ESP32 : %s\n", fcToEsp ? "OK" : (rxFrames ? "FAIL (frames seen, none decoded)" : "FAIL (bus silent)"));
    if (espToFc && fcToEsp && !confirmed) {
      confirmed = true;
      Serial.println("\n    *** TWO-WAY COMMUNICATION CONFIRMED ***\n");
    }
  }
}

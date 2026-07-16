
#include <esp_now.h>
#include <WiFi.h>
#include "esp_wifi.h"
#include "esp_mac.h"

/* =========================================================
   ⚠️ SET THIS PER BOARD — THE ONLY LINE THAT DIFFERS
   1 = LMU1   |   2 = LMU2
   ========================================================= */
#define LMU_ID  1

// Fire button handling
bool lastButtonState = HIGH;
unsigned long lastDebounceTime = 0;
const unsigned long debounceDelay = 200;
// FIRE BUTTON TIMING
// ====================================================
#define FIRE_HOLD_TIME  2000   // 2 seconds hold to fire
unsigned long firePressStart = 0;
bool fireHandled = false;
unsigned long lastStatusTime = 0;
const unsigned long statusInterval = 3000;  // 3 seconds
unsigned long lastBlinkTime = 0;
bool blinkState = false;
const unsigned long blinkInterval = 500;    // blink every 500ms when connected

const float DIVIDER_RATIO     = 4.2;   // R1=R2=100k -> Vbatt = Vpin * 2
const float CAL_FACTOR        = 1.00;  // fine-tune vs a multimeter reading
const float BAT_FULL_VOLTAGE  = 4.2;   // 100%
const float BAT_EMPTY_VOLTAGE = 3.0;   // 0% (cutoff)



// FIRE AUTO-OFF
const unsigned long FIRE_AUTO_OFF = 1000000;  // 10 seconds
unsigned long fireOnTime = 0;
bool outputsActive = false;
/* =========================================================
   📡 ESP-NOW TRANSPORT (replaces the BLE UART service)
   =========================================================
   Frame format: "<TAG>|<MSGID>|<PAYLOAD>"
     e.g. soldier → us : "LM1|42|FIRE+SEQ+OPS"
          us → soldier : "LM1|0|ACK"
   We ignore any frame not carrying OUR tag, so LMU1 and LMU2
   can share one broadcast channel without pairing MACs.
   (BLE MAC ≠ WiFi MAC, so the old BLE addresses are useless here.)
   ========================================================= */
#if LMU_ID == 1
  #define MY_TAG "LM1"
#else
  #define MY_TAG "LM2"
#endif

#define ESPNOW_WIFI_CHANNEL 1       // MUST match the soldier unit
#define LINK_TIMEOUT_MS     8000    // soldier heartbeats every 2s

uint8_t broadcastMac[6] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};

unsigned long lastRxTime = 0;       // last valid frame from the soldier
volatile int  lastRssi   = 0;       // 📶 range diagnostics

// ACK is queued by the RX callback and sent from loop() — never call
// esp_now_send() inside the RX callback (runs in the WiFi stack context).
volatile bool ackPending = false;

/* ---------------------------------------------------------
   🔍 LINK DIAGNOSTICS — set to 0 once the link is proven.
   Distinguishes the three failure modes:
     sniffer=0            → radio deaf (channel / LR mismatch)
     sniffer>0, espnow=0  → hearing RF but no ESP-NOW from soldier
     espnow>0, ours=0     → frames arriving but tag/parse rejects them
   --------------------------------------------------------- */
#define ESPNOW_DEBUG 1

volatile uint32_t dbgSnifferPkts = 0;   // ANY 802.11 packet seen
volatile uint32_t dbgEspnowPkts  = 0;   // ESP-NOW frames delivered to us
volatile uint32_t dbgOursPkts    = 0;   // frames that passed the tag filter
volatile bool     dbgRawPending  = false;
char              dbgRawFrame[64] = {0};

/* =========================================================
   PINS
   ========================================================= */
#define ACK_LED_PIN       23
#define SAFETY_PIN        33      // HIGH = SAFETY ON
#define FIRE_BUTTON_PIN   32     // Reserved

// OPS LEDs
#define FIRE1_PIN 21
#define FIRE2_PIN 19
#define FIRE3_PIN 18

// TEST LEDs
#define SMOKE1_PIN 14
#define SMOKE2_PIN 12
#define SMOKE3_PIN 13

// BATTERY ADC + LEDs
// ⚠️ MUST stay on ADC1 (GPIO 32-39). WiFi owns ADC2, so analogRead on any
//    ADC2 pin returns garbage/blocks once ESP-NOW is up. GPIO34 = ADC1_CH6 ✅
#define BATTERY_ADC_PIN 34   // ADC1 pin (required for WiFi/ESP-NOW)
#define BAT_GREEN_PIN   26
#define BAT_YELLOW_PIN  25
#define BAT_RED_PIN     27

/* =========================================================
   GLOBALS
   ========================================================= */
bool deviceConnected = false;   // now means: soldier heard from recently
bool ackSentOnce = false;       // ACK only once per link session
int seqCount = 0;

// Current fire mode — updated by ESP-NOW, used by physical button
bool modeIsSEQ = true;   // true = SEQ, false = CONC
bool modeIsOPS = true;   // true = OPS, false = TEST

/* =========================================================
   📡 ESP-NOW SEND + DUPLICATE FILTER
   =========================================================
   ESP-NOW is connectionless — there is no onConnect/onDisconnect.
   "deviceConnected" is now derived from lastRxTime in loop().
   ========================================================= */
void espnowReply(const String& payload) {
  String frame = String(MY_TAG) + "|0|" + payload;   // id 0 = reply, not deduped
  esp_now_send(broadcastMac, (const uint8_t*)frame.c_str(), frame.length());
}

/* ---------------------------------------------------------
   🔒 DUPLICATE FRAME FILTER  — SAFETY CRITICAL
   The soldier sends FIRE 3× (~20ms apart) because broadcast
   ESP-NOW has no link-layer retry. All 3 copies share one
   MSGID. Without this filter each copy would be a fresh FIRE,
   and in SEQ mode seqCount++ would empty ALL THREE tubes on a
   single trigger press.
   Ring of recent ids (not just the last one) so a delayed
   duplicate arriving after a heartbeat still gets caught.
   Compare by inequality, not <, so a soldier reboot (ids
   restarting at 1) is not mistaken for a flood of duplicates.
   --------------------------------------------------------- */
#define MSGID_HISTORY 8
uint32_t recentMsgIds[MSGID_HISTORY] = {0};
uint8_t  recentMsgIdx = 0;

bool isDuplicateMsgId(uint32_t id) {
  for (uint8_t i = 0; i < MSGID_HISTORY; i++) {
    if (recentMsgIds[i] == id) return true;
  }
  recentMsgIds[recentMsgIdx] = id;
  recentMsgIdx = (recentMsgIdx + 1) % MSGID_HISTORY;
  return false;
}

/* 📶 Sniffer — RSSI of every incoming packet (range diagnostics) */
void snifferCB(void* buf, wifi_promiscuous_pkt_type_t type) {
  wifi_promiscuous_pkt_t* p = (wifi_promiscuous_pkt_t*)buf;
  lastRssi = p->rx_ctrl.rssi;
  dbgSnifferPkts++;
}

/* =========================================================
   RESET OUTPUTS
   ========================================================= */
void resetAllOutputs() {
  seqCount = 0;
  outputsActive = false;          // <-- add this

  digitalWrite(FIRE1_PIN, LOW);
  digitalWrite(FIRE2_PIN, LOW);
  digitalWrite(FIRE3_PIN, LOW);

  digitalWrite(SMOKE1_PIN, LOW);
  digitalWrite(SMOKE2_PIN, LOW);
  digitalWrite(SMOKE3_PIN, LOW);

  Serial.println("🔄 OUTPUTS RESET");
}

/* =========================================================
   BATTERY STATUS
   ========================================================= */
void updateBatteryStatus() {
  // Average several calibrated samples to cut noise
  long mvSum = 0;
  for (int i = 0; i < 16; i++) {
    mvSum += analogReadMilliVolts(BATTERY_ADC_PIN);
    delay(2);
  }
  float vPin     = (mvSum / 16.0) / 1000.0;            // volts at pin
  float vBattery = vPin * DIVIDER_RATIO * CAL_FACTOR;  // real battery voltage

  // Map usable range to 0–100%, then clamp
  int percent = (int)(((vBattery - BAT_EMPTY_VOLTAGE) /
                       (BAT_FULL_VOLTAGE - BAT_EMPTY_VOLTAGE)) * 100.0);
  if (percent > 100) percent = 100;
  if (percent < 0)   percent = 0;

  // Reset LEDs
  digitalWrite(BAT_GREEN_PIN,  LOW);
  digitalWrite(BAT_YELLOW_PIN, LOW);
  digitalWrite(BAT_RED_PIN,    LOW);

  Serial.printf("🔋 Pin=%.3fV | Batt=%.2fV | %d%%\n", vPin, vBattery, percent);

  if (percent > 60) {
    digitalWrite(BAT_GREEN_PIN, HIGH);
    Serial.println("🟢 BATTERY STATUS: GOOD (>60%)");
  } else if (percent >= 30) {

    digitalWrite(BAT_GREEN_PIN, HIGH);
    digitalWrite(BAT_RED_PIN, HIGH);

    Serial.println("🟡 BATTERY STATUS: MEDIUM (30-60%)");
  } else {
    digitalWrite(BAT_RED_PIN, HIGH);
    Serial.println("🔴 BATTERY STATUS: LOW (<30%)");
  }
}
/* =========================================================
   COMMAND EXECUTION  (called from loop(), NOT from the radio
   callback — digitalWrite + Serial must not run in the WiFi
   stack context)
   ========================================================= */
void executeCommand(const String& rxIn) {

  String rx = rxIn;
  rx.trim();

  if (rx == "RESET") {
    resetAllOutputs();
    return;
  }

  // ===============================
  // 📡 MODE SYNC — controller sends "MODE+CONC+OPS" in heartbeat
  // ===============================
  if (rx.startsWith("MODE+")) {
    bool isSEQ  = rx.indexOf("+SEQ")  > 0;
    bool isCONC = rx.indexOf("+CONC") > 0;
    bool isOPS  = rx.indexOf("+OPS")  > 0;
    bool isTEST = rx.indexOf("+TEST") > 0;

    if (isSEQ)  modeIsSEQ = true;
    if (isCONC) modeIsSEQ = false;
    if (isOPS)  modeIsOPS = true;
    if (isTEST) modeIsOPS = false;

    Serial.printf("📡 MODE SYNC | %s + %s\n",
                  modeIsSEQ ? "SEQ" : "CONC", modeIsOPS ? "OPS" : "TEST");
    return;
  }

  if (!rx.startsWith("FIRE+")) return;

  if (digitalRead(SAFETY_PIN) == LOW) {
    Serial.println("🛑 SAFETY ON → FIRE BLOCKED");
    return;
  }

  bool isSEQ  = rx.indexOf("+SEQ")  > 0;
  bool isCONC = rx.indexOf("+CONC") > 0;
  bool isOPS  = rx.indexOf("+OPS")  > 0;
  bool isTEST = rx.indexOf("+TEST") > 0;

  // Store mode so physical button fires in same mode
  if (isSEQ)  modeIsSEQ = true;
  if (isCONC) modeIsSEQ = false;
  if (isOPS)  modeIsOPS = true;
  if (isTEST) modeIsOPS = false;

  Serial.printf("🔥 FIRE COMMAND ACCEPTED | MODE: %s | OP: %s\n",
                modeIsSEQ ? "SEQ" : "CONC", modeIsOPS ? "OPS" : "TEST");

  if (isSEQ) {
    seqCount++;
    if (seqCount > 3) seqCount = 3;

    if (isOPS) {
      if (seqCount >= 1) { digitalWrite(FIRE1_PIN, HIGH); digitalWrite(SMOKE1_PIN, HIGH); }
      if (seqCount >= 2) { digitalWrite(FIRE2_PIN, HIGH); digitalWrite(SMOKE2_PIN, HIGH); }
      if (seqCount >= 3) { digitalWrite(FIRE3_PIN, HIGH); digitalWrite(SMOKE3_PIN, HIGH); }
    }
    else if (isTEST) {
      if (seqCount == 1) digitalWrite(SMOKE1_PIN, HIGH);
      if (seqCount == 2) digitalWrite(SMOKE2_PIN, HIGH);
      if (seqCount == 3) digitalWrite(SMOKE3_PIN, HIGH);
    }
  }

  if (isCONC) {
    if (isOPS) {
      digitalWrite(FIRE1_PIN, HIGH);
      digitalWrite(FIRE2_PIN, HIGH);
      digitalWrite(FIRE3_PIN, HIGH);
      digitalWrite(SMOKE1_PIN, HIGH);
      digitalWrite(SMOKE2_PIN, HIGH);
      digitalWrite(SMOKE3_PIN, HIGH);
    }
    else if (isTEST) {
      digitalWrite(SMOKE1_PIN, HIGH);
      digitalWrite(SMOKE2_PIN, HIGH);
      digitalWrite(SMOKE3_PIN, HIGH);
    }
  }

  Serial.println("✅ FIRE EXECUTED\n");
  fireOnTime = millis();
  outputsActive = true;
}

/* =========================================================
   📡 ESP-NOW RX CALLBACK
   Keep FAST: parse, filter, queue. No GPIO, no Serial spam.
   ========================================================= */
#define CMD_QUEUE_LEN  8
#define CMD_MAX_LEN    64
QueueHandle_t cmdQueue = NULL;

void onEspNowRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {

  if (len <= 0 || len > 250) return;

  dbgEspnowPkts++;

  String msg = "";
  for (int i = 0; i < len; i++) msg += (char)data[i];

#if ESPNOW_DEBUG
  // Stash the raw frame for loop() to print — never Serial from this callback
  if (!dbgRawPending) {
    strncpy(dbgRawFrame, msg.c_str(), sizeof(dbgRawFrame) - 1);
    dbgRawFrame[sizeof(dbgRawFrame) - 1] = '\0';
    dbgRawPending = true;
  }
#endif

  // ---- Parse "<TAG>|<MSGID>|<PAYLOAD>" ----
  int bar1 = msg.indexOf('|');
  if (bar1 <= 0) return;
  int bar2 = msg.indexOf('|', bar1 + 1);
  if (bar2 <= bar1) return;

  String tag = msg.substring(0, bar1);
  if (tag != MY_TAG) return;                    // 🔒 not addressed to us

  dbgOursPkts++;

  uint32_t msgId  = (uint32_t)msg.substring(bar1 + 1, bar2).toInt();
  String payload  = msg.substring(bar2 + 1);
  if (payload.length() == 0 || payload.length() >= CMD_MAX_LEN) return;

  // Our own replies carry id 0 — never treat them as inbound commands.
  if (msgId == 0) return;

  // Link is alive + the soldier expects an ACK for every frame
  lastRxTime = millis();
  ackPending = true;

  // 🔒 Drop repeats of a command we already ran (see isDuplicateMsgId)
  if (isDuplicateMsgId(msgId)) return;

  char buf[CMD_MAX_LEN];
  strncpy(buf, payload.c_str(), CMD_MAX_LEN - 1);
  buf[CMD_MAX_LEN - 1] = '\0';
  if (cmdQueue) xQueueSend(cmdQueue, buf, 0);   // 0 = never block the WiFi task
}

/* =========================================================
   SETUP
   ========================================================= */
void setup() {
  // Force ALL fire/smoke LOW FIRST — before anything else
  pinMode(FIRE1_PIN, OUTPUT); digitalWrite(FIRE1_PIN, LOW);
  pinMode(FIRE2_PIN, OUTPUT); digitalWrite(FIRE2_PIN, LOW);
  pinMode(FIRE3_PIN, OUTPUT); digitalWrite(FIRE3_PIN, LOW);
  pinMode(SMOKE1_PIN, OUTPUT); digitalWrite(SMOKE1_PIN, LOW);
  pinMode(SMOKE2_PIN, OUTPUT); digitalWrite(SMOKE2_PIN, LOW);
  pinMode(SMOKE3_PIN, OUTPUT); digitalWrite(SMOKE3_PIN, LOW);

  Serial.begin(115200);
  Serial.printf("📡 LMU ESP-NOW PEER (NO AES) — this board = %s\n", MY_TAG);
  pinMode(FIRE_BUTTON_PIN, INPUT_PULLUP);

  pinMode(BAT_GREEN_PIN, OUTPUT);
  pinMode(BAT_YELLOW_PIN, OUTPUT);
  pinMode(BAT_RED_PIN, OUTPUT);
  pinMode(BATTERY_ADC_PIN, INPUT);

  pinMode(ACK_LED_PIN, OUTPUT);
  pinMode(SAFETY_PIN, INPUT_PULLUP);

  analogSetPinAttenuation(BATTERY_ADC_PIN, ADC_11db);

  resetAllOutputs();

  // 🔋 Battery status check at startup

  /* =========================================================
     📡 ESP-NOW BRING-UP (replaces the BLE server + advertising)
     ========================================================= */
  cmdQueue = xQueueCreate(CMD_QUEUE_LEN, CMD_MAX_LEN);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();          // never associate to an AP — ESP-NOW only
  delay(100);

  uint8_t myMac[6];
  esp_read_mac(myMac, ESP_MAC_WIFI_STA);
  Serial.printf("📍 MY WIFI MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
                myMac[0],myMac[1],myMac[2],myMac[3],myMac[4],myMac[5]);

  // 📶 MAX TX POWER — 84 = 21 dBm (units of 0.25 dBm), clamped to the
  //    radio's ceiling. Note this is a BIG upgrade on the old BLE link,
  //    which was capped at +9 dBm on this classic ESP32.
  esp_wifi_set_max_tx_power(84);
  int8_t txp = 0;
  esp_wifi_get_max_tx_power(&txp);
  Serial.printf("📶 WiFi TX PWR: %.2f dBm\n", txp * 0.25f);

  // 📶 RSSI sniffing — enable BEFORE set_channel: promiscuous mode is what
  //    makes the channel setting stick on an unassociated STA.
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_promiscuous_rx_cb(&snifferCB);

  // 📡 LONG-RANGE PHY — the soldier unit sets this too. BOTH ends must
  //    match or they will not hear each other AT ALL (not just weakly).
  esp_err_t lrRes = esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_LR);
  Serial.printf("📡 LR PHY set: %s\n", lrRes == ESP_OK ? "OK" : "FAILED");

  // Channel must match the soldier unit
  esp_err_t chRes = esp_wifi_set_channel(ESPNOW_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);

  // ✅ Report the channel the radio is ACTUALLY on — a silent mismatch here
  //    is the #1 cause of "both boards look fine but never hear each other".
  uint8_t primaryCh = 0;
  wifi_second_chan_t secondCh;
  esp_wifi_get_channel(&primaryCh, &secondCh);
  Serial.printf("📻 CHANNEL: requested=%d actual=%d (set:%s)\n",
                ESPNOW_WIFI_CHANNEL, primaryCh, chRes == ESP_OK ? "OK" : "FAILED");

  if (esp_now_init() != ESP_OK) {
    Serial.println("❌ ESP-NOW INIT FAILED");
  } else {
    esp_now_register_recv_cb(onEspNowRecv);

    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, broadcastMac, 6);
    peer.channel = 0;
    peer.encrypt = false;
    peer.ifidx   = WIFI_IF_STA;
    esp_now_add_peer(&peer);

    // Add controller MAC as peer (unicast)
    uint8_t controllerMac[6] = {0x68, 0xEE, 0x8F, 0x45, 0x2C, 0x94};
    memcpy(peer.peer_addr, controllerMac, 6);
    esp_now_add_peer(&peer);

    Serial.printf("✅ ESP-NOW READY — listening for \"%s|\" frames\n", MY_TAG);
  }

    updateBatteryStatus();

}
void handleFireButton() {

  int fireState = digitalRead(FIRE_BUTTON_PIN);

  if (fireState == LOW) {

    if (firePressStart == 0) {
      firePressStart = millis();
      fireHandled = false;
      Serial.printf("⏱ FIRE BUTTON PRESSED | SAFETY=%d\n", digitalRead(SAFETY_PIN));
    }

    if (!fireHandled && (millis() - firePressStart >= FIRE_HOLD_TIME)) {
      fireHandled = true;

      // SAFETY: LOW = SAFETY ON (GND) = BLOCK FIRE
      if (digitalRead(SAFETY_PIN) == LOW) {
        Serial.println("🛑 SAFETY ON → BUTTON FIRE BLOCKED");
        return;
      }

      Serial.printf("🔥 BUTTON FIRE → MODE: %s | OP: %s\n",
                    modeIsSEQ ? "SEQ" : "CONC", modeIsOPS ? "OPS" : "TEST");

      if (modeIsSEQ) {
        seqCount++;
        if (seqCount > 3) seqCount = 3;
        Serial.printf("🔢 SEQ COUNT: %d\n", seqCount);

        if (modeIsOPS) {
          if (seqCount >= 1) { digitalWrite(FIRE1_PIN, HIGH); digitalWrite(SMOKE1_PIN, HIGH); }
          if (seqCount >= 2) { digitalWrite(FIRE2_PIN, HIGH); digitalWrite(SMOKE2_PIN, HIGH); }
          if (seqCount >= 3) { digitalWrite(FIRE3_PIN, HIGH); digitalWrite(SMOKE3_PIN, HIGH); }
        } else {
          if (seqCount == 1) digitalWrite(SMOKE1_PIN, HIGH);
          if (seqCount == 2) digitalWrite(SMOKE2_PIN, HIGH);
          if (seqCount == 3) digitalWrite(SMOKE3_PIN, HIGH);
        }
      } else {
        if (modeIsOPS) {
          digitalWrite(FIRE1_PIN, HIGH); digitalWrite(SMOKE1_PIN, HIGH);
          digitalWrite(FIRE2_PIN, HIGH); digitalWrite(SMOKE2_PIN, HIGH);
          digitalWrite(FIRE3_PIN, HIGH); digitalWrite(SMOKE3_PIN, HIGH);
        } else {
          digitalWrite(SMOKE1_PIN, HIGH);
          digitalWrite(SMOKE2_PIN, HIGH);
          digitalWrite(SMOKE3_PIN, HIGH);
        }
      }

      Serial.printf("🔧 PIN STATES: FIRE1=%d FIRE2=%d FIRE3=%d SMOKE1=%d SMOKE2=%d SMOKE3=%d\n",
                    digitalRead(FIRE1_PIN), digitalRead(FIRE2_PIN), digitalRead(FIRE3_PIN),
                    digitalRead(SMOKE1_PIN), digitalRead(SMOKE2_PIN), digitalRead(SMOKE3_PIN));
      fireOnTime = millis();          // <-- add
      outputsActive = true;           // <-- add

      
    }
  } else {
    firePressStart = 0;
    fireHandled = false;
  }
}

void loop() {

  // ---- LINK STATE: ESP-NOW has no disconnect event, so the link is
  //      "up" only while the soldier's traffic keeps arriving ----
  bool linkNow = (lastRxTime != 0) && (millis() - lastRxTime < LINK_TIMEOUT_MS);

  if (linkNow != deviceConnected) {
    deviceConnected = linkNow;
    if (linkNow) {
      Serial.printf("✅ SOLDIER LINK UP | 📶 RSSI %d dBm\n", lastRssi);
    } else {
      ackSentOnce = false;
      modeIsSEQ = true;   // default back to SEQ when link lost
      modeIsOPS = true;   // default back to OPS
      digitalWrite(ACK_LED_PIN, LOW);
      Serial.println("❌ SOLDIER LINK LOST → MODE RESET TO SEQ+OPS");
    }
  }

  // ---- Deferred ACK for any frame we received ----
  if (ackPending) {
    ackPending = false;
    espnowReply("ACK");
    if (!ackSentOnce) {
      digitalWrite(ACK_LED_PIN, HIGH);
      ackSentOnce = true;
      Serial.println("📤 ACK SENT (ONE-TIME)");
    }
  }

  // ---- Execute queued commands (safely, outside the radio callback) ----
  char cmdBuf[CMD_MAX_LEN];
  while (cmdQueue && xQueueReceive(cmdQueue, cmdBuf, 0) == pdTRUE) {
    Serial.print("📥 RX: ");
    Serial.println(cmdBuf);
    executeCommand(String(cmdBuf));
  }

  // Blink ACK LED when linked, off when not
  if (deviceConnected) {
    if (millis() - lastBlinkTime >= blinkInterval) {
      lastBlinkTime = millis();
      blinkState = !blinkState;
      digitalWrite(ACK_LED_PIN, blinkState ? HIGH : LOW);
    }
  } else {
    digitalWrite(ACK_LED_PIN, LOW);
  }

  // ---- Safety: hold all outputs LOW when not firing (fixes GPIO14 float) ----
  if (!outputsActive) {
    digitalWrite(FIRE1_PIN, LOW);
    digitalWrite(FIRE2_PIN, LOW);
    digitalWrite(FIRE3_PIN, LOW);
    digitalWrite(SMOKE1_PIN, LOW);
    digitalWrite(SMOKE2_PIN, LOW);
    digitalWrite(SMOKE3_PIN, LOW);
  }

  handleFireButton();
      if (millis() - lastStatusTime >= statusInterval) {

    lastStatusTime = millis();

    if (deviceConnected) {

      espnowReply("ACK");
      Serial.printf("📤 ACK SENT | 📶 RSSI %d dBm\n", lastRssi);

    } else {

      Serial.println("⚠️ NO SOLDIER LINK");

    }

#if ESPNOW_DEBUG
    uint8_t ch = 0; wifi_second_chan_t sc;
    esp_wifi_get_channel(&ch, &sc);
    Serial.printf("🔍 ch=%d | sniffer=%u espnow=%u ours=%u | tag=%s | RSSI=%d\n",
                  ch, dbgSnifferPkts, dbgEspnowPkts, dbgOursPkts, MY_TAG, lastRssi);
#endif
  }

#if ESPNOW_DEBUG
  // Dump the last raw frame seen (printed here, not in the radio callback)
  if (dbgRawPending) {
    Serial.printf("🔍 RAW FRAME: \"%s\"\n", dbgRawFrame);
    dbgRawPending = false;
  }
#endif

  delay(10);
  // Auto-off FIRE/SMOKE pins 10s after firing
  if (outputsActive && (millis() - fireOnTime >= FIRE_AUTO_OFF)) {
    Serial.println("⏲ AUTO-OFF: 10s elapsed");
    resetAllOutputs();
  }
    //  updateBatteryStatus();
  // Optional: call updateBatteryStatus() every X seconds if needed
}

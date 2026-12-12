// SF9 PROFILE: uplink about 0.3 s on air, relayed uplink about 0.45 s, ACK about 0.15 s. Report every 9 to 10 s.
// All three nodes must use the same LORA_SF. Flash all three.
#include <Arduino.h>          // basic Arduino stuff
#include <math.h>             // isfinite() for numeric GPS fields
#include <SPI.h>              // SPI to talk to the radio chip
#include <LoRa.h>             // LoRa library
#include <stdlib.h>           // strtod() for numeric GPS fields

// ============================================================================
// PHONE LINK: pick exactly ONE of the two lines below.
//   PHONE_LINK_BT  = Design A. Phone talks over Bluetooth Classic (SPP), name "TrailHike".
//                    The Serial Monitor is for debug lines and for answering the pairing y/n.
//   PHONE_LINK_USB = Design B. Phone is plugged into the ESP32 USB port (USB OTG).
//                    The phone talks over hardware Serial at 115200 8N1. Bluetooth is not started.
//                    Every debug line on Serial starts with "# ", so the app ignores it.
// ============================================================================
#define PHONE_LINK_BT
//#define PHONE_LINK_USB

#if defined(PHONE_LINK_BT) && defined(PHONE_LINK_USB)
#error "Pick only one: PHONE_LINK_BT or PHONE_LINK_USB"
#endif
#if !defined(PHONE_LINK_BT) && !defined(PHONE_LINK_USB)
#error "Pick one: PHONE_LINK_BT or PHONE_LINK_USB"
#endif

#if defined(PHONE_LINK_BT)
#include <BluetoothSerial.h>  // Bluetooth Classic (SPP) link to the phone
#endif

// RA-02 (SX1278) module. Same wires as the base camp.
// The RA-02 is 3.3 V ONLY. Never power it from 5 V.
#define LORA_SCK  18
#define LORA_MISO 19
#define LORA_MOSI 23
#define LORA_SS   5
#define LORA_RST  27
#define LORA_DIO0 26
#define LORA_FREQ 433E6  // must match the base camp. The SX1278 cannot do 915 MHz.
#define LORA_SF   9       // spreading factor. MUST be the same on hiker, base and checkpoint. 9 = faster (uplink about 0.3 s). 10 = about +3 dB range, about 2x airtime.
#define TX_POWER  17     // 17 dBm = highest normal PA_BOOST level (above 17 turns on the +20 dBm mode). Does not have to match the other nodes
#define LED_PIN   2      // onboard LED, blinks fast while the radio is down

#define BT_NAME "TrailHike"   // the phone app pairs with this name (Design A only)

static_assert(TX_POWER <= 17, "TX_POWER above 17 dBm turns on the +20 dBm mode, keep it at 17 or lower");

// Slow SPI on purpose, breadboard wires pick up noise at 1 MHz
#define SPI_HZ 250000

#define MAX_FAILS_BEFORE_REBOOT 12
#define HEARTBEAT_MS 5000       // radio health check every 5 s. Set to 0 to turn it off.
#define MIN_SEND_GAP_MS 9000    // never send uplinks closer than this (a random 0-1 s is added each time). A newer fix replaces an older waiting one.
#define SEND_JITTER_MS 1000     // random extra 0..this many ms added to the gap, so two hikers drift apart
#define SAME_REPLY_WINDOW_MS 5000   // the same reply heard twice within this time (base + checkpoint) is passed to the phone only once
#define TX_TIMEOUT_MS 2000     // an uplink takes well under 1 s on air. Longer than this means TX-done was lost
#define HIKER_REPLY_DEADLINE_MS 4500UL  // Hiker-side wait for a matching downlink after TX-done
#define BACKOFF_MISSES_REQUIRED 2  // Require 2 consecutive missing radio replies before backing off
#define BACKOFF_MAX_MS 9000UL  // 0 to 9 s chosen from simulation: it gave the lowest false LINK LOST rate of the ranges tested (0-3, 0-6, 0-9 s). Known risk: after a collision the gap between received uplinks can approach or pass the dashboard's 25 s link-lost threshold. Not verified; Stage 5e was not run. If the dashboard flickers to LINK_LOST on real boards, lower this to 6000 or 3000.
#define BUSY_WAIT_MAX_MS 300   // if another node is sending, wait up to this long, then send anyway

#if defined(PHONE_LINK_BT)
BluetoothSerial SerialBT;
#define PHONE SerialBT        // the stream the phone is on
#else
#define PHONE Serial          // Design B: the phone is on the USB port
#endif

String serialLine = "";      // line typed in the Serial Monitor (used for y/n pairing answer)
String phoneLine = "";       // collects characters from the phone until I get a full line
String pendingFix = "";      // newest GPS line from the phone, waiting to be sent (the U line is built at send time)
String lastNode = "";        // node id seen in the last GPS line from the phone
unsigned long lastSend = 0;
unsigned long nextGapMs = MIN_SEND_GAP_MS;   // gap before the next uplink (random extra added after each send)
String lastDown = "";          // last downlink passed to the phone
unsigned long lastDownAt = 0;  // when it was passed
unsigned long lastBeat = 0;
unsigned long restarts = 0;
uint16_t uplinkSeq = 1;      // sequence number of the next uplink (1 to 65535, then 0). The dashboard uses it to spot duplicates
bool radioOk = false;
int failStreak = 0;
bool loraTxInProgress = false;
unsigned long txStartedAt = 0;
uint16_t activeTxSequence = 0;
uint16_t pendingReplySeq = 0;
bool replyPending = false;
unsigned long replyDeadlineAt = 0;
uint16_t consecutiveNoReply = 0;
String activeTxPacket = "";
#if defined(PHONE_LINK_BT)
bool lastPhoneClientState = false;
#endif

// Bluetooth pairing (SSP numeric comparison), Design A only
bool pairingWait = false;    // true while waiting for y/n in the Serial Monitor

// ---------- radio health ----------

uint8_t readReg(uint8_t reg) {
  SPI.beginTransaction(SPISettings(SPI_HZ, MSBFIRST, SPI_MODE0));
  digitalWrite(LORA_SS, LOW);
  SPI.transfer(reg & 0x7F);
  uint8_t v = SPI.transfer(0x00);
  digitalWrite(LORA_SS, HIGH);
  SPI.endTransaction();
  return v;
}

void writeReg(uint8_t reg, uint8_t val) {
  SPI.beginTransaction(SPISettings(SPI_HZ, MSBFIRST, SPI_MODE0));
  digitalWrite(LORA_SS, LOW);
  SPI.transfer(reg | 0x80);
  SPI.transfer(val);
  digitalWrite(LORA_SS, HIGH);
  SPI.endTransaction();
}

// True while the chip is hearing another LoRa signal (RegModemStat 0x18: signal detected / synchronized / receiving).
// Only meaningful while the radio is in receive mode, which it is between packets.
bool channelBusy() {
  return (readReg(0x18) & 0x06) != 0;   // 0x06 = synchronized or receiving. Bit 0 (signal detected) also fires on noise and made the node wait the full busy time almost every time.
}

// Reads the version register several times. Returns how many reads were 0x12 (the good value).
int versionGood(int tries, uint8_t &lastBad) {
  int good = 0;
  for (int i = 0; i < tries; i++) {
    uint8_t v = readReg(0x42);
    if (v == 0x12) good++;
    else lastBad = v;
    delayMicroseconds(200);
  }
  return good;
}

String checkVersion() {
  uint8_t lastBad = 0x12;
  int good = versionGood(10, lastBad);
  if (good == 10) return "";
  char msg[120];
  if (good > 0)               snprintf(msg, sizeof(msg), "version OK only %d/10 reads, last bad 0x%02X (loose wire or breadboard contact)", good, lastBad);
  else if (lastBad == 0x00)   snprintf(msg, sizeof(msg), "version 0x00 (MISO stuck low, or no 3V3/GND, or NSS wire)");
  else if (lastBad == 0xFF)   snprintf(msg, sizeof(msg), "version 0xFF (MISO open, or NSS wire, or no power)");
  else                        snprintf(msg, sizeof(msg), "version 0x%02X (expect 0x12, check SPI wires)", lastBad);
  return String(msg);
}

// Write test on a harmless register (middle byte of the frequency, set properly later)
String checkWrite() {
  const uint8_t patterns[] = {0x55, 0xAA, 0xFF, 0x00, 0x0F, 0xF0};
  const int n = sizeof(patterns);
  int fails = 0;
  uint8_t badBits = 0, firstSent = 0, firstGot = 0;
  for (int i = 0; i < n; i++) {
    writeReg(0x07, patterns[i]);
    uint8_t got = readReg(0x07);
    if (got != patterns[i]) {
      if (fails == 0) { firstSent = patterns[i]; firstGot = got; }
      fails++;
      badBits |= (got ^ patterns[i]);
    }
  }
  if (fails == 0) return "";
  char msg[150];
  snprintf(msg, sizeof(msg), "MOSI write test failed %d/%d: sent 0x%02X got 0x%02X, bad bits 0x%02X (writes not reaching the chip)",
           fails, n, firstSent, firstGot, badBits);
  return String(msg);
}

String checkSettings() {
  uint32_t frf = ((uint32_t)readReg(0x06) << 16) | ((uint32_t)readReg(0x07) << 8) | readReg(0x08);
  uint8_t mc1 = readReg(0x1D);
  uint8_t mc2 = readReg(0x1E);
  uint32_t wantFrf = (uint32_t)((LORA_FREQ * 524288.0) / 32E6);  // 433 MHz = 0x6C4000
  if (abs((long)frf - (long)wantFrf) > 2) {
    char msg[130];
    snprintf(msg, sizeof(msg), "frequency register is 0x%06lX, expected 0x%06lX for 433 MHz (0x6C8000 = chip default, so my writes did not land)",
             (unsigned long)frf, (unsigned long)wantFrf);
    return String(msg);
  }
  if ((mc2 >> 4) != LORA_SF) return "spreading factor is not " + String(LORA_SF);
  if ((mc1 >> 4) != 7) return "bandwidth is not 125 kHz";
  if (((mc1 >> 1) & 7) != 1) return "coding rate is not 4/5";
  if (!(mc2 & 0x04)) return "CRC is not enabled";
  return "";
}

String startRadio() {
  radioOk = false;

  pinMode(LORA_SS, OUTPUT);
  digitalWrite(LORA_SS, HIGH);
  pinMode(LORA_RST, OUTPUT);
  digitalWrite(LORA_RST, LOW);
  delay(10);
  digitalWrite(LORA_RST, HIGH);
  delay(20);

  SPI.end();
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_SS);
  String bad = checkVersion();
  if (bad.length()) return bad;

  bad = checkWrite();
  if (bad.length()) return bad;

  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);
  LoRa.setSPIFrequency(SPI_HZ);
  if (!LoRa.begin(LORA_FREQ)) return "LoRa.begin() returned false";

  // Same settings as the base camp. If one is different, they can't hear each other.
  LoRa.setTxPower(TX_POWER);
  LoRa.setSpreadingFactor(LORA_SF);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.enableCrc();

  bad = checkSettings();
  if (bad.length()) return bad;

  LoRa.receive();              // listen for downlinks from the base
  radioOk = true;
  return "";
}

// ---------- helpers ----------

String getField(const String& s, int idx) {
  int start = 0;
  for (int i = 0; i < idx; i++) {
    start = s.indexOf(',', start);
    if (start < 0) return "";
    start++;
  }
  int end = s.indexOf(',', start);
  if (end < 0) end = s.length();
  return s.substring(start, end);
}

int countChar(const String& s, char ch) {
  int n = 0;
  for (unsigned i = 0; i < s.length(); i++) if (s[i] == ch) n++;
  return n;
}

bool isPrintable(const String& s) {
  for (unsigned i = 0; i < s.length(); i++) {
    if (s[i] < 32 || s[i] > 126) return false;
  }
  return true;
}

bool isNumericField(const String& value) {
  if (value.length() == 0) return false;
  const char* start = value.c_str();
  char* end = nullptr;
  double parsed = strtod(start, &end);
  return end != start && *end == '\0' && isfinite(parsed);
}

// ---------- phone link (Bluetooth or USB) ----------

#if defined(PHONE_LINK_BT)
// Called when the phone asks to pair: shows the 6-digit code, I answer y or n in the Serial Monitor
void onConfirmRequest(uint32_t numVal) {
  Serial.printf("# PAIRING: does the phone show %06lu ? type y or n then Enter\n", (unsigned long)numVal);
  pairingWait = true;
}

void onAuthComplete(bool success) {
  pairingWait = false;
  Serial.println(success ? "# pairing OK" : "# pairing FAILED");
}
#endif   // PHONE_LINK_BT

// Sends one line to the phone, but never queues data while Bluetooth is disconnected.
bool phoneSend(const String& line) {
#if defined(PHONE_LINK_BT)
  if (!SerialBT.hasClient()) {
    Serial.println("# PHONE TX skipped (no Bluetooth client): " + line);
    return false;
  }
#endif
  size_t written = PHONE.println(line);
  if (written == 0) {
    Serial.println("# PHONE TX failed: " + line);
    return false;
  }
  return true;
}

#if defined(PHONE_LINK_BT)
void logPhoneClientState() {
  bool connected = SerialBT.hasClient();
  if (connected == lastPhoneClientState) return;
  lastPhoneClientState = connected;
  phoneLine = "";   // drop any half line left from the old connection
  Serial.printf("# PHONE Bluetooth %s at %lu ms\n", connected ? "connected" : "disconnected", millis());
}
#endif

// A GPS line from the phone becomes an uplink:
//   phone:  GPS,node,lat,lon,accuracy_m,satellites,battery_pct,quality,flags   (8 commas)
//   LoRa :  U,node,sequence,lat,lon,accuracy_m,satellites,battery_pct,flags,DIRECT   (9 commas, what the base and the dashboard expect)
// The phone's "quality" field is not part of the LoRa line. The sequence number is added when the line is sent.
void processPhoneLine(String line) {
  line.trim();
  if (line.length() == 0) return;

  if (line == "PING") {                       // simple link test from the app
    phoneSend("PONG");
    return;
  }

  if (line.startsWith("GPS,") && countChar(line, ',') == 8 && isPrintable(line)) {
    String node = getField(line, 1);
    String lat = getField(line, 2);
    String lon = getField(line, 3);
    if (node.length() == 0 || node.indexOf(' ') >= 0 ||
        !isNumericField(lat) || !isNumericField(lon)) {
      Serial.println("# phone GPS line rejected: invalid node, latitude, or longitude");
      return;
    }
    pendingFix = line;                        // keep the phone line, the U line is built when it is sent
    lastNode = node;
    Serial.println("# phone fix queued: " + line);
  } else {
    Serial.println("# phone line ignored (not a valid GPS line): " + line);
  }
}

// Reads lines from the phone (Bluetooth in Design A, hardware Serial in Design B)
void handlePhone() {
  // Limit each pass so a busy serial buffer cannot starve LoRa receive and TX completion polling.
  uint8_t bytesRead = 0;
  while (PHONE.available() && bytesRead < 64) {
    char c = PHONE.read();
    bytesRead++;
    if (c == '\r') continue;
    if (c == '\n') {
      processPhoneLine(phoneLine);
      phoneLine = "";
    } else if (phoneLine.length() < 120) {
      phoneLine += c;
    } else {
      phoneLine = "";                         // too long, drop it
    }
  }
}

#if defined(PHONE_LINK_BT)
// Serial Monitor input: only used to answer the pairing question (Design A)
void handleSerialInput() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      serialLine.trim();
      if (pairingWait && (serialLine == "y" || serialLine == "Y")) {
        SerialBT.confirmReply(true);
        Serial.println("# pairing accepted");
        pairingWait = false;
      } else if (pairingWait && (serialLine == "n" || serialLine == "N")) {
        SerialBT.confirmReply(false);
        Serial.println("# pairing rejected");
        pairingWait = false;
      }
      serialLine = "";
    } else if (serialLine.length() < 20) {
      serialLine += c;
    } else {
      serialLine = "";
    }
  }
}
#endif   // PHONE_LINK_BT

// ---------- radio traffic ----------

// Sends the waiting uplink, but not faster than MIN_SEND_GAP_MS
void handleUplink() {
  if (loraTxInProgress || pendingFix.length() == 0) return;
  if (!radioOk) return;                                   // radio down, keep the fix and try later
  if (millis() - lastSend < nextGapMs) return;
  if (channelBusy() && millis() - lastSend < nextGapMs + BUSY_WAIT_MAX_MS) return;   // someone else is sending, try again next loop
  // Dashboard format: U,node,sequence,lat,lon,accuracy_m,satellites,battery_pct,flags,DIRECT   (9 commas)
  // Phone fields: 1 node, 2 lat, 3 lon, 4 accuracy, 5 satellites, 6 battery, 7 quality (left out), 8 flags
  String pkt = "U," + getField(pendingFix, 1) + "," + String((unsigned int)uplinkSeq) + "," +
               getField(pendingFix, 2) + "," + getField(pendingFix, 3) + "," + getField(pendingFix, 4) + "," +
               getField(pendingFix, 5) + "," + getField(pendingFix, 6) + "," + getField(pendingFix, 8) + ",DIRECT";

  LoRa.beginPacket();
  LoRa.print(pkt);
  if (LoRa.endPacket(true) == 0) {  // start async TX; loop continues servicing Bluetooth while LoRa is on air
    LoRa.receive();
    Serial.println("# uplink TX start failed; keeping latest phone fix queued");
    return;
  }
  loraTxInProgress = true;
  txStartedAt = millis();
  activeTxSequence = uplinkSeq;
  activeTxPacket = pkt;
  lastSend = millis();
  nextGapMs = MIN_SEND_GAP_MS + random(0, SEND_JITTER_MS + 1);   // random extra, so two hikers drift apart
  Serial.println("# uplink TX started: " + activeTxPacket);
  uplinkSeq++;               // uint16_t wraps from 65535 to 0 by itself
  pendingFix = "";
}

// Poll the SX1278 TX-done flag instead of blocking the whole loop in LoRa.endPacket().
void serviceRadioTx() {
  if (!loraTxInProgress) return;
  if ((readReg(0x12) & 0x08) == 0) {                        // IRQ_TX_DONE_MASK not set yet
    if (millis() - txStartedAt < TX_TIMEOUT_MS) return;     // still on air
    Serial.println("# uplink TX timeout, restarting radio");
    loraTxInProgress = false;
    activeTxPacket = "";
    radioOk = false;                                        // heartbeat() restarts the radio
    return;
  }
  writeReg(0x12, 0x08);  // clear only TX-done
  LoRa.receive();
  loraTxInProgress = false;
  pendingReplySeq = activeTxSequence;
  replyPending = true;
  replyDeadlineAt = millis() + HIKER_REPLY_DEADLINE_MS;
  Serial.println("# uplink sent: " + activeTxPacket);
  phoneSend("TX," + String((unsigned int)activeTxSequence));
  activeTxPacket = "";
}

// Downlink from the base: D,node,seq,TYPE. Only for this hiker, then passed on to the phone.
void handleRadio() {
  if (!radioOk || loraTxInProgress) return;
  int size = LoRa.parsePacket();
  if (!size) return;

  String p = "";
  while (LoRa.available()) p += (char)LoRa.read();
  int rssi = LoRa.packetRssi();

  bool ok = p.startsWith("D,") && countChar(p, ',') == 3 && getField(p, 3).length() > 0 && isPrintable(p);
  if (ok && (lastNode.length() == 0 || getField(p, 1) == lastNode)) {
    if (replyPending && getField(p, 2) == String((unsigned int)pendingReplySeq)) {
      replyPending = false;
      consecutiveNoReply = 0;
    }
    if (p == lastDown && millis() - lastDownAt < SAME_REPLY_WINDOW_MS) {  // same reply heard twice (base + checkpoint)
      Serial.println("# same downlink heard again, ignored: " + p);
      return;
    }
    lastDown = p;
    lastDownAt = millis();
    phoneSend(p);                                         // phone app gets the same D line
    Serial.printf("# downlink received (rssi=%d): %s\n", rssi, p.c_str());
  } else {
    Serial.printf("# packet ignored (len=%d rssi=%d)\n", size, rssi);
  }
}

void ledWarn() {
  static bool wasDown = false;
  if (radioOk) {
    if (wasDown) { digitalWrite(LED_PIN, LOW); wasDown = false; }
    return;
  }
  wasDown = true;
  digitalWrite(LED_PIN, (millis() / 250) % 2);
}

// Checks the radio every few seconds and fixes it by itself when it can.
void heartbeat() {
  if (HEARTBEAT_MS == 0 || loraTxInProgress) return;
  if (millis() - lastBeat < HEARTBEAT_MS) return;
  lastBeat = millis();

  bool needRestart = false;
  String why = "";
  uint8_t lastBad = 0x12;
  int good = versionGood(5, lastBad);

  if (!radioOk) {
    needRestart = true;
    why = "radio is down";
  } else if (good == 0) {
    needRestart = true;
    char m[50];
    snprintf(m, sizeof(m), "chip not answering (version 0x%02X)", lastBad);
    why = String(m);
  } else {
    String s = checkSettings();
    if (s.length()) {
      needRestart = true;
      why = "settings lost or wrong: " + s;
    } else {
      if (good < 5) {
        Serial.printf("# WARNING: SPI flaky (%d/5 reads OK, last bad 0x%02X) - check MISO/MOSI/SCK/NSS wires\n", good, lastBad);
      }
      // The LoRa library's parsePacket() moves the chip between single receive (0x86) and standby (0x81)
      // by itself, so 0x85 is not the only healthy value. Only warn for a really wrong mode (sleep, stuck in transmit, not LoRa).
      uint8_t opMode = readReg(0x01);
      uint8_t opBits = (opMode & 0xF7) & 0x87;               // ignore bit 3 (low-frequency flag), keep the LoRa bit and the mode
      bool isListening = (opBits == 0x85 || opBits == 0x86 || opBits == 0x81);
      if (!isListening) {
        Serial.printf("# radio mode register is 0x%02X (not receiving), back to receive mode\n", opMode);
        LoRa.receive();
      }
    }
  }

  if (needRestart) {
    radioOk = false;
    Serial.println("# RADIO PROBLEM: " + why + " - restarting radio");
    String err = startRadio();
    if (err.length()) {
      failStreak++;
      Serial.print("# RADIO RESTART FAILED: ");
      Serial.print(err);
      Serial.printf(" (try %d of %d before reboot)\n", failStreak, MAX_FAILS_BEFORE_REBOOT);
      if (failStreak >= MAX_FAILS_BEFORE_REBOOT) {
        Serial.println("# rebooting the ESP32 to try a clean start");
        delay(200);
        ESP.restart();
      }
    } else {
      failStreak = 0;
      restarts++;
      Serial.printf("# RADIO RESTARTED (restart #%lu)\n", restarts);
    }
    return;
  }

  failStreak = 0;
#if defined(PHONE_LINK_BT)
  Serial.printf("# hiker alive, radio OK, phone %s\n", SerialBT.hasClient() ? "connected" : "not connected");
#else
  Serial.println("# hiker alive, radio OK, phone link = USB");
#endif
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  delay(1000);

#if defined(PHONE_LINK_BT)
  // Bluetooth first, so the phone can pair even if the radio has a wiring problem
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  SerialBT.enableSSP(true, true);       // core 3.x: can display and can confirm
#else
  SerialBT.enableSSP();                 // core 2.x
#endif
  SerialBT.onConfirmRequest(onConfirmRequest);
  SerialBT.onAuthComplete(onAuthComplete);
  if (!SerialBT.begin(BT_NAME)) {
    Serial.println("# Bluetooth failed to start");
  } else {
    Serial.println("# Bluetooth ready as " BT_NAME);
  }
#else
  Serial.println("# Phone link: USB (Design B), hardware Serial 115200 8N1. Bluetooth is off.");
#endif

  String bad = "";
  for (int attempt = 1; attempt <= 3; attempt++) {
    bad = startRadio();
    if (!bad.length()) break;
    Serial.printf("# radio start attempt %d failed: %s\n", attempt, bad.c_str());
    delay(500);
  }
  if (bad.length()) {
    Serial.println("# RADIO NOT READY: " + bad);
    Serial.println("# continuing without radio, will keep retrying. Check wiring and 3V3.");
  } else {
    Serial.printf("# INIT OK (version 0x12, 433 MHz, SF%d, 125 kHz, CR 4/5, CRC on)\n", LORA_SF);
    Serial.println("# HIKER ready");
  }
}

void loop() {
#if defined(PHONE_LINK_BT)
  logPhoneClientState(); // report SPP connect/disconnect edges to the Serial Monitor
#endif
  handlePhone();         // 1) any GPS/PING line from the phone? Bounded work keeps the loop responsive.
#if defined(PHONE_LINK_BT)
  handleSerialInput();   // answer pairing confirmation if requested
#endif
  serviceRadioTx();      // poll TX-done without blocking phone input or radio receive
  if (replyPending && (long)(millis() - replyDeadlineAt) >= 0) {
    replyPending = false;
    if (consecutiveNoReply < 0xFFFF) consecutiveNoReply++;
    if (consecutiveNoReply >= BACKOFF_MISSES_REQUIRED) {
      // An out-of-range hiker backs off on every later miss; average gap grows to about 14 s while out of range.
      nextGapMs += random(0, BACKOFF_MAX_MS + 1);
    }
  }
  handleUplink();        // submit the newest fix when the radio is idle and rate limit allows
  handleRadio();         // any downlink while the radio is listening?
  heartbeat();           // check radio when no packet is transmitting
  ledWarn();             // blink fast while the radio is down
}

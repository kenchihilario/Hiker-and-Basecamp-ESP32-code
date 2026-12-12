// SF9 PROFILE: uplink about 0.3 s on air, relayed uplink about 0.45 s, ACK about 0.15 s. Report every 9 to 10 s.
// All three nodes must use the same LORA_SF. Flash all three.
#include <Arduino.h>   // basic Arduino stuff
#include <SPI.h>       // SPI to talk to the radio chip
#include <LoRa.h>      // LoRa library

// CHECKPOINT NODE (relay / extender). It has NO Bluetooth and does NOT talk to the dashboard.
// It only listens on LoRa and repeats what it hears:
//   hiker uplink  ->  checkpoint  ->  base camp   (the path field changes from DIRECT to CHECKPOINT_RELAY)
//   base downlink ->  checkpoint  ->  hiker       (the D line is repeated as it is)
// Its laptop (or power bank) is only for power and for watching the Serial Monitor.
//
// Same RA-02 (SX1278) wires as the hiker and the base camp. The RA-02 is 3.3 V ONLY.
#define LORA_SCK  18
#define LORA_MISO 19
#define LORA_MOSI 23
#define LORA_SS   5
#define LORA_RST  27
#define LORA_DIO0 26
#define LORA_FREQ 433E6  // must match the hiker and the base camp
#define LORA_SF   9       // spreading factor. MUST be the same on hiker, base and checkpoint. 9 = faster (uplink about 0.3 s). 10 = about +3 dB range, about 2x airtime.
#define TX_POWER  17     // 17 dBm = highest normal PA_BOOST level (above 17 turns on the +20 dBm mode). Does not have to match the other nodes
#define LED_PIN   2      // onboard LED, blinks fast while the radio is down

// This text goes to the dashboard as checkpoint_id. It must be the same as the
// Node code of the Checkpoint Node in the dashboard Settings (type CHECKPOINT). Default there is CHK.
#define CHECKPOINT_ID "CHK"

// Wait this long after hearing a packet before repeating it. This gives the sender time to go back to
// listening, and it is also the number reported as relay_hop_delay_ms (it does not include the airtime).
#define RELAY_DELAY_MS 150        // downlink repeat: wait this long after hearing it
// Uplink repeat waits longer, so it does not start while the base is still sending its ACK/alert to the hiker
// (base reply goes out about 0.15-0.25 s after the uplink ends and lasts up to 0.35 s at SF10).
#define RELAY_UP_DELAY_MS 500

// A random extra wait of 0 to this many ms is added, so two nodes do not always transmit at the same moment.
#define RELAY_JITTER_MS 100       // random extra for downlink repeat
#define RELAY_UP_JITTER_MS 150    // random extra for uplink repeat

// If the radio hears another LoRa signal at the moment I want to transmit, I wait (up to this long) and try again.
// After that I transmit anyway, so a packet is never held forever.
#define BUSY_WAIT_MAX_MS 300
#define RELAY_TX_TIMEOUT_MS 1000UL  // about 430 ms longest relay airtime plus 570 ms for radio/clock margin
#define TX_FAILURE_LOG_INTERVAL_MS 1000UL
#define MAX_QUEUE_AGE_MS 5000UL

// If the same packet is heard again within this time, it is not repeated again.
#define DUP_WINDOW_MS 5000

static_assert(TX_POWER <= 17, "TX_POWER above 17 dBm turns on the +20 dBm mode, keep it at 17 or lower");

// Slow SPI on purpose. Breadboard jumper wires pick up noise at 1 MHz.
#define SPI_HZ 250000

#define MAX_FAILS_BEFORE_REBOOT 12
#define HEARTBEAT_MS 5000   // print a "still alive" line every 5 s. Set to 0 to turn it off.

#define QUEUE_SIZE 4        // packets that can wait for their turn to be repeated
#define SEEN_SIZE 8         // how many recent packets I remember for the duplicate check

unsigned long lastBeat = 0;
unsigned long restarts = 0;
bool radioOk = false;
int failStreak = 0;
bool readyAnnounced = false;
unsigned long relayedUp = 0;     // uplinks repeated to the base
unsigned long relayedDown = 0;   // downlinks repeated to the hiker
bool loraTxInProgress = false;
unsigned long txStartedAt = 0;
int activeQueueSlot = -1;
String activeTxPacket = "";
unsigned long lastTxFailureLogAt = 0;
bool txFailureLogPrinted = false;

// A packet waiting to be repeated
struct Pending {
  bool used;
  bool isUplink;          // true = hiker uplink going to base, false = base downlink going to hiker
  String line;            // the packet text as heard
  String key;             // unchanged dedup key for this packet
  int rssi;               // signal strength when I heard it
  unsigned long rxAt;     // millis() when I heard it
  unsigned long dueAt;    // millis() when it may be sent (rxAt + RELAY_DELAY_MS + random jitter)
};
Pending queueSlots[QUEUE_SIZE];

// Short memory of recent packets, to stop sending the same one twice
String seenKey[SEEN_SIZE];
unsigned long seenAt[SEEN_SIZE];
int seenNext = 0;

// ---------- radio health ----------

// Reads one register from the LoRa chip
uint8_t readReg(uint8_t reg) {
  SPI.beginTransaction(SPISettings(SPI_HZ, MSBFIRST, SPI_MODE0));
  digitalWrite(LORA_SS, LOW);     // select the chip
  SPI.transfer(reg & 0x7F);       // register address, "read" mode
  uint8_t v = SPI.transfer(0x00); // dummy byte, chip sends the value back
  digitalWrite(LORA_SS, HIGH);    // release the chip
  SPI.endTransaction();
  return v;
}

// Writes one register to the LoRa chip
void writeReg(uint8_t reg, uint8_t val) {
  SPI.beginTransaction(SPISettings(SPI_HZ, MSBFIRST, SPI_MODE0));
  digitalWrite(LORA_SS, LOW);     // select the chip
  SPI.transfer(reg | 0x80);       // register address, "write" mode
  SPI.transfer(val);              // the value to store
  digitalWrite(LORA_SS, HIGH);    // release the chip
  SPI.endTransaction();
}

// Blink the LED n times
void blinkLed(int n) {
  for (int i = 0; i < n; i++) {
    digitalWrite(LED_PIN, HIGH);
    delay(100);
    digitalWrite(LED_PIN, LOW);
    delay(100);
  }
}

// Reads the version register several times. Returns how many reads were 0x12 (the good value).
// lastBad gets the last wrong value, so I can tell "stuck low" (0x00) from "open" (0xFF).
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

// A good SX1278 says 0x12 every time (same as the SX1276). Anything else means a wiring problem.
// Reading 10 times also catches a loose wire that only fails some of the time.
String checkVersion() {
  uint8_t lastBad = 0x12;
  int good = versionGood(10, lastBad);
  if (good == 10) return "";
  char msg[120];
  if (good > 0)               snprintf(msg, sizeof(msg), "version OK only %d/10 reads, last bad 0x%02X (loose MISO/MOSI/SCK/NSS wire or breadboard contact)", good, lastBad);
  else if (lastBad == 0x00)   snprintf(msg, sizeof(msg), "version 0x00 (MISO stuck low, or no 3V3/GND, or NSS wire)");
  else if (lastBad == 0xFF)   snprintf(msg, sizeof(msg), "version 0xFF (MISO open, or NSS wire, or no power)");
  else                        snprintf(msg, sizeof(msg), "version 0x%02X (expect 0x12, check SPI wires)", lastBad);
  return String(msg);
}

// Writes test patterns into a harmless register (middle byte of the frequency, it is set properly later)
// and reads them back. Reads already work if the version check passed, so a failure here
// means the writes are not reaching the chip: the MOSI line.
String checkWrite() {
  const uint8_t patterns[] = {0x55, 0xAA, 0xFF, 0x00, 0x0F, 0xF0};
  const int n = sizeof(patterns);
  int fails = 0;
  uint8_t badBits = 0;                    // every bit position that came back wrong at least once
  uint8_t firstSent = 0, firstGot = 0;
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

// Compares what the chip really holds against what I asked for
String checkSettings() {
  // join the 3 frequency registers into one number
  uint32_t frf = ((uint32_t)readReg(0x06) << 16) | ((uint32_t)readReg(0x07) << 8) | readReg(0x08);
  uint8_t mc1 = readReg(0x1D);   // bandwidth and coding rate live here
  uint8_t mc2 = readReg(0x1E);   // spreading factor and CRC live here
  uint32_t wantFrf = (uint32_t)((LORA_FREQ * 524288.0) / 32E6);  // expected number for LORA_FREQ (433 MHz = 0x6C4000)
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

// Starts (or restarts) the whole radio from scratch. Returns "" if all good, or the reason it failed.
// Used at startup AND when the heartbeat finds the radio has stopped answering.
String startRadio() {
  radioOk = false;

  // Reset the chip by hand so it always starts clean
  pinMode(LORA_SS, OUTPUT);
  digitalWrite(LORA_SS, HIGH);
  pinMode(LORA_RST, OUTPUT);
  digitalWrite(LORA_RST, LOW);
  delay(10);
  digitalWrite(LORA_RST, HIGH);
  delay(20);

  // Step 1: start SPI and check the chip is answering.
  // There is NO MISO/MOSI swap fallback on purpose. With straight wiring, swapping the pins makes the
  // ESP32 drive the same wire the radio is also driving (two outputs on one line). A failure here means
  // a wiring or power problem, so report it and fix the wire.
  SPI.end();                                          // safe even if SPI was not started yet
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_SS);
  String bad = checkVersion();
  if (bad.length()) return bad;

  // Step 1b: do writes reach the chip? (reads can work while MOSI is bad)
  bad = checkWrite();
  if (bad.length()) return bad;

  // Step 2: start the LoRa library (SPI is already running, so it keeps our pins)
  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);
  LoRa.setSPIFrequency(SPI_HZ);
  if (!LoRa.begin(LORA_FREQ)) return "LoRa.begin() returned false";

  // Same settings as the hiker. If one is different, they can't hear each other.
  // The RA-02 transmits through the PA_BOOST pin, which is what LoRa.setTxPower() uses by default (2-17 dBm).
  LoRa.setTxPower(TX_POWER);
  LoRa.setSpreadingFactor(LORA_SF);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.enableCrc();

  // Step 3: check the settings really reached the chip
  bad = checkSettings();
  if (bad.length()) return bad;

  LoRa.receive();              // start listening
  radioOk = true;
  return "";
}

// ---------- helpers ----------

// Gets one comma-separated field from a line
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

// Counts a character in a line. I use it to count commas to check the line format.
int countChar(const String& s, char ch) {
  int n = 0;
  for (unsigned i = 0; i < s.length(); i++) if (s[i] == ch) n++;
  return n;
}

// True only if every character is normal readable text.
// This blocks the garbage packets (like the zeros) from reaching the bridge.
bool isPrintable(const String& s) {
  for (unsigned i = 0; i < s.length(); i++) {
    if (s[i] < 32 || s[i] > 126) return false;
  }
  return true;
}

// ---------- relay ----------

// Looks up whether this key was successfully relayed within DUP_WINDOW_MS.
bool alreadySeen(const String& key) {
  for (int i = 0; i < SEEN_SIZE; i++) {
    if (seenKey[i].length() && seenKey[i] == key && millis() - seenAt[i] < DUP_WINDOW_MS) return true;
  }
  return false;
}

// Remembers a key only after its packet's TX-done flag is observed.
void rememberSeen(const String& key) {
  seenKey[seenNext] = key;
  seenAt[seenNext] = millis();
  seenNext = (seenNext + 1) % SEEN_SIZE;
}

bool alreadyQueued(const String& key) {
  for (int i = 0; i < QUEUE_SIZE; i++) {
    if (queueSlots[i].used && queueSlots[i].key == key) return true;
  }
  return false;
}

void logRelayTxFailure(const char* reason) {
  unsigned long now = millis();
  if (!txFailureLogPrinted || now - lastTxFailureLogAt >= TX_FAILURE_LOG_INTERVAL_MS) {
    Serial.print("# relay TX ");
    Serial.print(reason);
    Serial.println("; keeping packet queued");
    lastTxFailureLogAt = now;
    txFailureLogPrinted = true;
  }
}

// True while the chip is hearing another LoRa signal (RegModemStat 0x18: bit 0 signal detected,
// bit 1 signal synchronized, bit 2 receiving a packet). Only meaningful while the radio is in receive mode,
// which it is between packets because handleRadio() keeps calling parsePacket().
bool channelBusy() {
  return (readReg(0x18) & 0x06) != 0;   // 0x06 = synchronized or receiving. Bit 0 (signal detected) also fires on noise and made the node wait the full busy time almost every time.
}

// Polls TX-done while leaving the queued packet intact until transmission completes.
void serviceRadioTx() {
  if (!loraTxInProgress) return;
  if ((readReg(0x12) & 0x08) == 0) {                        // IRQ_TX_DONE_MASK not set yet
    if (millis() - txStartedAt < RELAY_TX_TIMEOUT_MS) return;
    logRelayTxFailure("timeout, restarting radio");
    loraTxInProgress = false;
    activeQueueSlot = -1;
    activeTxPacket = "";
    radioOk = false;                                        // heartbeat() restarts the radio
    return;
  }
  writeReg(0x12, 0x08);  // clear only TX-done
  LoRa.receive();
  loraTxInProgress = false;
  if (activeQueueSlot >= 0 && activeQueueSlot < QUEUE_SIZE && queueSlots[activeQueueSlot].used) {
    Pending& q = queueSlots[activeQueueSlot];
    rememberSeen(q.key);
    if (q.isUplink) relayedUp++; else relayedDown++;
    Serial.print(q.isUplink ? "# relayed UP: " : "# relayed DOWN: ");
    Serial.println(activeTxPacket);
    q.used = false;
    q.line = "";
    q.key = "";
  }
  activeQueueSlot = -1;
  activeTxPacket = "";
}

// Puts a packet in the waiting list
void enqueue(const String& line, const String& key, bool isUplink, int rssi) {
  for (int i = 0; i < QUEUE_SIZE; i++) {
    if (!queueSlots[i].used) {
      queueSlots[i].used = true;
      queueSlots[i].isUplink = isUplink;
      queueSlots[i].line = line;
      queueSlots[i].key = key;
      queueSlots[i].rssi = rssi;
      queueSlots[i].rxAt = millis();
      queueSlots[i].dueAt = isUplink ? millis() + RELAY_UP_DELAY_MS + random(0, RELAY_UP_JITTER_MS + 1)
                                     : millis() + RELAY_DELAY_MS + random(0, RELAY_JITTER_MS + 1);
      return;
    }
  }
  Serial.println("# relay queue full, packet dropped");
}

// Sends one waiting packet when its delay is over. One packet per call, so the loop stays quick.
void serviceQueue() {
  if (loraTxInProgress) {
    serviceRadioTx();
    return;
  }
  for (int i = 0; i < QUEUE_SIZE; i++) {
    if (!queueSlots[i].used) continue;
    if (millis() - queueSlots[i].rxAt >= MAX_QUEUE_AGE_MS) {
      Serial.println("# relay packet expired, dropped without marking seen");
      queueSlots[i].used = false;
      queueSlots[i].line = "";
      queueSlots[i].key = "";
      continue;
    }
    if ((long)(millis() - queueSlots[i].dueAt) < 0) continue;                         // not time yet
    if (!radioOk) {
      logRelayTxFailure("not sent because radio is not OK");
      return;
    }
    if (channelBusy() && millis() - queueSlots[i].dueAt < BUSY_WAIT_MAX_MS) continue; // someone else is sending, try again next loop

    Pending q = queueSlots[i];
    String out;
    if (q.isUplink) {
      // heard:  U,node,seq,lat,lon,acc,sats,batt,flags,DIRECT
      // sent:   U,node,seq,lat,lon,acc,sats,batt,flags,CHECKPOINT_RELAY,CHK,checkpoint_rssi,hop_delay_ms
      unsigned long hop = millis() - q.rxAt;              // time I held the packet before sending it
      out = q.line.substring(0, q.line.length() - strlen(",DIRECT"));
      out += ",CHECKPOINT_RELAY,";
      out += CHECKPOINT_ID;
      out += ",";
      out += String(q.rssi);
      out += ",";
      out += String(hop);
    } else {
      out = q.line;                                       // downlink is repeated exactly as it is
    }

    if (LoRa.beginPacket() == 0) {
      LoRa.receive();
      logRelayTxFailure("start failed");
      return;
    }
    LoRa.print(out);
    if (LoRa.endPacket(true) == 0) {  // start async TX; loop continues checking TX-done
      LoRa.receive();
      logRelayTxFailure("start failed");
      return;
    }
    loraTxInProgress = true;
    txStartedAt = millis();
    activeQueueSlot = i;
    activeTxPacket = out;
    Serial.println("# relay TX started: " + activeTxPacket);
    return;
  }
}

// Listens for packets and decides what to repeat
void handleRadio() {
  if (!radioOk || loraTxInProgress) return;
  int size = LoRa.parsePacket();
  if (!size) return;

  String p = "";
  while (LoRa.available()) p += (char)LoRa.read();
  int rssi = LoRa.packetRssi();

  if (!isPrintable(p)) {                                   // garbage from a bad wire or noise
    Serial.printf("# bad packet ignored (len=%d rssi=%d)\n", size, rssi);
    return;
  }

  // 1) uplink straight from a hiker: U,... 9 commas, ends with DIRECT
  if (p.startsWith("U,") && p.endsWith(",DIRECT") && countChar(p, ',') == 9) {
    String key = "U," + getField(p, 1) + "," + getField(p, 2);   // node + sequence
    if (alreadySeen(key)) {
      Serial.println("# uplink heard again, not repeated: " + key);
    } else if (alreadyQueued(key)) {
      Serial.println("# uplink already queued, not repeated: " + key);
    } else {
      Serial.printf("# heard hiker uplink (rssi=%d): %s\n", rssi, p.c_str());
      enqueue(p, key, true, rssi);
    }
    return;
  }

  // 2) downlink from the base: D,node,seq,TYPE (3 commas, TYPE not empty)
  if (p.startsWith("D,") && countChar(p, ',') == 3 && getField(p, 3).length() > 0) {
    if (alreadySeen(p)) {
      Serial.println("# downlink heard again, not repeated: " + p);
    } else if (alreadyQueued(p)) {
      Serial.println("# downlink already queued, not repeated: " + p);
    } else {
      Serial.printf("# heard base downlink (rssi=%d): %s\n", rssi, p.c_str());
      enqueue(p, p, false, rssi);
    }
    return;
  }

  // 3) anything else (for example another checkpoint's relay) is never repeated, so packets cannot loop
  Serial.printf("# packet ignored (len=%d rssi=%d)\n", size, rssi);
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
  if (HEARTBEAT_MS == 0 || loraTxInProgress) return;  // turned off or TX in progress
  if (millis() - lastBeat < HEARTBEAT_MS) return;     // not time yet
  lastBeat = millis();

  // Decide if the radio needs a restart. Four things can go wrong with bad wiring or weak power:
  //  1) it never started or already failed   2) it stopped answering (version not 0x12)
  //  3) it answers but forgot my settings (a power dip resets the chip to its defaults, version still reads 0x12)
  //  4) it answers but is not listening any more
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
        Serial.printf("# WARNING: SPI flaky (%d/5 reads OK, last bad 0x%02X) - check MISO/MOSI/SCK/NSS wires\n",
                      good, lastBad);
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
    radioOk = false;                                  // block sending until the restart succeeds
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
      if (!readyAnnounced) { Serial.println("# CHECKPOINT ready"); readyAnnounced = true; }
    }
    return;
  }

  failStreak = 0;
  Serial.printf("# listening... radio OK (relayed up=%lu down=%lu)\n", relayedUp, relayedDown);
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  delay(1000);                 // wait for the serial monitor

  for (int i = 0; i < QUEUE_SIZE; i++) queueSlots[i].used = false;

  // Try the radio start up to 3 times, in case the first power-up was bad
  String bad = "";
  for (int attempt = 1; attempt <= 3; attempt++) {
    bad = startRadio();
    if (!bad.length()) break;
    Serial.printf("# radio start attempt %d failed: %s\n", attempt, bad.c_str());
    delay(500);
  }
  if (bad.length()) {
    // Do NOT hang here. Nothing is transmitted, the LED blinks fast, and the heartbeat keeps retrying.
    Serial.println("# RADIO NOT READY: " + bad);
    Serial.println("# continuing without radio, will keep retrying. Check wiring and 3V3.");
  }

  if (radioOk) {
    Serial.printf("# INIT OK (version 0x12, 433 MHz, SF%d, 125 kHz, CR 4/5, CRC on)\n", LORA_SF);
    Serial.println("# CHECKPOINT ready (id " CHECKPOINT_ID ")");
    readyAnnounced = true;
  }
}

void loop() {
  handleRadio();     // 1) any packet to repeat?
  serviceQueue();    // 2) poll TX-done or start a waiting relay
  heartbeat();       // 3) say "still alive" and check the chip
  ledWarn();         // 4) blink fast while the radio is down
}

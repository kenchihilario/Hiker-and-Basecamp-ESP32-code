// SF9 PROFILE: uplink about 0.3 s on air, relayed uplink about 0.45 s, ACK about 0.15 s. Report every 9 to 10 s.
// All three nodes must use the same LORA_SF. Flash all three.
#include <Arduino.h>   // basic Arduino stuff
#include <SPI.h>       // SPI to talk to the radio chip
#include <LoRa.h>      // LoRa library

// RA-02 (SX1278) module. Same wires as the hiker, since both boards are built the same way.
// The RA-02 is 3.3 V ONLY. Never power it from 5 V.
#define LORA_SCK  18
#define LORA_MISO 19
#define LORA_MOSI 23
#define LORA_SS   5
#define LORA_RST  27
#define LORA_DIO0 26
// The SX1278 only works in the low bands (RA-02: 410-525 MHz). 915 MHz will NOT work on this chip.
#define LORA_FREQ 433E6  // must match the hiker
#define LORA_SF   9       // spreading factor. MUST be the same on hiker, base and checkpoint. 9 = faster (uplink about 0.3 s). 10 = about +3 dB range, about 2x airtime.
#define TX_POWER  17     // 17 dBm = highest normal PA_BOOST level (above 17 turns on the +20 dBm mode). Does not have to match the other nodes
#define LED_PIN   2      // onboard LED, blinks on init failure

// Safety guard: the LoRa library switches to the +20 dBm high-power mode above 17 dBm.
// That mode draws much more current and is not meant for continuous use, so refuse to compile it by accident.
static_assert(TX_POWER <= 17, "TX_POWER above 17 dBm turns on the +20 dBm mode, keep it at 17 or lower");

// Slow SPI on purpose. Breadboard jumper wires pick up noise at 1 MHz and MISO then reads as 0x00 or 0xFF.
// A LoRa packet is ~60 bytes, so 250 kHz is still plenty fast.
#define SPI_HZ 250000

// If the radio keeps failing to restart (bad wire, power dips), reboot the whole ESP32 after this many tries in a row
#define MAX_FAILS_BEFORE_REBOOT 12

#define DOWNLINK_BUSY_WAIT_MS 300   // before sending a reply, wait up to this long if another node is on the air
#define HEARTBEAT_MS 5000   // print a "still alive" line every 5 s. Set to 0 to turn it off.

String serialLine = "";     // collects characters from the PC until I get a full line
unsigned long lastBeat = 0; // time of the last heartbeat line
unsigned long restarts = 0; // how many times the radio had to be restarted while running
bool radioOk = false;       // true only while the radio passed its last health check. No sending when false.
int failStreak = 0;         // failed radio restarts in a row
bool readyAnnounced = false; // "# BASE ready" is printed once, as soon as the radio first works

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

// True while the chip is hearing another LoRa signal (RegModemStat 0x18: bit 0 signal detected,
// bit 1 signal synchronized, bit 2 receiving a packet). Only meaningful while the radio is in receive mode.
bool channelBusy() {
  return (readReg(0x18) & 0x06) != 0;   // 0x06 = synchronized or receiving. Bit 0 (signal detected) also fires on noise and made the node wait the full busy time almost every time.
}

void handleRadio();   // defined further down, needed here so a waiting reply can still read incoming packets

// Sends a D line from the PC out over the air to the hiker
void sendDownlink(const String& line) {
  if (!radioOk) {                                    // radio failed its last health check: do not transmit
    Serial.println("# downlink NOT sent: radio not OK");
    return;
  }
  // If another node is sending right now, wait a little (max DOWNLINK_BUSY_WAIT_MS) so the two packets do not collide.
  // Incoming packets are still read while waiting. After that the reply is sent anyway.
  unsigned long waitStart = millis();
  while (channelBusy() && millis() - waitStart < DOWNLINK_BUSY_WAIT_MS) {
    handleRadio();
    delay(10);
  }
  delay(random(0, 100));     // small random wait, so base and checkpoint do not always start together

  LoRa.beginPacket();
  LoRa.print(line);
  LoRa.endPacket();          // transmit
  LoRa.receive();            // go back to listening for uplinks
  Serial.print("# downlink sent: ");
  Serial.println(line);      // bridge can see what was sent
}

// Checks a line from the PC. Only a proper D line is allowed to go to the hiker.
void processSerialLine(String line) {
  line.trim();               // remove spaces and newline leftovers
  if (line.length() == 0) return;
  // expected from the bridge: D,node,seq,TYPE (3 commas and a TYPE that is not empty)
  if (line.startsWith("D,") && countChar(line, ',') == 3 && getField(line, 3).length() > 0) {
    sendDownlink(line);
  } else {
    Serial.println("# serial line ignored (not a valid D line)");
  }
}

// Reads characters from the PC (USB) and builds a full line before using it
void handleSerialInput() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;                 // ignore Windows carriage return
    if (c == '\n') {                         // end of line, so the line is complete
      processSerialLine(serialLine);
      serialLine = "";                       // start fresh for the next line
    } else if (serialLine.length() < 80) {
      serialLine += c;                       // keep collecting
    } else {
      serialLine = "";                       // line is too long, so I drop it
    }
  }
}

// Index of the n-th comma in a line (n = 1 is the first comma). Returns -1 if there are fewer commas.
int nthComma(const String& s, int n) {
  int idx = -1;
  for (int i = 0; i < n; i++) {
    idx = s.indexOf(',', idx + 1);
    if (idx < 0) return -1;
  }
  return idx;
}

// True if the text is a whole number like 85 or -92 (used to check the checkpoint numbers)
bool isIntText(const String& s) {
  if (s.length() == 0) return false;
  unsigned i = (s[0] == '-') ? 1 : 0;
  if (i >= s.length()) return false;
  for (; i < s.length(); i++) if (s[i] < '0' || s[i] > '9') return false;
  return true;
}

// Checks if a LoRa packet arrived and prints it for the bridge.
// Two kinds of uplink are accepted:
//   direct  (9 commas):   U,node,seq,lat,lon,acc,sats,batt,flags,DIRECT
//   relayed (12 commas):  U,node,seq,lat,lon,acc,sats,batt,flags,CHECKPOINT_RELAY,checkpoint_id,checkpoint_rssi,hop_delay_ms
// The line for the bridge always gets the base's own rssi and snr right after the path:
//   U,...,flags,DIRECT,rssi,snr
//   U,...,flags,CHECKPOINT_RELAY,rssi,snr,checkpoint_id,checkpoint_rssi,hop_delay_ms
void handleRadio() {
  if (!radioOk) return;                      // radio is down, nothing to read
  int size = LoRa.parsePacket();
  if (!size) return;                         // nothing arrived, leave

  String p = "";
  while (LoRa.available()) p += (char)LoRa.read();  // read the whole packet
  int rssi = LoRa.packetRssi();              // signal strength
  float snr = LoRa.packetSnr();              // signal quality vs noise

  int commas = countChar(p, ',');
  bool isU = p.startsWith("U,") && isPrintable(p);
  bool direct = isU && commas == 9 && p.endsWith(",DIRECT");
  bool relayed = isU && commas == 12 && getField(p, 9) == "CHECKPOINT_RELAY" &&
                 getField(p, 10).length() > 0 && isIntText(getField(p, 11)) && isIntText(getField(p, 12));

  if (direct) {
    // add rssi and snr at the end, because the bridge expects them from the base
    Serial.print(p);
    Serial.print(",");
    Serial.print(rssi);
    Serial.print(",");
    Serial.println(snr, 1);
  } else if (relayed) {
    // keep fields 0 to 9 (up to and including CHECKPOINT_RELAY), then rssi, snr, and the checkpoint fields
    Serial.print(p.substring(0, nthComma(p, 10)));
    Serial.print(",");
    Serial.print(rssi);
    Serial.print(",");
    Serial.print(snr, 1);
    Serial.print(",");
    Serial.print(getField(p, 10));
    Serial.print(",");
    Serial.print(getField(p, 11));
    Serial.print(",");
    Serial.println(getField(p, 12));
  } else {
    // I print the length and rssi so I can see if junk is coming from a bad wire
    Serial.printf("# bad packet ignored (len=%d rssi=%d)\n", size, rssi);
  }
}

// Fast LED blink while the radio is down, so a bad wire is easy to notice without a PC. Does not block.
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
  if (HEARTBEAT_MS == 0) return;                      // turned off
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
      if (!readyAnnounced) { Serial.println("# BASE ready"); readyAnnounced = true; }
    }
    return;
  }

  failStreak = 0;
  Serial.println("# listening... radio OK");
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  delay(1000);                 // wait for the serial monitor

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
    Serial.println("# BASE ready");   // the bridge looks for this text, so I keep it the same
    readyAnnounced = true;
  }
}

void loop() {
  handleRadio();         // 1) any radio packets from the hiker?
  handleSerialInput();   // 2) any D line from the PC to send to the hiker?
  heartbeat();           // 3) say "still alive" and check the chip
  ledWarn();             // 4) blink fast while the radio is down
}

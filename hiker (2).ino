#include <Arduino.h>          // basic Arduino stuff
#include <SPI.h>              // SPI to talk to the radio chip
#include <LoRa.h>             // LoRa library
#include "BluetoothSerial.h"  // Bluetooth link to the phone

// ---------------------------------------------------------------
// HIKER node
//   phone --(Bluetooth)--> this ESP32 --(LoRa)--> base station
//   base station --(LoRa D line)--> this ESP32 --(Bluetooth)--> phone
// ---------------------------------------------------------------

// Same wires as the base, since both boards are built the same way
#define LORA_SCK  18
#define LORA_MISO 19
#define LORA_MOSI 23
#define LORA_SS   5
#define LORA_RST  27
#define LORA_DIO0 26
#define LORA_FREQ 915E6  // must match the base
#define TX_POWER  2      // BENCH TEST value (lowest the library allows). Use 14 for real range. Can differ from the base
#define LED_PIN   2      // onboard LED: blinks on init failure, lights up while transmitting

// Slow SPI on purpose (same as the base). Breadboard jumper wires pick up noise at 1 MHz and MISO then
// reads as 0x00 or 0xFF. A LoRa packet is ~60 bytes, so 250 kHz is still plenty fast.
#define SPI_HZ 250000

// If the radio keeps failing to restart (bad wire, power dips), reboot the whole ESP32 after this many tries in a row
#define MAX_FAILS_BEFORE_REBOOT 12

// Safety guard: the LoRa library switches to the +20 dBm high-power mode above 17 dBm.
// That mode draws much more current and is not meant for continuous use, so refuse to compile it by accident.
static_assert(TX_POWER <= 17, "TX_POWER above 17 dBm turns on the +20 dBm mode, keep it at 17 or lower");

#define BT_NAME        "TrailHike"
#define TX_INTERVAL_MS 5000   // send the newest GPS fix over LoRa at most this often
#define MIN_TX_GAP_MS  1500   // even when a flag changes (SOS etc.), wait at least this long between sends
#define GPS_STALE_MS   15000  // heartbeat warns if the phone sent no fix for this long
#define HEARTBEAT_MS   5000   // print a "still alive" line every 5 s. Set to 0 to turn it off.

BluetoothSerial SerialBT;
String usbBuf = "";                 // characters from the PC, until a full line
String btBuf  = "";                 // characters from the phone, until a full line
volatile bool confirmPending = false;   // true while a phone is waiting for pairing approval

String lastGps = "";                // newest valid GPS line from the phone
String lastFlags = "";              // flags field of the previous fix, to spot changes
String myNode = "";                 // node id, taken from the phone's GPS lines
bool gpsNew = false;                // a fix arrived that was not sent over LoRa yet
bool urgentTx = false;              // flags changed, send sooner
bool sentOnce = false;
unsigned long lastGpsMs = 0;        // when the last valid fix arrived
unsigned long lastTxMs = 0;         // time of the last LoRa uplink
unsigned long lastBeat = 0;         // time of the last heartbeat line
unsigned long txCount = 0;          // uplinks sent
uint16_t uplinkSeq = 1;             // sequence number of the next uplink (1 to 65535, then 0). The dashboard uses it to spot duplicates
unsigned long dlCount = 0;          // downlinks received for this hiker
bool radioOk = false;               // true only while the radio passed its last health check. No sending when false.
unsigned long restarts = 0;         // how many times the radio had to be restarted while running
int failStreak = 0;                 // failed radio restarts in a row

// ---------- radio health (same as the base) ----------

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

// A good SX1276 says 0x12 every time. Anything else means a wiring problem.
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
// and reads them back. A failure here means the writes are not reaching the chip: the MOSI line.
String checkWrite() {
  const uint8_t patterns[] = {0x55, 0xAA, 0xFF, 0x00, 0x0F, 0xF0};
  const int n = sizeof(patterns);
  int fails = 0;
  uint8_t badBits = 0;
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
  uint32_t wantFrf = (uint32_t)((915E6 * 524288.0) / 32E6);  // expected number for 915 MHz
  if (abs((long)frf - (long)wantFrf) > 2) {
    char msg[130];
    snprintf(msg, sizeof(msg), "frequency register is 0x%06lX, expected 0x%06lX for 915 MHz (0x6C8000 = chip default, so my writes did not land)",
             (unsigned long)frf, (unsigned long)wantFrf);
    return String(msg);
  }
  if ((mc2 >> 4) != 9) return "spreading factor is not 9";
  if ((mc1 >> 4) != 7) return "bandwidth is not 125 kHz";
  if (((mc1 >> 1) & 7) != 1) return "coding rate is not 4/5";
  if (!(mc2 & 0x04)) return "CRC is not enabled";
  return "";
}

// Starts (or restarts) the whole radio from scratch. Returns "" if all good, or the reason it failed.
// Used at startup AND when the heartbeat finds the radio has stopped answering.
// radioOk is only true when this returns "", and nothing is transmitted while it is false.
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

  // Step 1: start SPI and check the chip is answering (no MISO/MOSI swap fallback on purpose)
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

  // Same settings as the base. If one is different, they can't hear each other.
  LoRa.setTxPower(TX_POWER);
  LoRa.setSpreadingFactor(9);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.enableCrc();

  // Step 3: check the settings really reached the chip
  bad = checkSettings();
  if (bad.length()) return bad;

  LoRa.receive();              // start listening for downlinks
  radioOk = true;
  return "";
}

// ---------- helpers (same as the base) ----------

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
bool isPrintable(const String& s) {
  for (unsigned i = 0; i < s.length(); i++) {
    if (s[i] < 32 || s[i] > 126) return false;
  }
  return true;
}

// ---------- Bluetooth pairing approval (Secure Simple Pairing, numeric comparison) ----------
// When a phone tries to pair, it shows a 6-digit code. The same code prints here.
// Type y (accept) or n (reject) in Serial Monitor to approve or refuse the pairing.

void onConfirmRequest(uint32_t code) {
  Serial.printf("PAIRING REQUEST - code %06lu. Does the phone show the same code? Type y or n:\n",
                (unsigned long)code);
  confirmPending = true;
}

void onAuthComplete(bool success) {
  Serial.println(success ? "Pairing OK" : "Pairing FAILED");
  confirmPending = false;
}

// ---------- uplink: phone GPS line -> LoRa ----------

// A good GPS line from the phone looks like:
// GPS,node,lat,lon,accuracy_m,satellites,battery_pct,quality,flags   (8 commas)
// It must have a lat and lon, and no stray characters, or the base will throw it away.
bool validGps(const String& line) {
  if (!line.startsWith("GPS,")) return false;
  if (countChar(line, ',') != 8) return false;
  if (line.length() > 100) return false;
  if (!isPrintable(line)) return false;
  if (getField(line, 1).length() == 0) return false;   // node
  if (getField(line, 2).length() == 0) return false;   // lat
  if (getField(line, 3).length() == 0) return false;   // lon
  return true;
}

// Called for every GPS line from the phone (or typed in the Serial Monitor for bench tests)
void handleGps(const String& line) {
  if (!validGps(line)) {
    Serial.println("# GPS line ignored (bad format): " + line);
    return;
  }
  String f = getField(line, 8);   // 5 digits: linkLost lowBatt emergency turnBack testMode
  if (lastFlags.length() && f != lastFlags) urgentTx = true;   // a flag changed, don't wait the full interval
  lastFlags = f;

  myNode = getField(line, 1);
  lastGps = line;
  lastGpsMs = millis();
  gpsNew = true;

  String names = "";
  if (f.length() >= 5) {
    if (f[0] == '1') names += "LINK_LOST ";
    if (f[1] == '1') names += "LOW_BATTERY ";
    if (f[2] == '1') names += "EMERGENCY ";
    if (f[3] == '1') names += "TURN_BACK ";
    names += (f[4] == '1') ? "[TEST MODE]" : "[LIVE MODE]";
  }
  Serial.println("# GPS from phone: node " + myNode + "  " + getField(line, 2) + ", " + getField(line, 3) +
                 "  acc " + getField(line, 4) + " m  sats " + getField(line, 5) +
                 "  batt " + getField(line, 6) + "%  q " + getField(line, 7) + "  " + names);
}

// Sends the newest fix to the base. The base and the dashboard bridge want:
// U,node,sequence,lat,lon,accuracy_m,satellites,battery_pct,flags,DIRECT   (9 commas)
// It is built from the phone's line: a sequence number is added after the node, and the
// phone's "quality" field (field 7) is left out because the dashboard format has no place for it.
void sendUplink() {
  if (!radioOk) {                                       // radio failed its last health check: do not transmit
    Serial.println("# uplink skipped: radio not OK");
    return;
  }
  String pkt = "U," + getField(lastGps, 1) + "," + String((unsigned int)uplinkSeq) + "," +
               getField(lastGps, 2) + "," + getField(lastGps, 3) + "," + getField(lastGps, 4) + "," +
               getField(lastGps, 5) + "," + getField(lastGps, 6) + "," + getField(lastGps, 8) + ",DIRECT";
  digitalWrite(LED_PIN, HIGH);
  LoRa.beginPacket();
  LoRa.print(pkt);
  LoRa.endPacket();          // transmit (takes about 0.35 s at SF9)
  LoRa.receive();            // go back to listening for downlinks
  digitalWrite(LED_PIN, LOW);
  txCount++;
  uplinkSeq++;               // uint16_t wraps from 65535 to 0 by itself
  Serial.print("# uplink sent: ");
  Serial.println(pkt);
}

// Decides if it is time to send the newest fix
void handleUplinkTimer() {
  if (!gpsNew) return;                                  // nothing new to send
  unsigned long gap = millis() - lastTxMs;
  bool due = !sentOnce || gap >= TX_INTERVAL_MS;        // first fix goes out right away
  if (urgentTx && gap >= MIN_TX_GAP_MS) due = true;     // flag change goes out sooner
  if (!due) return;
  if (!radioOk) return;                                 // keep the fix, try again once the radio is back
  sendUplink();
  sentOnce = true;
  gpsNew = false;
  urgentTx = false;
  lastTxMs = millis();
}

// ---------- downlink: base D line -> phone ----------

// Checks if a LoRa packet arrived. Only a proper D line for this hiker goes to the phone.
void handleRadio() {
  if (!radioOk) return;                      // radio is down, nothing to read
  int size = LoRa.parsePacket();
  if (!size) return;                         // nothing arrived, leave

  String p = "";
  while (LoRa.available()) p += (char)LoRa.read();  // read the whole packet
  int rssi = LoRa.packetRssi();              // signal strength
  float snr = LoRa.packetSnr();              // signal quality vs noise

  // expected from the base: D,node,seq,TYPE (3 commas, readable text, TYPE not empty)
  bool ok = p.startsWith("D,") && countChar(p, ',') == 3 &&
            getField(p, 3).length() > 0 && isPrintable(p);
  if (!ok) {
    Serial.printf("# bad packet ignored (len=%d rssi=%d)\n", size, rssi);
    return;
  }

  // if I already know my node id, ignore downlinks meant for another hiker
  if (myNode.length() && getField(p, 1) != myNode) {
    Serial.println("# downlink for another node ignored: " + p);
    return;
  }

  dlCount++;
  Serial.print("# downlink received: ");
  Serial.print(p);
  Serial.printf("  (rssi=%d snr=%.1f)\n", rssi, snr);

  if (SerialBT.hasClient()) {
    SerialBT.println(p);                     // pass the D line to the phone as is
  } else {
    Serial.println("# phone not connected, downlink not delivered");
  }
}

// ---------- lines from the phone (Bluetooth) or the PC (USB) ----------

void handleLine(String line, Stream &out) {
  line.trim();
  if (line.length() == 0) return;
  if (line == "PING") {
    out.println("PONG");
  } else if (line.startsWith("GPS,")) {
    handleGps(line);
  } else {
    Serial.println("# line ignored: " + line);
  }
}

void readFrom(Stream &s, String &buf) {
  while (s.available()) {
    char c = s.read();
    if (c == '\r') continue;                 // ignore Windows carriage return
    if (c == '\n') {                         // end of line, so the line is complete
      handleLine(buf, s);
      buf = "";
    } else if (buf.length() < 120) {
      buf += c;                              // keep collecting
    } else {
      buf = "";                              // line is too long, so I drop it
    }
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
      if (readReg(0x01) != 0x85) {                    // 0x85 = LoRa mode, continuous receive
        Serial.println("# radio was not listening, back to receive mode");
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
    }
    return;
  }

  failStreak = 0;
  Serial.print("# alive | radio OK | phone ");
  Serial.print(SerialBT.hasClient() ? "connected" : "NOT connected");
  if (lastGpsMs == 0) {
    Serial.print(" | no GPS yet");
  } else if (millis() - lastGpsMs > GPS_STALE_MS) {
    Serial.printf(" | GPS STALE (%lu s old)", (millis() - lastGpsMs) / 1000);
  } else {
    Serial.printf(" | GPS %lu s old", (millis() - lastGpsMs) / 1000);
  }
  Serial.printf(" | uplinks %lu | downlinks %lu | restarts %lu\n", txCount, dlCount, restarts);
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
    // Do NOT hang here. Keep running (Bluetooth and the USB console stay alive), nothing is transmitted,
    // the LED blinks fast, and the heartbeat keeps retrying the radio every few seconds.
    Serial.println("# RADIO NOT READY: " + bad);
    Serial.println("# continuing without radio, will keep retrying. Check wiring and 3V3.");
  }

  // Bluetooth for the phone
  SerialBT.enableSSP();                       // must be called before begin()
  SerialBT.onConfirmRequest(onConfirmRequest);
  SerialBT.onAuthComplete(onAuthComplete);
  SerialBT.begin(BT_NAME);

  if (radioOk) Serial.println("# INIT OK (version 0x12, 915 MHz, SF9, 125 kHz, CR 4/5, CRC on)");
  Serial.println("# HIKER ready, waiting for phone (Bluetooth name: " BT_NAME ")");
}

void loop() {
  handleRadio();           // 1) any D line from the base?
  handleUplinkTimer();     // 2) is it time to send the newest GPS fix to the base?

  if (confirmPending) {
    // While a pairing is waiting, Serial input is the y/n answer, not a command line.
    if (Serial.available()) {
      int c = Serial.read();
      if (c == 'y' || c == 'Y') { SerialBT.confirmReply(true);  confirmPending = false; }
      else if (c == 'n' || c == 'N') { SerialBT.confirmReply(false); confirmPending = false; }
    }
  } else {
    readFrom(Serial, usbBuf);   // 3) lines typed on the PC (bench tests)
  }
  readFrom(SerialBT, btBuf);    // 4) lines from the phone

  heartbeat();             // 5) say "still alive" and check the chip
  ledWarn();               // 6) blink fast while the radio is down
}

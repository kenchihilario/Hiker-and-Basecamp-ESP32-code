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

// ---------- radio health (same as the base) ----------

// Reads one register from the LoRa chip
uint8_t readReg(uint8_t reg) {
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0)); // slow 1 MHz
  digitalWrite(LORA_SS, LOW);     // select the chip
  SPI.transfer(reg & 0x7F);       // register address, "read" mode
  uint8_t v = SPI.transfer(0x00); // dummy byte, chip sends the value back
  digitalWrite(LORA_SS, HIGH);    // release the chip
  SPI.endTransaction();
  return v;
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

// A good SX1276 says 0x12 when I read the version. Anything else means a wiring problem.
String checkVersion() {
  uint8_t v = readReg(0x42);
  if (v == 0x12) return "";
  char msg[80];
  if (v == 0x00)      snprintf(msg, sizeof(msg), "version 0x00 (MISO stuck low, or no 3V3/GND, or NSS wire)");
  else if (v == 0xFF) snprintf(msg, sizeof(msg), "version 0xFF (MISO open, or NSS wire, or no power)");
  else                snprintf(msg, sizeof(msg), "version 0x%02X (expect 0x12, check SPI wires)", v);
  return String(msg);
}

// Compares what the chip really holds against what I asked for
String checkSettings() {
  // join the 3 frequency registers into one number
  uint32_t frf = ((uint32_t)readReg(0x06) << 16) | ((uint32_t)readReg(0x07) << 8) | readReg(0x08);
  uint8_t mc1 = readReg(0x1D);   // bandwidth and coding rate live here
  uint8_t mc2 = readReg(0x1E);   // spreading factor and CRC live here
  uint32_t wantFrf = (uint32_t)((915E6 * 524288.0) / 32E6);  // expected number for 915 MHz
  if (abs((long)frf - (long)wantFrf) > 2) return "frequency register does not match 915 MHz";
  if ((mc2 >> 4) != 9) return "spreading factor is not 9";
  if ((mc1 >> 4) != 7) return "bandwidth is not 125 kHz";
  if (((mc1 >> 1) & 7) != 1) return "coding rate is not 4/5";
  if (!(mc2 & 0x04)) return "CRC is not enabled";
  return "";
}

// Stuck here on purpose when startup fails, so I notice it
void initFailed(const String& why) {
  while (true) {
    Serial.print("# INIT FAILED: ");
    Serial.println(why);
    blinkLed(5);
    delay(500);
  }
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
  sendUplink();
  sentOnce = true;
  gpsNew = false;
  urgentTx = false;
  lastTxMs = millis();
}

// ---------- downlink: base D line -> phone ----------

// Checks if a LoRa packet arrived. Only a proper D line for this hiker goes to the phone.
void handleRadio() {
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

// Prints "still alive" every few seconds and also checks the chip is still answering
void heartbeat() {
  if (HEARTBEAT_MS == 0) return;                      // turned off
  if (millis() - lastBeat < HEARTBEAT_MS) return;     // not time yet
  lastBeat = millis();

  String bad = checkVersion();
  if (bad.length()) {
    Serial.print("# RADIO LOST: ");
    Serial.println(bad);
    return;
  }

  Serial.print("# alive | radio OK | phone ");
  Serial.print(SerialBT.hasClient() ? "connected" : "NOT connected");
  if (lastGpsMs == 0) {
    Serial.print(" | no GPS yet");
  } else if (millis() - lastGpsMs > GPS_STALE_MS) {
    Serial.printf(" | GPS STALE (%lu s old)", (millis() - lastGpsMs) / 1000);
  } else {
    Serial.printf(" | GPS %lu s old", (millis() - lastGpsMs) / 1000);
  }
  Serial.printf(" | uplinks %lu | downlinks %lu\n", txCount, dlCount);
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  delay(1000);                 // wait for the serial monitor

  // Reset the chip by hand so it always starts clean
  pinMode(LORA_SS, OUTPUT);
  digitalWrite(LORA_SS, HIGH);
  pinMode(LORA_RST, OUTPUT);
  digitalWrite(LORA_RST, LOW);
  delay(10);
  digitalWrite(LORA_RST, HIGH);
  delay(20);

  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_SS);

  // Step 1: is the chip answering?
  String bad = checkVersion();
  if (bad.length()) initFailed(bad);

  // Step 2: start the LoRa library
  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);
  LoRa.setSPIFrequency(1E6);
  if (!LoRa.begin(LORA_FREQ)) initFailed("LoRa.begin() returned false");

  // Same settings as the base. If one is different, they can't hear each other.
  LoRa.setTxPower(TX_POWER);
  LoRa.setSpreadingFactor(9);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.enableCrc();

  // Step 3: check the settings really reached the chip
  bad = checkSettings();
  if (bad.length()) initFailed(bad);

  LoRa.receive();              // start listening for downlinks

  // Step 4: Bluetooth for the phone
  SerialBT.enableSSP();                       // must be called before begin()
  SerialBT.onConfirmRequest(onConfirmRequest);
  SerialBT.onAuthComplete(onAuthComplete);
  SerialBT.begin(BT_NAME);

  Serial.println("# INIT OK (version 0x12, 915 MHz, SF9, 125 kHz, CR 4/5, CRC on)");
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
}

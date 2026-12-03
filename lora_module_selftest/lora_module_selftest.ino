/*
  LoRa single-module self-test: ESP32 + SX1276
  Needs only ONE board with ONE module connected. No LoRa library needed
  (talks to the chip directly over SPI, so nothing can hide a problem).

  What it checks, one by one, with PASS / FAIL and a hint:
    1. SPI link + chip present   (SCK, MISO, MOSI, NSS, power)  -> version register = 0x12
    2. Writes reach the chip     (MOSI)                         -> mode change sticks
    3. All data bits OK          (MOSI / MISO, stuck bits)      -> walking-bit pattern test
    4. RESET pin really resets   (RESET wire)                   -> mode register returns to default
    5. DIO0 line works           (DIO0 wire)                    -> chip's CadDone signal reaches GPIO26
    6. Receiver is alive         (RX chain)                     -> live noise-floor RSSI readings
    7. Transmit completes        (TX chain + power)             -> TxDone flag, DIO0 pulse, airtime,
                                                                   and the chip is still alive afterwards
                                                                   (a power sag/brownout shows up here)

  IMPORTANT for test 7: connect the antenna first! Transmitting without an
  antenna can damage the power amplifier. Set RUN_TX_TEST to 0 to skip it.

  This proves the module's interface and its internal TX/RX logic work. It cannot
  prove RF actually leaves the antenna: for that you need a second board
  (the RF energy test).

  Usage: open Serial Monitor at 115200. Tests run at start-up.
         Send any character to run them again.
*/

#include <SPI.h>

// ---- Pins ----
#define PIN_SCK    18
#define PIN_MISO   19
#define PIN_MOSI   23
#define PIN_NSS     5
#define PIN_RESET  27
#define PIN_DIO0   26

// ---- Options ----
#define RUN_TX_TEST    1     // 1 = also transmit one packet (ANTENNA MUST BE CONNECTED)
#define TX_POWER_DBM   14    // 2..17 on PA_BOOST. Try 2 as well to compare

// ---- SX127x registers ----
#define REG_FIFO              0x00
#define REG_OP_MODE           0x01
#define REG_FRF_MSB           0x06
#define REG_FRF_MID           0x07
#define REG_FRF_LSB           0x08
#define REG_PA_CONFIG         0x09
#define REG_FIFO_ADDR_PTR     0x0D
#define REG_FIFO_TX_BASE_ADDR 0x0E
#define REG_IRQ_FLAGS         0x12
#define REG_RSSI_VALUE        0x1B
#define REG_MODEM_CONFIG_1    0x1D
#define REG_MODEM_CONFIG_2    0x1E
#define REG_PAYLOAD_LENGTH    0x22
#define REG_MODEM_CONFIG_3    0x26
#define REG_SYNC_WORD         0x39
#define REG_DIO_MAPPING_1     0x40
#define REG_VERSION           0x42

// ---- Operating modes ----
#define MODE_LORA     0x80
#define MODE_SLEEP    0x00
#define MODE_STDBY    0x01
#define MODE_TX       0x03
#define MODE_RX_CONT  0x05
#define MODE_CAD      0x07

int failures = 0;

// ------------------------- low-level SPI helpers -----------------------------
uint8_t readReg(uint8_t addr) {
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_NSS, LOW);
  SPI.transfer(addr & 0x7F);
  uint8_t v = SPI.transfer(0x00);
  digitalWrite(PIN_NSS, HIGH);
  SPI.endTransaction();
  return v;
}

void writeReg(uint8_t addr, uint8_t val) {
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_NSS, LOW);
  SPI.transfer(addr | 0x80);
  SPI.transfer(val);
  digitalWrite(PIN_NSS, HIGH);
  SPI.endTransaction();
}

void hardReset() {
  pinMode(PIN_RESET, OUTPUT);
  digitalWrite(PIN_RESET, LOW);
  delay(20);
  digitalWrite(PIN_RESET, HIGH);
  delay(50);
}

void setLoraStandby() {
  writeReg(REG_OP_MODE, MODE_LORA | MODE_SLEEP);   // mode bit can only change in sleep
  delay(10);
  writeReg(REG_OP_MODE, MODE_LORA | MODE_STDBY);
  delay(10);
}

void setFrequency915() {
  writeReg(REG_FRF_MSB, 0xE4);   // 915.0 MHz = 0xE4C000
  writeReg(REG_FRF_MID, 0xC0);
  writeReg(REG_FRF_LSB, 0x00);
}

// ------------------------------ reporting ------------------------------------
void report(const char *name, bool ok, const char *hint) {
  Serial.print(ok ? "[PASS] " : "[FAIL] ");
  Serial.println(name);
  if (!ok) {
    Serial.print("       -> ");
    Serial.println(hint);
    failures++;
  }
}

void summary() {
  Serial.println("----------------------------------------------");
  if (failures == 0) {
    Serial.println("RESULT: ALL TESTS PASSED. This module's wiring and chip look healthy.");
  } else {
    Serial.print("RESULT: ");
    Serial.print(failures);
    Serial.println(" TEST(S) FAILED. See the hints above.");
  }
  Serial.println("Send any character to run again.");
  Serial.println("==============================================");
  writeReg(REG_OP_MODE, MODE_LORA | MODE_SLEEP);
}

// -------------------------------- the tests ----------------------------------
void runTests() {
  failures = 0;
  Serial.println();
  Serial.println("=========== LoRa single-module self-test ===========");

  // ---- 1. SPI link + chip present -------------------------------------------
  hardReset();
  uint8_t ver = readReg(REG_VERSION);
  Serial.printf("   RegVersion = 0x%02X (expected 0x12)\n", ver);
  report("1. SPI link + chip present (version = 0x12)", ver == 0x12,
         "0x00 / 0xFF = no power, or SCK/MISO/MOSI/NSS wiring problem. Stopping here.");
  if (ver != 0x12) { summary(); return; }

  // ---- 2. Writes reach the chip ---------------------------------------------
  setLoraStandby();
  uint8_t mode = readReg(REG_OP_MODE);
  Serial.printf("   RegOpMode after setting LoRa standby = 0x%02X (expected 0x81)\n", mode);
  report("2. Writes reach the chip (mode change sticks)", mode == (MODE_LORA | MODE_STDBY),
         "Reads work but writes don't: check the MOSI wire (GPIO23) and SCK.");

  // ---- 3. All data bits good (walking-bit test on the sync-word register) -----
  const uint8_t patterns[] = {0x55, 0xAA, 0x00, 0xFF, 0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80};
  bool dataOk = true;
  for (uint8_t i = 0; i < sizeof(patterns); i++) {
    writeReg(REG_SYNC_WORD, patterns[i]);
    uint8_t got = readReg(REG_SYNC_WORD);
    if (got != patterns[i]) {
      dataOk = false;
      Serial.printf("   pattern 0x%02X came back as 0x%02X\n", patterns[i], got);
    }
  }
  writeReg(REG_SYNC_WORD, 0x12);   // restore default
  report("3. All data bits write/read correctly", dataOk,
         "A bit is stuck or flaky: reseat or replace the MOSI and MISO jumper wires.");

  // ---- 4. RESET pin really resets the chip ------------------------------------
  // The chip is now in LoRa standby (0x81). A real reset returns RegOpMode to 0x09.
  hardReset();
  uint8_t afterReset = readReg(REG_OP_MODE);
  Serial.printf("   RegOpMode after pulsing RESET = 0x%02X (expected 0x09)\n", afterReset);
  report("4. RESET pin resets the chip", afterReset == 0x09,
         "Mode didn't reset: RESET wire is not connected to GPIO27 (or is on the wrong module pin).");

  // ---- 5. DIO0 line works (uses the chip's CAD-done signal, no antenna needed) -
  pinMode(PIN_DIO0, INPUT_PULLDOWN);       // pulldown so a disconnected wire reads LOW
  setLoraStandby();
  setFrequency915();
  writeReg(REG_DIO_MAPPING_1, 0x80);       // DIO0 = CadDone
  writeReg(REG_IRQ_FLAGS, 0xFF);           // clear all flags
  delay(5);
  bool lowBefore = (digitalRead(PIN_DIO0) == LOW);

  writeReg(REG_OP_MODE, MODE_LORA | MODE_CAD);
  unsigned long t0 = millis();
  bool pinHigh = false;
  while (millis() - t0 < 1000) {
    if (digitalRead(PIN_DIO0) == HIGH) { pinHigh = true; break; }
    delay(1);
  }
  bool cadDoneFlag = (readReg(REG_IRQ_FLAGS) & 0x04) != 0;
  writeReg(REG_IRQ_FLAGS, 0xFF);
  delay(5);
  bool lowAfter = (digitalRead(PIN_DIO0) == LOW);

  Serial.printf("   CadDone flag inside chip: %s | DIO0 pin went HIGH: %s\n",
                cadDoneFlag ? "yes" : "no", pinHigh ? "yes" : "no");
  report("5a. DIO0 idles LOW", lowBefore,
         "DIO0 reads HIGH while idle: it may be shorted to 3.3V or wired to the wrong pin.");
  report("5b. DIO0 goes HIGH when the chip signals an event", pinHigh,
         cadDoneFlag ? "The chip raised the flag but GPIO26 never saw it: DIO0 wire not connected / wrong pin."
                     : "The chip didn't finish its channel-activity test at all (unexpected).");
  report("5c. DIO0 returns LOW after the flag is cleared", lowAfter,
         "DIO0 stuck HIGH after clearing: possible short to 3.3V.");

  // ---- 6. Receiver alive: live noise-floor RSSI --------------------------------
  setLoraStandby();
  setFrequency915();
  writeReg(REG_OP_MODE, MODE_LORA | MODE_RX_CONT);
  delay(100);
  int rMin = 1000, rMax = -1000;
  long rSum = 0;
  const int N = 40;
  for (int i = 0; i < N; i++) {
    int rssi = (int)readReg(REG_RSSI_VALUE) - 157;   // 915 MHz (HF port) offset
    if (rssi < rMin) rMin = rssi;
    if (rssi > rMax) rMax = rssi;
    rSum += rssi;
    delay(10);
  }
  int rAvg = rSum / N;
  Serial.printf("   Noise floor: min %d, max %d, avg %d dBm (typical about -100 to -120)\n", rMin, rMax, rAvg);
  report("6a. Receiver RSSI value is live (changes over time)", rMax != rMin,
         "RSSI never changes: the receiver isn't running / chip is stuck.");
  report("6b. Noise floor is in a plausible range (-140 to -75 dBm)", rAvg >= -140 && rAvg <= -75,
         "Unusually high = strong interference nearby (Wi-Fi router, phone, other LoRa node); unusually low = receiver problem.");
  setLoraStandby();

#if RUN_TX_TEST
  // ---- 7. Transmit completes (antenna must be connected!) ---------------------
  Serial.println("   Transmitting one test packet (antenna must be connected)...");
  setLoraStandby();
  setFrequency915();
  writeReg(REG_MODEM_CONFIG_1, 0x72);                       // BW 125 kHz, CR 4/5, explicit header
  writeReg(REG_MODEM_CONFIG_2, 0x94);                       // SF9, CRC on
  writeReg(REG_MODEM_CONFIG_3, 0x04);                       // AGC auto
  writeReg(REG_PA_CONFIG, 0x80 | (TX_POWER_DBM - 2));       // PA_BOOST pin
  writeReg(REG_DIO_MAPPING_1, 0x40);                        // DIO0 = TxDone
  writeReg(REG_IRQ_FLAGS, 0xFF);
  writeReg(REG_FIFO_TX_BASE_ADDR, 0x00);
  writeReg(REG_FIFO_ADDR_PTR, 0x00);
  const char msg[] = "TEST";
  for (uint8_t i = 0; i < 4; i++) writeReg(REG_FIFO, msg[i]);
  writeReg(REG_PAYLOAD_LENGTH, 4);

  unsigned long tx0 = millis();
  writeReg(REG_OP_MODE, MODE_LORA | MODE_TX);
  bool txPin = false;
  while (millis() - tx0 < 2000) {
    if (digitalRead(PIN_DIO0) == HIGH) { txPin = true; break; }
    delay(1);
  }
  unsigned long txMs = millis() - tx0;
  bool txDone = (readReg(REG_IRQ_FLAGS) & 0x08) != 0;
  writeReg(REG_IRQ_FLAGS, 0xFF);

  uint8_t verAfter = readReg(REG_VERSION);
  uint8_t modeAfter = readReg(REG_OP_MODE);

  Serial.printf("   TX power %d dBm | TxDone flag: %s | DIO0 pulsed: %s | took %lu ms (expected about 110-150 ms)\n",
                TX_POWER_DBM, txDone ? "yes" : "no", txPin ? "yes" : "no", txMs);
  Serial.printf("   After TX: version 0x%02X, mode 0x%02X (expected 0x12 and 0x81)\n", verAfter, modeAfter);

  report("7a. Transmit finishes (TxDone flag set)", txDone,
         "TxDone never came: the module hung or reset during TX. Suspect the 3.3V supply sagging, or a bad module.");
  report("7b. DIO0 pulses at end of transmit", txPin,
         "Chip finished but GPIO26 saw nothing (if test 5 passed, suspect the module itself).");
  report("7c. Airtime is plausible (60-300 ms)", txMs >= 60 && txMs <= 300,
         "Way off the expected ~120 ms: the chip isn't running the configured modulation.");
  report("7d. Module still alive after TX (no brownout / reset)",
         verAfter == 0x12 && modeAfter == (MODE_LORA | MODE_STDBY),
         "Chip reset or glitched during TX: power problem. Use short thick wires to 3V3/GND, add 10-100uF across module VCC/GND.");
#else
  Serial.println("   (Test 7 skipped: RUN_TX_TEST is 0)");
#endif

  summary();
}

void setup() {
  Serial.begin(115200);
  while (!Serial) { }
  delay(500);

  pinMode(PIN_NSS, OUTPUT);
  digitalWrite(PIN_NSS, HIGH);
  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, -1);   // NSS handled manually above

  runTests();
}

void loop() {
  if (Serial.available()) {
    while (Serial.available()) Serial.read();
    runTests();
  }
}

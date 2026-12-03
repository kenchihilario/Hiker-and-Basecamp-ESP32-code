/*
  LoRa receive debugger: ESP32 + SX1276 (915 MHz). NO LoRa library (raw SPI registers).

  Use it on ONE board as the receiver. On the OTHER board run
  lora_rf_energy_test.ino with ROLE_BEACON (sends "BEACON n" every 0.5 s at 14 dBm).

  Radio settings are identical to the ping-pong sketch:
    915 MHz, SF9, BW 125 kHz, CR 4/5, sync word 0x12, CRC on.

  It shows exactly how far the chip gets with each incoming packet:
    [preamble detected]        -> the demodulator recognised a LoRa signal (SF/BW look right)
    [synchronized to packet]   -> sync word matched
    [header received OK]       -> packet header decoded
    [PACKET OK] ...            -> full packet, CRC passed (payload printed)
    [PACKET CRC ERROR] ...     -> packet arrived but was corrupted
  plus RSSI, SNR and the FREQUENCY OFFSET between the two modules' crystals.
  Every 3 s it prints a running summary.
*/

#include <SPI.h>

// ---- Pins ----
#define PIN_SCK    18
#define PIN_MISO   19
#define PIN_MOSI   23
#define PIN_NSS     5
#define PIN_RESET  27

// ---- SX127x registers ----
#define REG_FIFO                 0x00
#define REG_OP_MODE              0x01
#define REG_FRF_MSB              0x06
#define REG_FRF_MID              0x07
#define REG_FRF_LSB              0x08
#define REG_LNA                  0x0C
#define REG_FIFO_ADDR_PTR        0x0D
#define REG_FIFO_RX_CURRENT_ADDR 0x10
#define REG_IRQ_FLAGS            0x12
#define REG_RX_NB_BYTES          0x13
#define REG_MODEM_STAT           0x18
#define REG_PKT_SNR              0x19
#define REG_PKT_RSSI             0x1A
#define REG_RSSI                 0x1B
#define REG_MODEM_CONFIG_1       0x1D
#define REG_MODEM_CONFIG_2       0x1E
#define REG_MODEM_CONFIG_3       0x26
#define REG_FEI_MSB              0x28
#define REG_FEI_MID              0x29
#define REG_FEI_LSB              0x2A
#define REG_SYNC_WORD            0x39
#define REG_VERSION              0x42

// ---- Counters ----
unsigned long nPreamble = 0, nHeader = 0, nGood = 0, nCrcErr = 0;
bool prevSig = false, prevSync = false;
int peakRssi = -200;
unsigned long lastReport = 0;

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

void setup() {
  Serial.begin(115200);
  while (!Serial) { }
  delay(500);
  Serial.println("\n=== LoRa RX debugger (raw registers) ===");

  pinMode(PIN_NSS, OUTPUT);
  digitalWrite(PIN_NSS, HIGH);
  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, -1);

  pinMode(PIN_RESET, OUTPUT);
  digitalWrite(PIN_RESET, LOW);  delay(20);
  digitalWrite(PIN_RESET, HIGH); delay(50);

  uint8_t ver = readReg(REG_VERSION);
  Serial.printf("Chip version 0x%02X (expected 0x12)\n", ver);
  if (ver != 0x12) {
    Serial.println("Chip not answering. Halting.");
    while (true) { delay(1000); }
  }

  writeReg(REG_OP_MODE, 0x80); delay(10);      // LoRa mode, sleep
  writeReg(REG_OP_MODE, 0x81); delay(10);      // LoRa mode, standby

  writeReg(REG_FRF_MSB, 0xE4);                 // 915.0 MHz
  writeReg(REG_FRF_MID, 0xC0);
  writeReg(REG_FRF_LSB, 0x00);

  writeReg(REG_MODEM_CONFIG_1, 0x72);          // BW 125 kHz, CR 4/5, explicit header
  writeReg(REG_MODEM_CONFIG_2, 0x94);          // SF9, CRC on
  writeReg(REG_MODEM_CONFIG_3, 0x04);          // AGC auto
  writeReg(REG_SYNC_WORD, 0x12);
  writeReg(REG_LNA, readReg(REG_LNA) | 0x03);  // LNA boost, same as the LoRa library

  writeReg(REG_IRQ_FLAGS, 0xFF);
  writeReg(REG_FIFO_ADDR_PTR, 0x00);
  writeReg(REG_OP_MODE, 0x85);                 // LoRa continuous receive

  Serial.println("Listening: 915 MHz, SF9, BW 125 kHz, CR 4/5, sync 0x12, CRC on");
  Serial.println("Start the BEACON on the other board now.");
  Serial.println("--------------------------------------------------------");
  lastReport = millis();
}

void loop() {
  // ---- live modem status: did it see a preamble / sync? ----
  uint8_t st = readReg(REG_MODEM_STAT);
  bool sig  = (st & 0x01) != 0;     // signal detected
  bool sync = (st & 0x02) != 0;     // signal synchronised
  if (sig && !prevSig)   { nPreamble++; Serial.println("[preamble detected]"); }
  if (sync && !prevSync) { Serial.println("[synchronized to packet]"); }
  prevSig = sig;
  prevSync = sync;

  int rssiNow = (int)readReg(REG_RSSI) - 157;
  if (rssiNow > peakRssi) peakRssi = rssiNow;

  // ---- interrupt flags: header OK / packet done / CRC error ----
  uint8_t irq = readReg(REG_IRQ_FLAGS);

  if (irq & 0x10) {                 // ValidHeader
    nHeader++;
    Serial.println("[header received OK]");
  }

  if (irq & 0x40) {                 // RxDone
    bool crcErr = (irq & 0x20) != 0;
    uint8_t len = readReg(REG_RX_NB_BYTES);
    float snr = (int8_t)readReg(REG_PKT_SNR) / 4.0f;
    int rssi = (int)readReg(REG_PKT_RSSI) - 157;

    // Frequency offset between the two modules (20-bit signed, BW 125 kHz, 32 MHz crystal)
    int32_t fei = ((int32_t)(readReg(REG_FEI_MSB) & 0x0F) << 16) |
                  ((int32_t)readReg(REG_FEI_MID) << 8) |
                  (int32_t)readReg(REG_FEI_LSB);
    if (fei & 0x80000) fei -= 0x100000;
    float feiHz = fei * 0.131072f;

    String payload = "";
    if (!crcErr) {
      writeReg(REG_FIFO_ADDR_PTR, readReg(REG_FIFO_RX_CURRENT_ADDR));
      for (uint8_t i = 0; i < len; i++) payload += (char)readReg(REG_FIFO);
      nGood++;
      Serial.printf("[PACKET OK] \"%s\" len=%u RSSI=%d dBm SNR=%.1f dB freq offset=%.0f Hz\n",
                    payload.c_str(), len, rssi, snr, feiHz);
    } else {
      nCrcErr++;
      Serial.printf("[PACKET CRC ERROR] len=%u RSSI=%d dBm SNR=%.1f dB freq offset=%.0f Hz\n",
                    len, rssi, snr, feiHz);
    }
  }

  if (irq) writeReg(REG_IRQ_FLAGS, irq);   // clear what we handled

  // ---- running summary every 3 s ----
  if (millis() - lastReport >= 3000) {
    lastReport = millis();
    Serial.printf("--- totals: preambles %lu | headers %lu | good packets %lu | CRC errors %lu | peak RSSI %d dBm ---\n",
                  nPreamble, nHeader, nGood, nCrcErr, peakRssi);
    peakRssi = -200;
  }

  delay(1);
}

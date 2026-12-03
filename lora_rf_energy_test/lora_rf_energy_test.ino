/*
  LoRa RF energy test (ESP32 + SX1276, 915 MHz). Library: "LoRa" by Sandeep Mistry.

  Purpose: answer "does RF energy from one module actually reach the other?"
  WITHOUT depending on packet decoding, sync word, CRC, DIO0 or the library's
  packet handling. If this test shows the signal, both radios + antennas work.

  Same sketch on both boards, change ONE line:
    ROLE_BEACON  -> transmits a short packet every 500 ms
    ROLE_MONITOR -> sits in receive mode and prints the LIVE signal strength

  Procedure:
    1. Flash the MONITOR board first and open its Serial Monitor (115200).
       Watch the idle numbers for a few seconds (that's the noise floor).
    2. Power / flash the BEACON board. Watch the monitor's numbers jump.
    3. Swap roles (reflash both) to test the other direction.
*/

#include <SPI.h>
#include <LoRa.h>

// ======================= CHOOSE THE ROLE (one line only) =====================
#define ROLE_BEACON
//#define ROLE_MONITOR
// =============================================================================

// ---- Pins ----
#define PIN_SCK    18
#define PIN_MISO   19
#define PIN_MOSI   23
#define PIN_NSS     5
#define PIN_RESET  27
#define PIN_DIO0   26

// ---- Radio settings (thesis plan) ----
#define LORA_FREQ       915E6
#define LORA_SF         9
#define LORA_BW         125E3
#define LORA_CR_DENOM   5
#define LORA_TX_POWER   2      // dBm (beacon only)
#define LORA_SYNC_WORD  0x12

#define BEACON_INTERVAL_MS   500
#define REPORT_INTERVAL_MS   500
#define SIGNAL_THRESHOLD_DBM -95   // above this = "a real signal is present"

void setup() {
  Serial.begin(115200);
  while (!Serial) { }
  delay(500);

#if defined(ROLE_BEACON)
  Serial.println("\n=== LoRa RF energy test: BEACON ===");
#elif defined(ROLE_MONITOR)
  Serial.println("\n=== LoRa RF energy test: MONITOR ===");
#else
  #error "Pick a role: define ROLE_BEACON or ROLE_MONITOR"
#endif

  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_NSS);
  LoRa.setPins(PIN_NSS, PIN_RESET, PIN_DIO0);

  if (!LoRa.begin(LORA_FREQ)) {
    Serial.println("LoRa init FAILED (check power/RESET/NSS). Halting.");
    while (true) { delay(1000); }
  }

  LoRa.setSpreadingFactor(LORA_SF);
  LoRa.setSignalBandwidth(LORA_BW);
  LoRa.setCodingRate4(LORA_CR_DENOM);
  LoRa.setTxPower(LORA_TX_POWER);
  LoRa.setSyncWord(LORA_SYNC_WORD);
  LoRa.enableCrc();

  Serial.println("LoRa init OK (915 MHz, SF9, BW 125 kHz, CR 4/5, sync 0x12)");
  Serial.println("----------------------------------------------------");

#if defined(ROLE_MONITOR)
  LoRa.receive();   // continuous receive mode: the RSSI register is live
#endif
}

#if defined(ROLE_BEACON)
// ============================== BEACON ======================================
// NEVER transmit without the antenna attached (can damage the power amplifier).
unsigned long beaconNum = 0;

void loop() {
  beaconNum++;
  LoRa.beginPacket();
  LoRa.print("BEACON ");
  LoRa.print(beaconNum);
  LoRa.endPacket();                 // blocks until transmitted
  Serial.print("TX BEACON ");
  Serial.println(beaconNum);
  delay(BEACON_INTERVAL_MS);
}

#else
// ============================== MONITOR =====================================
int  winMin = 0, winMax = -200;     // min / max RSSI seen in the current window
long winSamples = 0;
unsigned long lastReport = 0;

void loop() {
  // Read the instantaneous RSSI as fast as we can and keep min/max for the window.
  // (A packet lasts ~150 ms on air, so fast polling will catch it.)
  int r = LoRa.rssi();
  if (r > winMax) winMax = r;
  if (r < winMin) winMin = r;
  winSamples++;
  delay(1);

  if (millis() - lastReport >= REPORT_INTERVAL_MS) {
    lastReport = millis();

    Serial.print("RSSI window: min ");
    Serial.print(winMin);
    Serial.print(" dBm, max ");
    Serial.print(winMax);
    Serial.print(" dBm  -> ");

    if (winMax > SIGNAL_THRESHOLD_DBM) {
      Serial.println("SIGNAL DETECTED (other board is transmitting and reaching us)");
    } else if (winMax == winMin) {
      Serial.println("RSSI NOT CHANGING AT ALL (receiver may not be running / dead)");
    } else {
      Serial.println("quiet (noise floor only)");
    }

    winMin = 0;
    winMax = -200;
    winSamples = 0;
  }
}
#endif

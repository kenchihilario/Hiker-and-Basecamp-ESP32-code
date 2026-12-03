/*
  LoRa ping-pong link test: ESP32 + SX1276 (915 MHz)
  Library: "LoRa" by Sandeep Mistry (arduino-LoRa)

  SAME sketch on both boards. Change ONE line (ROLE) before flashing:
    - Board A: #define ROLE_PINGER   -> sends "PING n" every 2 s, waits for "PONG n"
    - Board B: #define ROLE_PONGER   -> listens, prints what it hears, replies "PONG n"

  What you learn from this:
    - PONGER prints "RX PING"  -> the A->B direction works over the air
    - PINGER prints "RX PONG"  -> the B->A direction works too (full round trip)
    - PINGER prints "NO REPLY" -> A sent, but nothing valid came back
    - PONGER prints "NOTHING HEARD" -> B is receiving no packets from A at all
*/

#include <SPI.h>
#include <LoRa.h>

// ======================= CHOOSE THE ROLE (one line only) =====================
//#define ROLE_PINGER
#define ROLE_PONGER
// =============================================================================

// ---- Pins (already verified by your wiring test) ----
#define PIN_SCK    18
#define PIN_MISO   19
#define PIN_MOSI   23
#define PIN_NSS     5
#define PIN_RESET  27
#define PIN_DIO0   26   // not needed for this polling sketch, but passed to the library

// ---- Radio settings (match the thesis plan) ----
#define LORA_FREQ       915E6   // 915 MHz
#define LORA_SF         9       // spreading factor
#define LORA_BW         125E3   // 125 kHz
#define LORA_CR_DENOM   5       // coding rate 4/5
#define LORA_TX_POWER   14      // dBm
#define LORA_SYNC_WORD  0x12

// ---- Timing ----
#define PING_INTERVAL_MS   2000  // pinger: time between pings
#define REPLY_TIMEOUT_MS   1500  // pinger: how long to wait for the PONG
#define SILENCE_REPORT_MS  5000  // ponger: print "NOTHING HEARD" after this much silence
// (A short packet at SF9/125 kHz is only ~150 ms on air, so 1.5 s is plenty.)

unsigned long seqNum = 0;         // pinger's packet counter
unsigned long lastSendMs = 0;     // pinger: when the last ping went out
unsigned long lastHeardMs = 0;    // ponger: when we last received anything

// Sends a short text packet (blocking until it has been fully transmitted)
void sendPacket(const String &msg) {
  LoRa.beginPacket();
  LoRa.print(msg);
  LoRa.endPacket();               // blocks until TX is done
}

// Checks for a packet. Returns true and fills 'out' if one arrived.
// Also prints RSSI / SNR of the received packet.
bool receivePacket(String &out) {
  int size = LoRa.parsePacket();
  if (size == 0) return false;

  out = "";
  while (LoRa.available()) {
    out += (char)LoRa.read();
  }
  Serial.print("   [RSSI ");
  Serial.print(LoRa.packetRssi());
  Serial.print(" dBm, SNR ");
  Serial.print(LoRa.packetSnr(), 1);
  Serial.print(" dB, ");
  Serial.print(size);
  Serial.println(" bytes]");
  return true;
}

void setup() {
  Serial.begin(115200);
  while (!Serial) { }
  delay(500);

#if defined(ROLE_PINGER)
  Serial.println("\n=== LoRa ping-pong: PINGER ===");
#elif defined(ROLE_PONGER)
  Serial.println("\n=== LoRa ping-pong: PONGER ===");
#else
  #error "Pick a role: define ROLE_PINGER or ROLE_PONGER"
#endif

  // Start SPI on the ESP32 with the exact pins from the wiring test
  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_NSS);
  LoRa.setPins(PIN_NSS, PIN_RESET, PIN_DIO0);

  if (!LoRa.begin(LORA_FREQ)) {
    Serial.println("LoRa init FAILED (check power/RESET/NSS). Halting.");
    while (true) { delay(1000); }
  }

  // Apply settings (both boards MUST match exactly)
  LoRa.setSpreadingFactor(LORA_SF);
  LoRa.setSignalBandwidth(LORA_BW);
  LoRa.setCodingRate4(LORA_CR_DENOM);
  LoRa.setTxPower(LORA_TX_POWER);   // uses PA_BOOST pin (right for most modules)
  LoRa.setSyncWord(LORA_SYNC_WORD);
  LoRa.enableCrc();                 // drop corrupted packets instead of printing garbage

  Serial.println("LoRa init OK");
  Serial.println("Settings: 915 MHz, SF9, BW 125 kHz, CR 4/5, 14 dBm, sync 0x12, CRC on");
  Serial.println("----------------------------------------------------");

  lastHeardMs = millis();
  lastSendMs = millis() - PING_INTERVAL_MS;  // send the first ping right away
}

#if defined(ROLE_PINGER)
// ============================== PINGER ======================================
void loop() {
  // Wait until it's time for the next ping
  if (millis() - lastSendMs < PING_INTERVAL_MS) return;
  lastSendMs = millis();

  seqNum++;
  String ping = "PING " + String(seqNum);
  Serial.print("TX  " + ping);
  sendPacket(ping);
  Serial.println("  ...sent, waiting for reply");

  // Listen for the PONG until the timeout expires
  String expected = "PONG " + String(seqNum);
  unsigned long waitStart = millis();
  bool gotReply = false;

  while (millis() - waitStart < REPLY_TIMEOUT_MS) {
    String rx;
    if (receivePacket(rx)) {
      if (rx == expected) {
        Serial.println("RX  " + rx + "   <-- OK, round trip complete");
        gotReply = true;
        break;
      } else {
        // Something arrived, but it isn't our reply (stale, other node, or corrupt)
        Serial.println("RX  UNEXPECTED: \"" + rx + "\"");
      }
    }
  }

  if (!gotReply) {
    Serial.println("!!  NO REPLY (radio sent, but nothing valid came back)");
  }
}

#else
// ============================== PONGER ======================================
void loop() {
  String rx;
  if (receivePacket(rx)) {
    lastHeardMs = millis();
    Serial.println("RX  " + rx);

    if (rx.startsWith("PING ")) {
      // Reply with the same number so the pinger can match it
      String pong = "PONG " + rx.substring(5);
      delay(50);                       // short pause so the pinger is back in RX mode
      sendPacket(pong);
      Serial.println("TX  " + pong);
    } else {
      Serial.println("    (not a PING, ignoring)");
    }
  }

  // Nothing received for a while -> say so clearly
  if (millis() - lastHeardMs > SILENCE_REPORT_MS) {
    Serial.println("!!  NOTHING HEARD for 5 s (is the pinger running? same settings?)");
    lastHeardMs = millis();            // so the message repeats every 5 s, not every loop
  }
}
#endif

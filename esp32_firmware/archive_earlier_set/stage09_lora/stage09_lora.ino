/* =====================================================================
   SAHAYAK — STAGE 09 — LoRa SX1278 (RA-02) 433MHz
   Point-to-point link to the ground station. Flash this on TWO ESP32s
   if you have a spare, or on the robot + a bare ESP32 for the laptop
   side. Set ROLE below on each one.

   ---------------------------------------------------------------------
   *** TWO WAYS TO KILL AN RA-02 IN THE FIRST FIVE MINUTES ***
   ---------------------------------------------------------------------
   1. It is 3.3V ONLY. 5V on VCC destroys it instantly. There is no
      regulator on the module. Check twice before powering.
   2. NEVER transmit without the antenna attached. The power amplifier
      has nowhere to dump its energy and degrades. Solder the SMA/spring
      antenna on FIRST, before the first power-up.

   Also: the RA-02 draws ~120mA in TX bursts off the 3.3V rail. If your
   3.3V regulator is the ESP32's onboard one, that is marginal. Use the
   separate 3.3V/1A rail from your power tree.

   WIRING
     NSS  -> IO5     SCK  -> IO18    MISO -> IO19    MOSI -> IO23
     DIO0 -> IO4     VCC  -> 3.3V    GND  -> GND
     RST  -> 3.3V via 10k (NOT a GPIO). Hence setPins(5, -1, 4).

   ---------------------------------------------------------------------
   RADIO SETTINGS AND WHY
   ---------------------------------------------------------------------
   SF9 / BW125 / CR4-5 gives ~1.76 kbps. A 24-byte packet is ~100ms of
   airtime. One packet per second = 10% duty cycle, which is your ceiling.
   Higher SF = more range but exponentially more airtime; SF12 would put
   a single packet at over a second and you would lose the control link.

   HALF DUPLEX: the SX1278 cannot receive while transmitting. So the
   schedule is fixed — robot transmits at t=0 of each second, then sits
   in RX for the remaining ~900ms. Ground station replies only inside
   that window. Without this discipline you get silent collisions that
   look exactly like a range problem, and you will waste a day on it.

   PASS: both ends exchange packets. Note the RSSI at 10m indoors, then
   at your actual demo distance. Below about -110 dBm you are at the edge.
   ===================================================================== */

#include <SPI.h>
#include <LoRa.h>

#define ROLE_ROBOT   1        // <-- set to 0 on the ground-station unit
#define LORA_FREQ    433E6
#define LORA_SF      9
#define LORA_BW      125E3
#define LORA_CR      5
#define LORA_SYNC    0x53     // 'S' for SAHAYAK. keeps other 433 kit out.
#define LORA_POWER   17       // dBm, PA_BOOST

#define PIN_NSS  5
#define PIN_DIO0 4

uint8_t txSeq = 0;
uint32_t rxCount = 0, crcFail = 0;

void setup() {
  Serial.begin(115200); delay(300);
  Serial.println(F("\n=== SAHAYAK stage 09 : LoRa ==="));
  Serial.println(ROLE_ROBOT ? F("role: ROBOT") : F("role: GROUND STATION"));
  Serial.println(F("ANTENNA ATTACHED? If not, power off now."));

  LoRa.setPins(PIN_NSS, -1, PIN_DIO0);     // NSS, RST=-1 (tied high), DIO0
  if (!LoRa.begin(LORA_FREQ)) {
    Serial.println(F("LoRa init FAILED."));
    Serial.println(F("check: 3.3V not 5V, SPI pins, NSS on IO5, DIO0 on IO4"));
    while (1) delay(1000);
  }
  LoRa.setSpreadingFactor(LORA_SF);
  LoRa.setSignalBandwidth(LORA_BW);
  LoRa.setCodingRate4(LORA_CR);
  LoRa.setSyncWord(LORA_SYNC);
  LoRa.setTxPower(LORA_POWER);
  LoRa.enableCrc();            // hardware CRC. do not add a software one.
  Serial.println(F("LoRa up. SF9/BW125/CR4-5\n"));
}

// 24-byte downlink telemetry, fixed width. Matches the protocol design.
void buildTelemetry(uint8_t* b) {
  memset(b, 0, 24);
  b[0]  = 0x10;                 // ver 1, type 0 = telemetry
  b[1]  = txSeq;
  b[2]  = 0;                    // last cmd seq seen -> the free ACK
  int32_t lat = 286139000, lon = 772090000;   // placeholder, from Pi later
  memcpy(&b[3], &lat, 4);
  memcpy(&b[7], &lon, 4);
  b[11] = 90 / 2;               // heading/2
  b[12] = 20; b[13] = 15; b[14] = 8; b[15] = 30;   // 4 gas indices 0-255
  b[16] = 120;                  // min sonar cm
  b[17] = (uint8_t)((11.4f - 9.0f) * 20);          // battery
  b[18] = 0x00; b[19] = 0x01;   // flags
  b[20] = 0;                    // victim count
  b[21] = millis() / 60000UL;   // uptime minutes
}

void loop() {
  // ---------- transmit ----------
#if ROLE_ROBOT
  static uint32_t t = 0;
  if (millis() - t >= 1000) {          // exactly 1Hz, top of each second
    t = millis();
    uint8_t pkt[24];
    buildTelemetry(pkt);
    LoRa.beginPacket();
    LoRa.write(pkt, 24);
    LoRa.endPacket();                  // blocking ~100ms at SF9.
    txSeq++;                           // acceptable at this stage; stage 11
                                       // uses endPacket(true) async.
    Serial.printf("TX seq=%u\n", txSeq);
  }
#else
  // ground station: send an 8-byte command every 2s to prove uplink
  static uint32_t t = 0;
  if (millis() - t >= 2000) {
    t = millis();
    uint8_t cmd[8] = {0x11, txSeq++, 0x01, 0, 0, 0, 0, 0};
    LoRa.beginPacket(); LoRa.write(cmd, 8); LoRa.endPacket();
    Serial.printf("TX cmd seq=%u\n", cmd[1]);
  }
#endif

  // ---------- receive ----------
  int sz = LoRa.parsePacket();
  if (sz > 0) {
    uint8_t buf[64];
    int n = 0;
    while (LoRa.available() && n < 64) buf[n++] = LoRa.read();
    rxCount++;
    Serial.printf("RX %2d bytes  seq=%u  RSSI=%d dBm  SNR=%.1f  [",
                  n, (n > 1 ? buf[1] : 0), LoRa.packetRssi(), LoRa.packetSnr());
    for (int i = 0; i < n; i++) Serial.printf("%02X", buf[i]);
    Serial.printf("]  total=%lu\n", rxCount);
  }
}

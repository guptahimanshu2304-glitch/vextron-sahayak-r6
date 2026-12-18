/* SAHAYAK S07 - LoRa RA-02 SX1278, 433 MHz
 *
 * NEW WIRING
 *   NSS  -> IO5     SCK  -> IO18    MISO -> IO19
 *   MOSI -> IO23    DIO0 -> IO4
 *   RST  -> 3.3V through a 10k resistor (NOT a GPIO)
 *   VCC  -> 3.3V    GND -> GND
 *
 * ============================================================
 * TWO WAYS TO DESTROY THIS MODULE IN THE FIRST MINUTE
 * ============================================================
 * 1. VCC ON 5V. The RA-02 is a 3.3V-only part with no regulator. 5V
 *    kills it instantly. Check the rail with a multimeter BEFORE you
 *    plug the module in, not after.
 * 2. TRANSMITTING WITHOUT AN ANTENNA. Unterminated RF reflects straight
 *    back into the power amplifier and cooks it. Screw the spring
 *    antenna on before the module ever sees power.
 * ============================================================
 *
 * RADIO SETTINGS - the ground station must match ALL of these exactly
 * or you will get silence and think the hardware is broken:
 *   433 MHz, SF9, BW 125 kHz, CR 4/5, sync word 0x53, CRC on.
 * SF9/BW125 gives about 1.76 kbps and ~100 ms airtime for 24 bytes.
 *
 * HALF DUPLEX - THE THING THAT CATCHES EVERYONE
 * The SX1278 cannot receive while it transmits. So the schedule is
 * fixed: the robot transmits at t=0 of each second, then sits in
 * receive for the remaining ~900 ms. The ground station may only
 * transmit immediately after hearing a packet. Without this discipline
 * you get silent collisions that look exactly like a range problem, and
 * you will waste a day walking around the campus with a laptop.
 *
 * PACKET IS FIXED-WIDTH BINARY, 24 BYTES. Not JSON. JSON would be 300+
 * bytes and would not fit the airtime budget.
 *
 * PASS CRITERIA
 *   1. "LoRa OK" at boot. If it hangs, check NSS and that RST is tied
 *      high through the 10k, not left floating.
 *   2. Ground station receives a packet every second, seq increments
 *      with no gaps.
 *   3. Send a command from the ground station -> the ack byte in the
 *      next downlink packet echoes that command's seq number.
 *   4. Walk 100 m away. RSSI degrades but packets still arrive.
 */

#include <SPI.h>
#include <LoRa.h>

#define LORA_NSS   5
#define LORA_DIO0  4
#define LORA_FREQ  433E6
#define LORA_SF    9
#define LORA_BW    125E3
#define LORA_CR    5
#define LORA_SYNC  0x53      // 'S'. Must match ground station.
#define LORA_TXPWR 17        // dBm, PA_BOOST. 20 is possible but the
                             // module runs hot and duty cycle suffers.

#define TX_PERIOD_MS 1000

// ---- downlink packet, 24 bytes fixed ----
#pragma pack(push, 1)
struct TelemetryPacket {
  uint8_t  verType;      // 0: high nibble version, low nibble type
  uint8_t  seq;          // 1
  uint8_t  ackSeq;       // 2: last command seq we saw. This IS the ack.
  int32_t  lat;          // 3: degrees * 1e7
  int32_t  lon;          // 7
  uint8_t  heading;      // 11: degrees / 2
  uint8_t  gas[4];       // 12: scaled 0-255 index per sensor
  uint8_t  minSonar;     // 16: cm, 255 = clear
  uint8_t  battery;      // 17: (volts - 9.0) * 20
  uint16_t flags;        // 18
  uint8_t  victims;      // 20
  uint8_t  uptimeMin;    // 21
  uint16_t reserved;     // 22
};

struct CommandPacket {
  uint8_t  verType;
  uint8_t  seq;
  uint8_t  cmd;
  uint16_t arg;
  int8_t   throttle;
  int8_t   steer;
  uint8_t  reserved;
};
#pragma pack(pop)

uint8_t txSeq = 0;
uint8_t lastCmdSeq = 0;
unsigned long lastTx = 0;
uint32_t rxCount = 0;

void setup() {
  Serial.begin(115200);
  delay(300);

  Serial.println();
  Serial.println("=== SAHAYAK S07 : LoRa SX1278 ===");
  Serial.println("ANTENNA ATTACHED? If not, power down now.");

  // RST = -1 because RST is tied high in hardware, not on a GPIO.
  LoRa.setPins(LORA_NSS, -1, LORA_DIO0);

  if (!LoRa.begin(LORA_FREQ)) {
    Serial.println("LoRa FAILED. Check NSS/SCK/MISO/MOSI and 3.3V.");
    while (1) delay(1000);
  }

  LoRa.setSpreadingFactor(LORA_SF);
  LoRa.setSignalBandwidth(LORA_BW);
  LoRa.setCodingRate4(LORA_CR);
  LoRa.setSyncWord(LORA_SYNC);
  LoRa.setTxPower(LORA_TXPWR);
  LoRa.enableCrc();                 // hardware CRC - no software checksum needed

  Serial.printf("LoRa OK  %.1f MHz  SF%d  BW%.0fk  sync 0x%02X\n",
                LORA_FREQ / 1e6, LORA_SF, LORA_BW / 1000, LORA_SYNC);
  Serial.printf("Packet size: %d bytes\n", sizeof(TelemetryPacket));
  Serial.println("Transmitting 1 Hz, listening the rest of each second.");
}

void sendTelemetry() {
  TelemetryPacket p = {};
  p.verType  = (1 << 4) | 0x1;
  p.seq      = txSeq++;
  p.ackSeq   = lastCmdSeq;
  p.lat      = (int32_t)(28.6139 * 1e7);   // dummy until GPS is on the Pi
  p.lon      = (int32_t)(77.2090 * 1e7);
  p.heading  = 90 / 2;
  p.gas[0] = 12; p.gas[1] = 8; p.gas[2] = 3; p.gas[3] = 40;
  p.minSonar = 120;
  p.battery  = (uint8_t)((11.4f - 9.0f) * 20);
  p.flags    = 0x0001;
  p.victims  = 0;
  p.uptimeMin = millis() / 60000;

  LoRa.beginPacket();
  LoRa.write((uint8_t*)&p, sizeof(p));
  LoRa.endPacket();                // blocking, ~100ms at SF9.
                                   // In S09 this becomes endPacket(true)
                                   // (async) so it does not stall the
                                   // motor control loop.
  Serial.printf("TX seq=%u ack=%u\n", p.seq, p.ackSeq);
}

void checkForCommand() {
  int sz = LoRa.parsePacket();
  if (sz != sizeof(CommandPacket)) {
    if (sz > 0) Serial.printf("RX bad size %d, ignored\n", sz);
    return;
  }
  CommandPacket c;
  LoRa.readBytes((uint8_t*)&c, sizeof(c));
  lastCmdSeq = c.seq;
  rxCount++;
  Serial.printf("RX seq=%u cmd=%u thr=%d str=%d  RSSI=%d SNR=%.1f\n",
                c.seq, c.cmd, c.throttle, c.steer,
                LoRa.packetRssi(), LoRa.packetSnr());
}

void loop() {
  unsigned long now = millis();

  if (now - lastTx >= TX_PERIOD_MS) {
    lastTx = now;
    sendTelemetry();
  } else {
    // The other ~900ms of every second is receive time.
    checkForCommand();
  }
}

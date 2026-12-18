/* =====================================================================
   SAHAYAK - GROUND STATION
   Flash this on the SECOND ESP32. No sensors - just LoRa and USB.

   Receives telemetry from the robot node, prints it, and tracks how
   many packets went missing. That loss figure is the number that tells
   you your real radio range.
   ---------------------------------------------------------------------

   WIRING - identical to the robot's LoRa module

     LoRa VCC  -> ESP32 3V3     <-- 3.3V ONLY. 5V destroys it instantly.
     LoRa GND  -> ESP32 GND
     LoRa NSS  -> G5
     LoRa SCK  -> G18
     LoRa MISO -> G19
     LoRa MOSI -> G23
     LoRa DIO0 -> G4
     LoRa RST  -> G14        (GPIO reset, NOT a 10k pullup)
     LoRa ANT  -> antenna, fitted BEFORE power

   That is the whole ground station. ESP32 runs off laptop USB.

   ---------------------------------------------------------------------
   THE PACKET STRUCT BELOW MUST BE BYTE-FOR-BYTE IDENTICAL TO THE ONE IN
   ROBOT_NODE.ino. If you add a field to one, add it to the other. A
   mismatch produces garbage numbers rather than an error, which is much
   harder to spot.

   Same for the radio settings. One wrong value gives complete silence
   that looks exactly like a dead module.

   ---------------------------------------------------------------------
   LIBRARY: LoRa by Sandeep Mistry. Several libraries share that name
   and the others have different function signatures.

   ---------------------------------------------------------------------
   RANGE TESTING - what this is actually for
   Start both nodes side by side and confirm packets arrive. Then walk
   away with the ground station and watch two numbers:
     RSSI   -60 is very strong, -120 is at the edge
     loss%  climbs as you go further
   Note the distance where loss passes 10 percent. That is your usable
   range, and it is a real measured figure for the judges rather than a
   datasheet claim.

   Line of sight matters more than distance. A wall costs you more than
   fifty metres of open ground.

   ---------------------------------------------------------------------
   SERIAL: 115200 baud, line ending "New Line"
     s  link statistics      c  clear counters
     r  toggle raw hex dump  h  help
   ===================================================================== */

#include <SPI.h>
#include <LoRa.h>

// ============ MUST MATCH THE ROBOT NODE EXACTLY ============
#define LORA_NSS      5
#define LORA_DIO0     4
#define LORA_RST     14    // GPIO-controlled reset. G14 is free here
                           // because this board has no sensors at all.
#define LORA_FREQ  433E6
#define LORA_SF       9
#define LORA_BW    125E3
#define LORA_CR       5
#define LORA_SYNC  0x53
// ===========================================================

#pragma pack(push, 1)
struct TelemetryPacket {
  uint8_t  magic;
  uint8_t  seq;
  uint16_t gasPpm[4];
  uint16_t gasMv[4];
  uint8_t  sonar[3];
  int16_t  pitch10;
  int16_t  roll10;
  int16_t  heading10;
  int16_t  temp10;
  uint16_t pressHpa;
  uint8_t  uptimeMin;
  uint8_t  flags;
};
#pragma pack(pop)

#define FLAG_BMP_OK   0x01
#define FLAG_MPU_OK   0x02
#define FLAG_WARMUP   0x04
#define FLAG_GAS_CAL  0x08

bool loraOk = false;
bool rawMode = false;

uint32_t rxCount = 0, badSize = 0, badMagic = 0, lostCount = 0;
uint8_t  lastSeq = 0;
bool     haveLastSeq = false;
int      lastRssi = 0;
float    lastSnr = 0;
unsigned long tLastPacket = 0, tStatus = 0;

void printHelp() {
  Serial.println();
  Serial.println("  s = link statistics   c = clear counters");
  Serial.println("  r = raw hex dump      x = reset LoRa   h = help");
  Serial.println();
}

void printHeader() {
  Serial.println();
  Serial.println("seq | CH4  LPG   CO   AQ |  MQ5  MQ6  MQ7 MQ135 | frnt lft rgt | pitch  roll  head | tempC   hPa | RSSI SNR");
}

void showStats() {
  Serial.println();
  Serial.println("--- LINK STATISTICS ---");
  Serial.printf("packets received : %lu\n", (unsigned long)rxCount);
  Serial.printf("packets lost     : %lu\n", (unsigned long)lostCount);

  uint32_t expected = rxCount + lostCount;
  if (expected > 0)
    Serial.printf("loss rate        : %.1f %%\n",
                  100.0f * lostCount / expected);

  Serial.printf("wrong size       : %lu\n", (unsigned long)badSize);
  Serial.printf("bad magic byte   : %lu\n", (unsigned long)badMagic);
  Serial.printf("last RSSI        : %d dBm\n", lastRssi);
  Serial.printf("last SNR         : %.1f dB\n", lastSnr);

  if (tLastPacket > 0)
    Serial.printf("last packet      : %lu s ago\n",
                  (millis() - tLastPacket) / 1000);
  else
    Serial.println("last packet      : none yet");

  Serial.println();
  if (rxCount == 0) {
    Serial.println("NOTHING RECEIVED YET. Check, in order:");
    Serial.println("  1. Is the robot node actually transmitting? Its TX");
    Serial.println("     counter should be climbing.");
    Serial.println("  2. Do BOTH sketches have the same sync word, SF, BW");
    Serial.println("     and coding rate? One mismatch gives total silence.");
    Serial.println("  3. Antennas fitted on both?");
    Serial.println("  4. Run LORA_DIAGNOSTIC on this module - it should");
    Serial.println("     return 0x12.");
  } else if (badSize > 0 && rxCount == 0) {
    Serial.println("Packets arriving but the wrong size. The struct in this");
    Serial.println("sketch does not match the robot's. Copy it across.");
  } else {
    Serial.println("RSSI guide: -60 very strong, -100 workable, -120 marginal.");
  }
  Serial.println("-----------------------");
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(300);

  Serial.println();
  Serial.println("================================================");
  Serial.println("  SAHAYAK : ground station receiver");
  Serial.println("================================================");
  Serial.println("ANTENNA FITTED? Check before anything else.");
  Serial.printf("expecting %d byte packets\n", sizeof(TelemetryPacket));

  // Pulse reset manually before handing over to the library.
  pinMode(LORA_RST, OUTPUT);
  digitalWrite(LORA_RST, LOW);
  delay(20);
  digitalWrite(LORA_RST, HIGH);
  delay(50);

  LoRa.setPins(LORA_NSS, LORA_RST, LORA_DIO0);
  loraOk = LoRa.begin(LORA_FREQ);
  if (!loraOk) {
    Serial.println("first attempt failed, retrying with a longer reset...");
    digitalWrite(LORA_RST, LOW);
    delay(100);
    digitalWrite(LORA_RST, HIGH);
    delay(200);
    loraOk = LoRa.begin(LORA_FREQ);
  }

  if (!loraOk) {
    Serial.println();
    Serial.println("LoRa FAILED TO START.");
    Serial.println("  1. Is VCC on 3.3V and NOT 5V?");
    Serial.printf("  2. Is RST wired to G%d?\n", LORA_RST);
    Serial.println("  3. Are MISO and MOSI swapped? MISO=G19 MOSI=G23");
    Serial.println("  4. Run LORA_DIAGNOSTIC - it should return 0x12.");
    while (1) delay(1000);
  }

  LoRa.setSpreadingFactor(LORA_SF);
  LoRa.setSignalBandwidth(LORA_BW);
  LoRa.setCodingRate4(LORA_CR);
  LoRa.setSyncWord(LORA_SYNC);
  LoRa.enableCrc();

  Serial.printf("LoRa OK  433MHz SF%d BW%.0fk CR4/%d sync 0x%02X\n",
                LORA_SF, LORA_BW / 1000, LORA_CR, LORA_SYNC);
  Serial.println("Listening. The robot transmits every 2 seconds.");
  printHelp();
  printHeader();
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 's': case 'S': showStats(); printHeader(); break;
      case 'x': case 'X':
        Serial.println("\nhard-resetting LoRa...");
        digitalWrite(LORA_RST, LOW);  delay(20);
        digitalWrite(LORA_RST, HIGH); delay(50);
        loraOk = LoRa.begin(LORA_FREQ);
        if (loraOk) {
          LoRa.setSpreadingFactor(LORA_SF);
          LoRa.setSignalBandwidth(LORA_BW);
          LoRa.setCodingRate4(LORA_CR);
          LoRa.setSyncWord(LORA_SYNC);
          LoRa.enableCrc();
        }
        Serial.println(loraOk ? "LoRa restarted OK\n" : "LoRa still failing\n");
        printHeader();
        break;
      case 'h': case 'H': printHelp(); printHeader(); break;
      case 'c': case 'C':
        rxCount = lostCount = badSize = badMagic = 0;
        haveLastSeq = false;
        Serial.println("\ncounters cleared\n");
        printHeader();
        break;
      case 'r': case 'R':
        rawMode = !rawMode;
        Serial.println();
        Serial.println(rawMode ? "RAW HEX ON" : "RAW HEX OFF");
        if (!rawMode) printHeader();
        break;
    }
  }

  int sz = LoRa.parsePacket();
  if (sz <= 0) {
    // warn once a minute if the link has gone quiet
    if (rxCount > 0 && millis() - tLastPacket > 10000
        && millis() - tStatus > 60000) {
      tStatus = millis();
      Serial.printf("\n!! no packet for %lu s - out of range or robot off\n\n",
                    (millis() - tLastPacket) / 1000);
    }
    return;
  }

  lastRssi = LoRa.packetRssi();
  lastSnr  = LoRa.packetSnr();

  if (sz != sizeof(TelemetryPacket)) {
    badSize++;
    Serial.printf("\n!! wrong size: got %d, expected %d bytes\n",
                  sz, sizeof(TelemetryPacket));
    Serial.println("!! the struct here does not match the robot's\n");
    while (LoRa.available()) LoRa.read();
    return;
  }

  TelemetryPacket p;
  LoRa.readBytes((uint8_t*)&p, sizeof(p));

  if (p.magic != 0xA5) {
    badMagic++;
    return;                      // someone else's traffic on 433MHz
  }

  // Sequence numbers reveal losses. The robot increments seq every
  // packet, so a gap means packets we never heard.
  if (haveLastSeq) {
    uint8_t gap = (uint8_t)(p.seq - lastSeq);
    if (gap > 1) lostCount += (gap - 1);
  }
  lastSeq = p.seq;
  haveLastSeq = true;
  rxCount++;
  tLastPacket = millis();

  if (rawMode) {
    uint8_t* b = (uint8_t*)&p;
    Serial.printf("RX %d bytes: ", sz);
    for (int i = 0; i < sz; i++) Serial.printf("%02X ", b[i]);
    Serial.printf("  RSSI %d\n", lastRssi);
    return;
  }

  Serial.printf("%3u |", p.seq);
  for (int i = 0; i < 4; i++) Serial.printf(" %4u", p.gasPpm[i]);
  Serial.print(" |");
  for (int i = 0; i < 4; i++) Serial.printf(" %4u", p.gasMv[i]);
  Serial.printf(" | %4u %3u %3u | %5.1f %5.1f %5.1f | %5.1f %5u | %4d %4.1f",
                p.sonar[0], p.sonar[1], p.sonar[2],
                p.pitch10 / 10.0f, p.roll10 / 10.0f, p.heading10 / 10.0f,
                p.temp10 / 10.0f, p.pressHpa,
                lastRssi, lastSnr);

  if (p.flags & FLAG_WARMUP)      Serial.print("  WARMUP");
  if (!(p.flags & FLAG_BMP_OK))   Serial.print("  noBMP");
  if (!(p.flags & FLAG_MPU_OK))   Serial.print("  noMPU");
  Serial.println();
}

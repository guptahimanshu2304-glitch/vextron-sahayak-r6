/* =====================================================================
   SAHAYAK - LoRa DIAGNOSTIC
   Nothing but the LoRa module. Reads the SX1278 version register over
   raw SPI, bypassing the LoRa library entirely.

   This answers one question: is the chip alive and talking?

     0x12 = SX1276/77/78/79 responding correctly. Chip is fine, so any
            remaining problem is in the library setup, not the hardware.
     0x00 = MISO is stuck low. Wire not connected, or chip held in reset
            (RST pullup missing), or the chip is dead.
     0xFF = MISO is stuck high. Usually MISO not connected at all, or
            NSS never going low.
     anything else = noise on the bus, or MISO/MOSI swapped.

   ---------------------------------------------------------------------
   WIRING - disconnect everything except LoRa for this test.
   Unplug the sonars, the MQ-5, the BMP280 and the MPU6050. Fewer
   variables. You can put them back afterwards.

     VCC  -> 3.3V        NSS  -> G5
     GND  -> GND         SCK  -> G18
     RST  -> G14 / G33   MISO -> G19
     ANT  -> fitted      MOSI -> G23

   RST goes to a GPIO, not a 10k pullup, on BOTH boards:
     ground station -> G14      robot node -> G33
   Set TESTING_ROBOT below to match the board you are testing. The same
   RST pin is used by the main sketches, so nothing moves afterwards.

   ---------------------------------------------------------------------
   SERIAL: 115200 baud, "New Line"
     r  re-read the version register
     t  read ten times and check consistency
   ===================================================================== */

#include <SPI.h>

#define LORA_NSS   5
#define LORA_SCK  18
#define LORA_MISO 19
#define LORA_MOSI 23
// ===== PICK WHICH BOARD YOU ARE TESTING =====
// Ground station: RST on G14.  Robot node: RST on G33
// (G14 is the left sonar echo on the robot, so it cannot be used there).
#define TESTING_ROBOT 0     // 0 = ground station board, 1 = robot board
#if TESTING_ROBOT
  #define LORA_RST 33
#else
  #define LORA_RST 14
#endif
#define LORA_DIO0  4

#define REG_VERSION 0x42

uint8_t readRegister(uint8_t reg) {
  digitalWrite(LORA_NSS, LOW);
  SPI.transfer(reg & 0x7F);          // MSB low = read
  uint8_t v = SPI.transfer(0x00);
  digitalWrite(LORA_NSS, HIGH);
  return v;
}

void hardReset() {
  pinMode(LORA_RST, OUTPUT);
  digitalWrite(LORA_RST, LOW);
  delay(20);
  digitalWrite(LORA_RST, HIGH);
  delay(50);
}

void interpret(uint8_t v) {
  Serial.printf("REG_VERSION (0x42) = 0x%02X   ", v);
  switch (v) {
    case 0x12:
      Serial.println("SX1278 ALIVE AND RESPONDING");
      Serial.println();
      Serial.println("  The chip is fine and SPI works. Your wiring is good.");
      Serial.println("  Leave RST exactly where it is and flash the main");
      Serial.println("  sketch (ROBOT_NODE or GROUND_STATION) next.");
      break;
    case 0x00:
      Serial.println("MISO STUCK LOW");
      Serial.println();
      Serial.println("  Causes, in order of likelihood:");
      Serial.println("   1. MISO wire not actually connected to G19");
      Serial.printf("   2. Chip held in reset - RST wire not on G%d\n", LORA_RST);
      Serial.println("   3. VCC not reaching the module (meter it at 3.3V)");
      Serial.println("   4. Chip is dead");
      break;
    case 0xFF:
      Serial.println("MISO STUCK HIGH");
      Serial.println();
      Serial.println("  Causes, in order of likelihood:");
      Serial.println("   1. MISO not connected - the pin is floating");
      Serial.println("   2. NSS not on G5, so the chip never gets selected");
      Serial.println("   3. Module has no power");
      break;
    default:
      Serial.println("UNEXPECTED VALUE");
      Serial.println();
      Serial.println("  The bus is returning something, so there is partial");
      Serial.println("  contact. Most likely MISO and MOSI are swapped, or a");
      Serial.println("  jumper is loose. MISO=G19, MOSI=G23.");
  }
}

// Repeat the read several times at one safe speed. A chip that is
// alive answers identically every time. Intermittent values mean a
// loose wire rather than a dead module.
//
// NOTE: the earlier version of this sketch scanned every SPI speed and
// mode by calling SPI.end() and SPI.begin() twenty times. That locks up
// the ESP32 SPI peripheral and reboots the board. This replaces it.
void repeatRead() {
  Serial.println();
  Serial.println("--- TEN CONSECUTIVE READS ---");
  uint8_t first = 0;
  bool consistent = true;
  for (int i = 0; i < 10; i++) {
    hardReset();
    delay(10);
    uint8_t v = readRegister(REG_VERSION);
    if (i == 0) first = v;
    else if (v != first) consistent = false;
    Serial.printf("  read %2d -> 0x%02X\n", i + 1, v);
    delay(50);
  }
  Serial.println();
  if (first == 0x12 && consistent) {
    Serial.println("  Ten identical 0x12 reads. This module is GOOD.");
    Serial.println("  Leave the wiring as is and flash the main sketch.");
  } else if (!consistent) {
    Serial.println("  Values CHANGED between reads. That is a loose wire,");
    Serial.println("  not a dead chip. Reseat every jumper at both ends,");
    Serial.println("  especially MISO and the module's own header pins.");
  } else {
    Serial.printf("  Ten identical 0x%02X reads - consistently wrong.\n", first);
    Serial.println("  A steady wrong value points at wiring or a dead chip,");
    Serial.println("  not a timing problem. Work through the causes above.");
  }
  Serial.println("-----------------------------");
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(400);

  Serial.println();
  Serial.println("========================================");
  Serial.println("  SAHAYAK : LoRa SPI diagnostic");
  Serial.println("========================================");
  Serial.println("Reading the SX1278 version register directly.");
  Serial.println("The LoRa library is not involved in this test.");
  Serial.println();
  Serial.printf("NSS=G%d  SCK=G%d  MISO=G%d  MOSI=G%d  RST=G%d\n",
                LORA_NSS, LORA_SCK, LORA_MISO, LORA_MOSI, LORA_RST);
  Serial.println();

  pinMode(LORA_NSS, OUTPUT);
  digitalWrite(LORA_NSS, HIGH);

  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));

  hardReset();
  delay(10);

  interpret(readRegister(REG_VERSION));

  Serial.println();
  Serial.println("  r = re-read once     t = read ten times");
  Serial.println();
}

void loop() {
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == 'r' || c == 'R') {
    hardReset();
    delay(10);
    Serial.println();
    interpret(readRegister(REG_VERSION));
    Serial.println();
  } else if (c == 't' || c == 'T') {
    repeatRead();
  }
}

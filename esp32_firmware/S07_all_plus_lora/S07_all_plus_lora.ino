/* =====================================================================
   SAHAYAK S07 - BMP280 + MPU6050 + MQ-5 + 3x HC-SR04 + LoRa
   Seven devices, one sketch. The full ESP32 sensor suite.
   ---------------------------------------------------------------------

   NEW WIRING - add the LoRa module, keep everything else untouched

     LoRa VCC  -> 3.3V rail      <-- 3.3V ONLY. 5V destroys it instantly.
     LoRa GND  -> GND rail
     LoRa NSS  -> G5
     LoRa SCK  -> G18
     LoRa MISO -> G19
     LoRa MOSI -> G23
     LoRa DIO0 -> G4
     LoRa RST  -> 3.3V through a 10k resistor  (NOT a GPIO)
     LoRa ANT  -> antenna, fitted BEFORE power

   ============================================================
   TWO WAYS TO DESTROY THIS MODULE IN THE FIRST MINUTE
     1. VCC ON 5V. The RA-02 has no onboard regulator. Your breadboard
        now carries both rails and the 5V one is right there feeding the
        MQ-5 and the sonars. Meter the rail before plugging in.
     2. TRANSMITTING WITH NO ANTENNA. Unterminated RF reflects back into
        the power amplifier and cooks it. Antenna on first, always.
   ============================================================

   RST is tied high in hardware, so the code uses LoRa.setPins(5, -1, 4)
   where -1 means "no GPIO controls reset".

   ---------------------------------------------------------------------
   WHAT THIS TEST CAN AND CANNOT PROVE
   With one module you can prove: the module is alive, correctly wired,
   the SPI bus works, the radio configures, and packets are being
   transmitted. That is a real milestone.

   You CANNOT prove the link works until you have a second LoRa + ESP32
   acting as a ground station. Transmission with nobody listening looks
   identical to a working link from this end.

   ---------------------------------------------------------------------
   RADIO SETTINGS - the ground station must match ALL of these exactly
   or you get silence and will think the hardware is broken:
     433 MHz ? SF9 ? BW 125 kHz ? CR 4/5 ? sync word 0x53 ? CRC on
   SF9/BW125 gives ~1.76 kbps and ~100 ms airtime for a 24 byte packet.

   ---------------------------------------------------------------------
   LIBRARY TO ADD
     LoRa  by Sandeep Mistry     <-- this exact one. Several libraries
     share the name "LoRa" and the others have different function
     signatures, so this sketch will not compile against them.

   ---------------------------------------------------------------------
   SERIAL: 115200 baud, line ending "New Line"
     c calibrate MQ-5    g recalibrate gyro   z zero heading
     b gas baseline      r raw gas dump       s I2C scan
     i identities        t send a LoRa test packet now
     l LoRa status       p cycle plotter      h help
   ===================================================================== */

#include <Wire.h>
#include <SPI.h>
#include <LoRa.h>
#include <Adafruit_BMP280.h>
#include <Adafruit_MPU6050.h>

// ================= YOU EDIT THESE TWO =================
#define VCC_GAS        4.70f
#define DIVIDER_SCALE  2.000f
// ======================================================

#define I2C_SDA      21
#define I2C_SCL      22
#define MQ5_PIN      36
#define TRIG_PIN      2
#define ECHO_FRONT   13
#define ECHO_LEFT    14
#define ECHO_RIGHT   27

#define LORA_NSS      5
#define LORA_DIO0     4
#define LORA_FREQ   433E6
#define LORA_SF     9
#define LORA_BW     125E3
#define LORA_CR     5
#define LORA_SYNC   0x53          // 'S'. Must match the ground station.
#define LORA_TXPWR  17            // dBm. 20 is possible but runs hot.
#define LORA_TX_PERIOD_MS 2000

#define BMP_ADDR  0x76
#define MPU_ADDR  0x68

#define RL_OHM              1000.0f
#define MQ5_CLEAN_AIR_RATIO 6.5f
#define MQ5_CURVE_A         177.65f
#define MQ5_CURVE_B         -2.560f
#define GAS_WARMUP_MS       180000UL

#define SONAR_COUNT      3
#define SONAR_PERIOD_MS  60
#define ECHO_TIMEOUT_US  25000UL
#define MAX_JUMP_CM      50
#define OUT_OF_RANGE     255

Adafruit_BMP280  bmp;
Adafruit_MPU6050 mpu;
bool bmpOk = false, mpuOk = false, loraOk = false;

float pitch = 0, roll = 0, heading = 0;
float gyroXbias = 0, gyroYbias = 0, gyroZbias = 0;
float gasMv = 0, gasFiltered = 0, gasBaseline = 0, Ro = 0;
bool  gasCalibrated = false;
float tempC = 0, pressHpa = 0;

const uint8_t echoPins[SONAR_COUNT] = { ECHO_FRONT, ECHO_LEFT, ECHO_RIGHT };
volatile uint32_t echoRise[SONAR_COUNT], echoWidth[SONAR_COUNT];
volatile bool     echoDone[SONAR_COUNT];
uint8_t sonarHist[SONAR_COUNT][3], sonarHistIdx = 0;
uint8_t sonarLastGood[SONAR_COUNT], distance[SONAR_COUNT];
bool sonarWaiting = false;

uint8_t  txSeq = 0;
uint32_t txCount = 0, rxCount = 0;
int      lastRssi = 0;
float    lastSnr = 0;

uint8_t plotMode = 0;
unsigned long tImu = 0, tGas = 0, tEnv = 0, tSonar = 0, tPrint = 0, tLora = 0;

// ================= LoRa packet, 24 bytes fixed =================
// Fixed-width binary, not JSON. JSON would be 300+ bytes and would not
// fit the airtime budget at 1.76 kbps.
#pragma pack(push, 1)
struct TelemetryPacket {
  uint8_t  verType;      // version + message type
  uint8_t  seq;
  uint8_t  ackSeq;       // last command seq seen - this IS the ack
  int32_t  lat;          // GPS lives on the Pi, zero for now
  int32_t  lon;
  uint8_t  heading;      // degrees / 2
  uint8_t  gas[4];       // scaled 0-255 index per sensor
  uint8_t  minSonar;     // cm, 255 = clear
  uint8_t  battery;      // (volts - 9.0) * 20
  uint16_t flags;
  uint8_t  victims;
  uint8_t  uptimeMin;
  uint16_t reserved;
};
#pragma pack(pop)

// ================= I2C =================
uint8_t readReg(uint8_t addr, uint8_t reg) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return 0xFF;
  Wire.requestFrom(addr, (uint8_t)1);
  if (!Wire.available()) return 0xFF;
  return Wire.read();
}

void i2cScan() {
  Serial.println();
  Serial.println("--- I2C SCAN ---");
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  0x%02X", a);
      if (a == 0x76 || a == 0x77) Serial.print("   <- BMP280");
      if (a == 0x68)              Serial.print("   <- MPU6050");
      Serial.println();
      found++;
    }
  }
  Serial.printf("  %d device(s)\n", found);
  Serial.println("----------------");
  Serial.println();
}

void identify() {
  Serial.println();
  Serial.println("--- CHIP IDENTITIES ---");
  uint8_t bmpId = readReg(BMP_ADDR, 0xD0);
  Serial.printf("BMP280 @0x%02X  ID=0x%02X  ", BMP_ADDR, bmpId);
  if (bmpId == 0x58)      Serial.println("BMP280, correct");
  else if (bmpId == 0x60) Serial.println("BME280 - needs the BME library");
  else if (bmpId == 0xFF) Serial.println("no response");
  else                    Serial.println("unexpected part");

  uint8_t who = readReg(MPU_ADDR, 0x75);
  Serial.printf("MPU    @0x%02X  ID=0x%02X  ", MPU_ADDR, who);
  switch (who) {
    case 0x68: Serial.println("MPU6050, genuine"); break;
    case 0x70: Serial.println("*** MPU6500, not 6050 ***"); break;
    case 0x71: Serial.println("*** MPU9250, not 6050 ***"); break;
    case 0xFF: Serial.println("no response"); break;
    default:   Serial.println("unknown clone"); break;
  }
  Serial.println("-----------------------");
  Serial.println();
}

// ================= SONAR =================
void IRAM_ATTR echoISR(int i) {
  if (digitalRead(echoPins[i])) echoRise[i] = micros();
  else { echoWidth[i] = micros() - echoRise[i]; echoDone[i] = true; }
}
void IRAM_ATTR isrF() { echoISR(0); }
void IRAM_ATTR isrL() { echoISR(1); }
void IRAM_ATTR isrR() { echoISR(2); }

uint8_t med3(uint8_t a, uint8_t b, uint8_t c) {
  if (a > b) { uint8_t t = a; a = b; b = t; }
  if (b > c) { uint8_t t = b; b = c; c = t; }
  if (a > b) { uint8_t t = a; a = b; b = t; }
  return b;
}

void sonarTask() {
  unsigned long now = millis();

  if (!sonarWaiting && now - tSonar >= SONAR_PERIOD_MS) {
    tSonar = now;
    for (int i = 0; i < SONAR_COUNT; i++) echoDone[i] = false;
    digitalWrite(TRIG_PIN, LOW);  delayMicroseconds(2);
    digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);
    sonarWaiting = true;
    return;
  }

  if (sonarWaiting && now - tSonar >= 30) {
    sonarWaiting = false;
    for (int i = 0; i < SONAR_COUNT; i++) {
      uint8_t cm = OUT_OF_RANGE;
      if (echoDone[i] && echoWidth[i] < ECHO_TIMEOUT_US) {
        uint32_t raw = echoWidth[i] / 58;
        cm = (raw < 2 || raw > 400) ? OUT_OF_RANGE : (uint8_t)raw;
      }
      if (sonarLastGood[i] != OUT_OF_RANGE && cm != OUT_OF_RANGE) {
        int d = (int)cm - (int)sonarLastGood[i];
        if (d > MAX_JUMP_CM || d < -MAX_JUMP_CM) cm = sonarLastGood[i];
      }
      sonarHist[i][sonarHistIdx] = cm;
      distance[i] = med3(sonarHist[i][0], sonarHist[i][1], sonarHist[i][2]);
      if (distance[i] != OUT_OF_RANGE) sonarLastGood[i] = distance[i];
    }
    sonarHistIdx = (sonarHistIdx + 1) % 3;
  }
}

// ================= MQ-5 =================
float readGasMv() {
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) sum += analogReadMilliVolts(MQ5_PIN);
  return (sum / 16.0f) * DIVIDER_SCALE;
}

float rsFromMv(float mv) {
  float v = mv / 1000.0f;
  if (v < 0.01f) v = 0.01f;
  if (v > VCC_GAS - 0.01f) v = VCC_GAS - 0.01f;
  return RL_OHM * (VCC_GAS - v) / v;
}

float gasPpm() {
  if (!gasCalibrated || Ro <= 0) return -1;
  float ratio = rsFromMv(gasFiltered) / Ro;
  if (ratio <= 0) return 0;
  return MQ5_CURVE_A * pow(ratio, MQ5_CURVE_B);
}

void calibrateGas() {
  if (millis() < GAS_WARMUP_MS)
    Serial.println("\n!! Still warming up. Redo with 'c' after 3 min.");
  Serial.print("\nCalibrating MQ-5 in clean air");
  float rsSum = 0;
  const int N = 100;
  for (int i = 0; i < N; i++) {
    rsSum += rsFromMv(readGasMv());
    if (i % 20 == 0) Serial.print('.');
    delay(30);
  }
  Ro = (rsSum / N) / MQ5_CLEAN_AIR_RATIO;
  gasCalibrated = true;
  gasBaseline = gasFiltered;
  Serial.printf(" done\nRo = %.0f ohm   <-- WRITE THIS DOWN\n\n", Ro);
}

void rawGasDump() {
  uint32_t mvPin = analogReadMilliVolts(MQ5_PIN);
  Serial.println();
  Serial.println("--- MQ-5 RAW ---");
  Serial.printf("mV at pin  : %lu\n", (unsigned long)mvPin);
  Serial.printf("mV at AOUT : %.0f\n", mvPin * DIVIDER_SCALE);
  Serial.printf("Rs         : %.0f ohm\n", rsFromMv(mvPin * DIVIDER_SCALE));
  if (mvPin < 30) {
    Serial.println("  * Near zero. AOUT loose or divider flipped.");
  } else if (mvPin > 3150) {
    Serial.println("  * AT THE CEILING. UNPLUG NOW.");
  } else {
    Serial.println("  * In range. Wiring looks correct.");
  }
  Serial.println("----------------");
  Serial.println();
}

// ================= IMU =================
void calibrateGyro() {
  if (!mpuOk) return;
  Serial.print("\nGyro bias - DO NOT MOVE THE BOARD");
  float sx = 0, sy = 0, sz = 0;
  const int N = 300;
  for (int i = 0; i < N; i++) {
    sensors_event_t a, g, t;
    mpu.getEvent(&a, &g, &t);
    sx += g.gyro.x; sy += g.gyro.y; sz += g.gyro.z;
    if (i % 60 == 0) Serial.print('.');
    delay(5);
  }
  gyroXbias = sx / N; gyroYbias = sy / N; gyroZbias = sz / N;
  Serial.printf(" done  (z bias %.5f rad/s)\n\n", gyroZbias);
}

// ================= LoRa =================
uint8_t gasIndex(float ppm, float alertLevel) {
  float f = ppm / (alertLevel * 2.0f) * 255.0f;
  if (f < 0) f = 0;
  if (f > 255) f = 255;
  return (uint8_t)f;
}

void loraSend() {
  if (!loraOk) return;
  TelemetryPacket p = {};
  p.verType  = (1 << 4) | 0x1;
  p.seq      = txSeq++;
  p.ackSeq   = 0;
  p.lat      = 0;
  p.lon      = 0;
  p.heading  = (uint8_t)(heading / 2);
  p.gas[0]   = gasIndex(gasCalibrated ? gasPpm() : 0, 1000);
  p.gas[1]   = 0; p.gas[2] = 0; p.gas[3] = 0;
  p.minSonar = min(distance[0], min(distance[1], distance[2]));
  p.battery  = (uint8_t)((11.4f - 9.0f) * 20);
  p.flags    = (bmpOk ? 1 : 0) | (mpuOk ? 2 : 0);
  p.victims  = 0;
  p.uptimeMin = millis() / 60000;

  LoRa.beginPacket();
  LoRa.write((uint8_t*)&p, sizeof(p));
  LoRa.endPacket(true);        // async: does not stall the sensor loop
  txCount++;
}

void loraListen() {
  if (!loraOk) return;
  int sz = LoRa.parsePacket();
  if (sz <= 0) return;
  lastRssi = LoRa.packetRssi();
  lastSnr  = LoRa.packetSnr();
  rxCount++;
  Serial.printf("\n>> LoRa RX %d bytes  RSSI=%d  SNR=%.1f\n", sz, lastRssi, lastSnr);
  while (LoRa.available()) LoRa.read();
}

void loraStatus() {
  Serial.println();
  Serial.println("--- LoRa STATUS ---");
  Serial.printf("module     : %s\n", loraOk ? "OK" : "NOT STARTED");
  Serial.printf("packets TX : %lu\n", (unsigned long)txCount);
  Serial.printf("packets RX : %lu\n", (unsigned long)rxCount);
  Serial.printf("packet size: %d bytes\n", sizeof(TelemetryPacket));
  Serial.printf("settings   : 433MHz SF%d BW%.0fk CR4/%d sync 0x%02X\n",
                LORA_SF, LORA_BW / 1000, LORA_CR, LORA_SYNC);
  if (rxCount == 0)
    Serial.println("No RX yet - expected until a ground station exists.");
  Serial.println("-------------------");
  Serial.println();
}

// ================= UI =================
void printHelp() {
  Serial.println();
  Serial.println("  c calibrate MQ-5   g recalibrate gyro   z zero heading");
  Serial.println("  b gas baseline     r raw gas dump       s I2C scan");
  Serial.println("  i identities       t LoRa test packet   l LoRa status");
  Serial.println("  p cycle plotter    h help");
  Serial.println();
}

void printHeader() {
  Serial.println();
  Serial.println("t(s) gas_mV CH4ppm | front left right | pitch roll  head | tempC   hPa | TX");
}

void setup() {
  Serial.begin(115200);
  delay(300);
  analogReadResolution(12);

  Serial.println();
  Serial.println("=========================================================");
  Serial.println("  SAHAYAK S07 : BMP280 + MPU6050 + MQ-5 + sonar + LoRa");
  Serial.println("=========================================================");

  pinMode(TRIG_PIN, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);
  for (int i = 0; i < SONAR_COUNT; i++) {
    pinMode(echoPins[i], INPUT);
    distance[i] = OUT_OF_RANGE;
    sonarLastGood[i] = OUT_OF_RANGE;
    for (int j = 0; j < 3; j++) sonarHist[i][j] = OUT_OF_RANGE;
  }
  attachInterrupt(digitalPinToInterrupt(ECHO_FRONT), isrF, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ECHO_LEFT),  isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ECHO_RIGHT), isrR, CHANGE);
  Serial.println("Sonar   : 3 sensors, shared TRIG on G2");

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);
  i2cScan();
  identify();

  bmpOk = bmp.begin(BMP_ADDR);
  Serial.printf("BMP280  : %s\n", bmpOk ? "OK" : "FAILED (try 0x77)");
  if (bmpOk)
    bmp.setSampling(Adafruit_BMP280::MODE_NORMAL,
                    Adafruit_BMP280::SAMPLING_X2,
                    Adafruit_BMP280::SAMPLING_X16,
                    Adafruit_BMP280::FILTER_X16,
                    Adafruit_BMP280::STANDBY_MS_500);

  mpuOk = mpu.begin(MPU_ADDR, &Wire);
  Serial.printf("MPU6050 : %s\n", mpuOk ? "OK" : "FAILED");
  if (mpuOk) {
    mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    calibrateGyro();
  }

  // ---- LoRa ----
  // RST = -1 because RST is tied high through the 10k, not on a GPIO.
  Serial.println("LoRa    : starting (antenna fitted?)");
  LoRa.setPins(LORA_NSS, -1, LORA_DIO0);
  loraOk = LoRa.begin(LORA_FREQ);
  if (loraOk) {
    LoRa.setSpreadingFactor(LORA_SF);
    LoRa.setSignalBandwidth(LORA_BW);
    LoRa.setCodingRate4(LORA_CR);
    LoRa.setSyncWord(LORA_SYNC);
    LoRa.setTxPower(LORA_TXPWR);
    LoRa.enableCrc();
    Serial.printf("LoRa    : OK  433MHz SF%d  %d byte packets\n",
                  LORA_SF, sizeof(TelemetryPacket));
  } else {
    Serial.println("LoRa    : FAILED");
    Serial.println("  Check, in order:");
    Serial.println("   1. Is VCC on 3.3V and NOT 5V?");
    Serial.println("   2. Is RST tied to 3.3V through the 10k?");
    Serial.println("   3. Are MISO and MOSI swapped?");
    Serial.println("   4. Is NSS on G5?");
  }

  gasFiltered = readGasMv();
  gasBaseline = gasFiltered;
  Serial.println("MQ-5    : reading (3 min warm-up, drift is normal)");

  printHelp();
  printHeader();
  tImu = millis();
}

void loop() {
  unsigned long now = millis();

  if (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'c': case 'C': calibrateGas();  printHeader(); break;
      case 'g': case 'G': calibrateGyro(); printHeader(); break;
      case 'z': case 'Z': heading = 0; Serial.println("\nheading zeroed"); break;
      case 'b': case 'B':
        gasBaseline = gasFiltered;
        Serial.printf("\ngas baseline reset to %.0f mV\n", gasBaseline);
        break;
      case 'r': case 'R': rawGasDump(); printHeader(); break;
      case 's': case 'S': i2cScan();    printHeader(); break;
      case 'i': case 'I': identify();   printHeader(); break;
      case 'l': case 'L': loraStatus(); printHeader(); break;
      case 't': case 'T':
        loraSend();
        Serial.printf("\nLoRa test packet sent, seq=%u total=%lu\n\n",
                      txSeq, (unsigned long)txCount);
        break;
      case 'h': case 'H': printHelp();  printHeader(); break;
      case 'p': case 'P':
        plotMode = (plotMode + 1) % 4;
        Serial.println();
        if (plotMode == 0)      { Serial.println("TABLE VIEW"); printHeader(); }
        else if (plotMode == 1)   Serial.println("PLOT: gas");
        else if (plotMode == 2)   Serial.println("PLOT: orientation");
        else                      Serial.println("PLOT: sonar");
        break;
    }
  }

  sonarTask();

  if (mpuOk && now - tImu >= 20) {
    float dt = (now - tImu) / 1000.0f;
    tImu = now;
    sensors_event_t a, g, t;
    mpu.getEvent(&a, &g, &t);
    float accPitch = atan2(-a.acceleration.x,
                     sqrt(a.acceleration.y * a.acceleration.y +
                          a.acceleration.z * a.acceleration.z)) * 57.2958f;
    float accRoll  = atan2(a.acceleration.y, a.acceleration.z) * 57.2958f;
    pitch = 0.98f * (pitch + (g.gyro.y - gyroYbias) * 57.2958f * dt) + 0.02f * accPitch;
    roll  = 0.98f * (roll  + (g.gyro.x - gyroXbias) * 57.2958f * dt) + 0.02f * accRoll;
    heading += (g.gyro.z - gyroZbias) * 57.2958f * dt;
    while (heading >= 360) heading -= 360;
    while (heading < 0)    heading += 360;
  }

  if (now - tGas >= 100) {
    tGas = now;
    gasMv = readGasMv();
    gasFiltered = gasFiltered * 0.7f + gasMv * 0.3f;
  }

  if (bmpOk && now - tEnv >= 500) {
    tEnv = now;
    tempC    = bmp.readTemperature();
    pressHpa = bmp.readPressure() / 100.0f;
  }

  // LoRa transmits every 2s, listens the rest of the time.
  // The SX1278 cannot receive while transmitting - it is half duplex.
  if (loraOk) {
    if (now - tLora >= LORA_TX_PERIOD_MS) {
      tLora = now;
      loraSend();
    } else {
      loraListen();
    }
  }

  if (now - tPrint < 500) return;
  tPrint = now;

  if (plotMode == 1) {
    Serial.printf("gas_mV:%.0f\tdelta:%.0f\n", gasFiltered, gasFiltered - gasBaseline);
    return;
  }
  if (plotMode == 2) {
    Serial.printf("pitch:%.1f\troll:%.1f\thead:%.1f\n", pitch, roll, heading);
    return;
  }
  if (plotMode == 3) {
    Serial.printf("front:%d\tleft:%d\tright:%d\n",
                  distance[0], distance[1], distance[2]);
    return;
  }

  Serial.printf("%4lu %6.0f ", now / 1000, gasFiltered);
  if (gasCalibrated) Serial.printf("%6.0f ", gasPpm());
  else               Serial.print("   --- ");
  Serial.printf("| %5d %4d %5d | %5.1f %5.1f %5.1f | %6.2f %6.1f | %lu",
                distance[0], distance[1], distance[2],
                pitch, roll, heading, tempC, pressHpa,
                (unsigned long)txCount);

  if (now < GAS_WARMUP_MS) Serial.printf("  WARMUP %lus", (GAS_WARMUP_MS - now) / 1000);
  else if (!gasCalibrated) Serial.print("  press 'c'");
  Serial.println();
}

/* =====================================================================
   SAHAYAK - ROBOT NODE
   Nine sensors + LoRa transmitter. Flash this on the ROBOT ESP32.

   The matching GROUND_STATION sketch goes on the second ESP32. The
   packet struct and every radio setting must be IDENTICAL in both or
   you get total silence that looks exactly like broken hardware.

     4x gas     MQ-5, MQ-6, MQ-7, MQ-135      analog, 5V
     3x sonar   front, left, right            digital, 5V
     1x BMP280  temperature + pressure        I2C, 3.3V
     1x MPU6050 orientation                   I2C, 3.3V

   Your measured calibration values are already in. Nothing to edit.
   ---------------------------------------------------------------------

   PIN MAP - silkscreen name, then the number used in code

     MQ-5     SP    IO36    divider 10k/10k    5V
     MQ-6     G34   IO34    divider 10k/10k    5V
     MQ-7     SN    IO39    divider 10k/10k    5V
     MQ-135   G35   IO35    divider 10k/10k    5V
     TRIG     G2    IO2     shared, NO divider 5V
     ECHO F   G13   IO13    divider 10k/10k
     ECHO L   G14   IO14    divider 10k/10k
     ECHO R   G27   IO27    divider 10k/10k
     SDA      G21   IO21    direct             3.3V
     SCL      G22   IO22    direct             3.3V

   If your board has no G2, TRIG can be any free output - G32 or G33
   work. Change TRIG_PIN below and nothing else.

   ---------------------------------------------------------------------
   TWO SUPPLY RAILS, ONE GROUND

     5V rail  (XL4016)  -> 4 gas sensors, 3 sonars
     3.3V     (ESP32 3V3 pin) -> BMP280, MPU6050
     GND rail -> everything, shared

   BMP280 and MPU6050 are 3.3V parts. Putting them on the 5V rail that
   is sitting right next to them will destroy them. The gas sensors are
   the opposite - they need 5V or the heater never reaches temperature.

   ---------------------------------------------------------------------
   MEASURED VALUES FROM YOUR BENCH
     supply   5.08 V at the XL4016 output
     divider  10k / 10k, scale 2.000
     RL       10k on every MQ module (NOT the 1k guides assume)
     Ro       MQ-5 3987, MQ-6 4444, MQ-7 1359, MQ-135 19113

   These Ro values are PROVISIONAL until 24-48h of burn-in. They have
   already moved once. Recalibrate with 'c' afterwards and update the
   RO_ defines with the settled numbers.

   ---------------------------------------------------------------------
   I2C RUNS AT 100kHz, NOT 400kHz
   Two modules on breadboard jumpers is marginal at 400kHz. A disturbed
   startup read leaves the BMP280 with corrupt calibration coefficients,
   which produces readings that are stable but wrong - the 23C / 669hPa
   symptom. 100kHz is far more tolerant and costs nothing, since these
   sensors only update at 2Hz.

   ---------------------------------------------------------------------
   MQ-7 runs constant-on - no heater MOSFET fitted. Its CO figure is a
   RELATIVE indicator, not calibrated ppm. Label it that way.

   MQ-135 is broad air quality - ammonia, NOx, benzene, alcohol, smoke
   together. It is NOT a CO2 sensor. Never label it "CO2 ppm".

   HEADING drifts. There is no magnetometer to correct the gyro, so it
   wanders a few degrees per minute. Pitch and roll do NOT drift because
   gravity corrects them through the accelerometer. That drift is the
   concrete reason SAHAYAK is teleoperated rather than autonomous.

   ---------------------------------------------------------------------
   LIBRARIES
     Adafruit BMP280 Library
     Adafruit MPU6050
     Adafruit Unified Sensor

   ---------------------------------------------------------------------
   SERIAL: 115200 baud, line ending "New Line"
     c calibrate all gas    1 2 3 4  calibrate one
     g recalibrate gyro     z zero heading
     w Ro table             b reset baselines
     s I2C scan             i chip identities
     r raw diagnostic       p cycle plotter     h help
   ===================================================================== */

#include <Wire.h>
#include <SPI.h>
#include <LoRa.h>
#include <Adafruit_BMP280.h>
#include <Adafruit_MPU6050.h>

// ================= SUPPLY - MEASURED =================
#define VCC_GAS        5.08f
#define DIVIDER_SCALE  2.000f
// =====================================================

// ============ Ro - MEASURED, PROVISIONAL =============
#define RO_MQ5      3987.0f
#define RO_MQ6      4444.0f
#define RO_MQ7      1359.0f
#define RO_MQ135   19113.0f
#define RL_ALL     10000.0f
// =====================================================

#define TRIG_PIN      2        // change to 32 or 33 if your board has no G2
#define ECHO_FRONT   13
#define ECHO_LEFT    14
#define ECHO_RIGHT   27
#define I2C_SDA      21
#define I2C_SCL      22
#define BMP_ADDR   0x77        // YOUR board is at 0x77, not the common 0x76

// ================= LoRa - MUST MATCH GROUND STATION =================
#define LORA_NSS      5
#define LORA_DIO0     4
#define LORA_RST     33    // GPIO-controlled reset.
// NOT G14 on this board - G14 is the LEFT SONAR ECHO. G33 is free until
// the motor driver arrives; if you need G33 back, either move RST to
// another free pin or go back to the 10k pullup to 3.3V.
#define LORA_FREQ  433E6
#define LORA_SF       9
#define LORA_BW    125E3
#define LORA_CR       5
#define LORA_SYNC  0x53
#define LORA_TXPWR   10    // 10 dBm for bench testing - same as the ping test that
                           // worked. Raise to 17 for the long-range test.
#define LORA_TX_PERIOD_MS 2000
// RST on a GPIO lets the code reset the module if it ever locks up,
// which a fixed 10k pullup cannot do. Costs one pin.
// ====================================================================
#define MPU_ADDR   0x68

#define WARMUP_MS   180000UL
#define GAS_SAMPLE_MS  100
#define IMU_PERIOD_MS   20
#define ENV_PERIOD_MS  500
#define PRINT_MS       500

#define GAS_COUNT        4
#define SONAR_COUNT      3
#define SONAR_PERIOD_MS 60
#define ECHO_TIMEOUT_US 25000UL
#define MAX_JUMP_CM     50
#define OUT_OF_RANGE   255

// ============ PACKET - COPY THIS EXACTLY INTO THE GROUND STATION ====
// Fixed-width binary. JSON would be 300+ bytes and will not fit the
// airtime budget at SF9.
#pragma pack(push, 1)
struct TelemetryPacket {
  uint8_t  magic;        // 0xA5, sanity check on the far end
  uint8_t  seq;          // wraps at 255, used to count lost packets
  uint16_t gasPpm[4];    // MQ5 MQ6 MQ7 MQ135, actual ppm
  uint16_t gasMv[4];     // raw millivolts, useful before burn-in settles
  uint8_t  sonar[3];     // cm, 255 = out of range
  int16_t  pitch10;      // degrees x10
  int16_t  roll10;
  int16_t  heading10;
  int16_t  temp10;       // celsius x10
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
uint8_t  txSeq = 0;
uint32_t txCount = 0;
unsigned long tLora = 0;

struct Gas {
  const char* name;
  uint8_t     pin;
  const char* silk;
  float       rl, cleanRatio, curveA, curveB, roRef;
  float       Ro, mvFiltered, baseline;
  bool        calibrated;
};

Gas gas[GAS_COUNT] = {
  { "MQ5",   36, "SP",  RL_ALL,  6.5f,  177.65f,  -2.560f, RO_MQ5,   RO_MQ5,   0, 0, true },
  { "MQ6",   34, "G34", RL_ALL, 10.0f, 1009.20f,  -2.350f, RO_MQ6,   RO_MQ6,   0, 0, true },
  { "MQ7",   39, "SN",  RL_ALL, 27.0f,   99.042f, -1.518f, RO_MQ7,   RO_MQ7,   0, 0, true },
  { "MQ135", 35, "G35", RL_ALL,  3.6f,  110.47f,  -2.862f, RO_MQ135, RO_MQ135, 0, 0, true },
};

const uint8_t echoPins[SONAR_COUNT]  = { ECHO_FRONT, ECHO_LEFT, ECHO_RIGHT };
const char*   sonarName[SONAR_COUNT] = { "front", "left", "right" };

volatile uint32_t echoRise[SONAR_COUNT], echoWidth[SONAR_COUNT];
volatile bool     echoDone[SONAR_COUNT];
uint8_t sonarHist[SONAR_COUNT][3], sonarHistIdx = 0;
uint8_t sonarLastGood[SONAR_COUNT], distance[SONAR_COUNT];
bool sonarWaiting = false;

Adafruit_BMP280  bmp;
Adafruit_MPU6050 mpu;
bool bmpOk = false, mpuOk = false;
float pitch = 0, roll = 0, heading = 0;
float gyroXbias = 0, gyroYbias = 0, gyroZbias = 0;
float tempC = 0, pressHpa = 0;

uint8_t plotMode = 0;
unsigned long tGas = 0, tSonar = 0, tImu = 0, tEnv = 0, tPrint = 0;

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
  if (found == 0)
    Serial.println("  Nothing. Check 3V3, GND, and that SDA/SCL are not swapped.");
  else if (found == 1)
    Serial.println("  Only one. The other module's ground is the usual culprit.");
  Serial.println("----------------");
  Serial.println();
}

void identify() {
  Serial.println();
  Serial.println("--- CHIP IDENTITIES ---");
  uint8_t bmpId = readReg(BMP_ADDR, 0xD0);
  Serial.printf("BMP280 @0x%02X  ID=0x%02X  ", BMP_ADDR, bmpId);
  if (bmpId == 0x58)      Serial.println("BMP280, correct for this sketch");
  else if (bmpId == 0x60) Serial.println("BME280 - has humidity, needs the BME library");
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

// ================= GAS =================
float readMv(uint8_t pin) {
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) sum += analogReadMilliVolts(pin);
  return (sum / 16.0f) * DIVIDER_SCALE;
}

float rsFrom(float mv, float rl) {
  float v = mv / 1000.0f;
  if (v < 0.01f) v = 0.01f;
  if (v > VCC_GAS - 0.01f) v = VCC_GAS - 0.01f;
  return rl * (VCC_GAS - v) / v;
}

float ppmOf(int i) {
  if (!gas[i].calibrated || gas[i].Ro <= 0) return -1;
  float ratio = rsFrom(gas[i].mvFiltered, gas[i].rl) / gas[i].Ro;
  if (ratio <= 0) return 0;
  return gas[i].curveA * pow(ratio, gas[i].curveB);
}

void calibrateOne(int i) {
  if (millis() < WARMUP_MS)
    Serial.println("\n!! Warm-up not finished - Ro measured now will be wrong.");
  Serial.printf("\nCalibrating %s in clean air", gas[i].name);
  float rsSum = 0;
  const int N = 100;
  for (int n = 0; n < N; n++) {
    rsSum += rsFrom(readMv(gas[i].pin), gas[i].rl);
    if (n % 20 == 0) Serial.print('.');
    delay(30);
  }
  gas[i].Ro = (rsSum / N) / gas[i].cleanRatio;
  gas[i].calibrated = true;
  gas[i].baseline = gas[i].mvFiltered;
  Serial.printf(" done\n  %s Ro = %.0f ohm   (was %.0f)\n",
                gas[i].name, gas[i].Ro, gas[i].roRef);
  float r = gas[i].Ro / gas[i].roRef;
  if (r > 0.5f && r < 2.0f)   Serial.println("  -> in range, looks good");
  else if (gas[i].Ro < 1000)  Serial.println("  -> TOO LOW, sensor was gassed. Redo in clean air.");
  else                        Serial.println("  -> well off, was the reading stable?");
}

void showRoTable() {
  Serial.println();
  Serial.println("--- Ro TABLE ---");
  Serial.println("sensor   pin  silk   RL      Ro now    at flash");
  for (int i = 0; i < GAS_COUNT; i++)
    Serial.printf("%-7s  IO%-3d %-5s %-7.0f %-9.0f %.0f\n",
                  gas[i].name, gas[i].pin, gas[i].silk,
                  gas[i].rl, gas[i].Ro, gas[i].roRef);
  Serial.println("Update the RO_ defines after burn-in finishes.");
  Serial.println("----------------");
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

// ================= DIAGNOSTICS =================
void rawDump() {
  Serial.println();
  Serial.println("--- RAW DIAGNOSTIC ---");
  int lowCount = 0;
  for (int i = 0; i < GAS_COUNT; i++) {
    uint32_t mvPin = analogReadMilliVolts(gas[i].pin);
    float aout = mvPin * DIVIDER_SCALE;
    Serial.printf("%-6s IO%-2d (%-3s) pin %4lu mV  AOUT %5.0f mV  Rs %8.0f  ",
                  gas[i].name, gas[i].pin, gas[i].silk,
                  (unsigned long)mvPin, aout, rsFrom(aout, gas[i].rl));
    if (mvPin < 30)        { Serial.println("* near zero - AOUT loose?"); lowCount++; }
    else if (mvPin > 3150)   Serial.println("* AT CEILING - UNPLUG");
    else                     Serial.println("* in range");
  }
  Serial.println();
  for (int i = 0; i < SONAR_COUNT; i++)
    Serial.printf("sonar %-6s IO%-2d  %d cm%s\n",
                  sonarName[i], echoPins[i], distance[i],
                  distance[i] == OUT_OF_RANGE ? "  (out of range)" : "");
  Serial.println();
  Serial.printf("BMP280  : %s   %.2f C  %.1f hPa\n",
                bmpOk ? "OK" : "FAILED", tempC, pressHpa);
  Serial.printf("MPU6050 : %s   pitch %.1f  roll %.1f\n",
                mpuOk ? "OK" : "FAILED", pitch, roll);
  Serial.printf("\nVCC_GAS %.2fV   divider x%.3f\n", VCC_GAS, DIVIDER_SCALE);

  if (lowCount >= 3) {
    Serial.println();
    Serial.println("THREE OR MORE GAS CHANNELS NEAR ZERO. That is not three");
    Serial.println("bad sensors - it is the shared 5V rail sagging. Meter the");
    Serial.println("XL4016 output under load and turn the CC trimpot up.");
  }
  Serial.println("----------------------");
  Serial.println();
}

// ================= LoRa TRANSMIT =================
void loraSend() {
  if (!loraOk) return;

  TelemetryPacket p = {};
  p.magic = 0xA5;
  p.seq   = txSeq++;
  for (int i = 0; i < GAS_COUNT; i++) {
    float ppm = ppmOf(i);
    p.gasPpm[i] = (uint16_t)constrain(ppm < 0 ? 0 : ppm, 0, 65535);
    p.gasMv[i]  = (uint16_t)constrain(gas[i].mvFiltered, 0, 65535);
  }
  for (int i = 0; i < SONAR_COUNT; i++) p.sonar[i] = distance[i];
  p.pitch10   = (int16_t)(pitch * 10);
  p.roll10    = (int16_t)(roll * 10);
  p.heading10 = (int16_t)(heading * 10);
  p.temp10    = (int16_t)(tempC * 10);
  p.pressHpa  = (uint16_t)pressHpa;
  p.uptimeMin = millis() / 60000;
  p.flags = (bmpOk ? FLAG_BMP_OK : 0) | (mpuOk ? FLAG_MPU_OK : 0)
          | (millis() < WARMUP_MS ? FLAG_WARMUP : 0)
          | (gas[0].calibrated ? FLAG_GAS_CAL : 0);

  LoRa.beginPacket();
  LoRa.write((uint8_t*)&p, sizeof(p));
  // Blocking send, same as the ping test that worked. Takes ~100 ms at
  // SF9 once every 2 s, which the sensors do not notice.
  if (LoRa.endPacket()) txCount++;
  else Serial.println("!! LoRa send failed");
}

void loraStatus() {
  Serial.println();
  Serial.println("--- LoRa STATUS ---");
  Serial.printf("module      : %s\n", loraOk ? "OK" : "NOT STARTED");
  Serial.printf("packets sent: %lu\n", (unsigned long)txCount);
  Serial.printf("packet size : %d bytes\n", sizeof(TelemetryPacket));
  Serial.printf("radio       : 433MHz SF%d BW%.0fk CR4/%d sync 0x%02X\n",
                LORA_SF, LORA_BW / 1000, LORA_CR, LORA_SYNC);
  Serial.println("The ground station must match every one of those.");
  Serial.println("-------------------");
  Serial.println();
}

void printHelp() {
  Serial.println();
  Serial.println("  c calibrate all gas   1=MQ5 2=MQ6 3=MQ7 4=MQ135");
  Serial.println("  g recalibrate gyro    z zero heading   w Ro table");
  Serial.println("  s I2C scan   i identities   r raw dump   b baselines");
  Serial.println("  l LoRa status   t send packet   x reset LoRa");
  Serial.println("  p cycle plotter   h help");
  Serial.println();
}

void printHeader() {
  Serial.println();
  Serial.println("     |        raw mV         |         ppm         |   sonar cm   |    orientation    |  environment | LoRa");
  Serial.println("t(s) |  MQ5  MQ6  MQ7 MQ135  |  CH4  LPG   CO   AQ | front lft rgt | pitch  roll  head | tempC    hPa");
}

void setup() {
  Serial.begin(115200);
  delay(300);
  analogReadResolution(12);

  Serial.println();
  Serial.println("================================================");
  Serial.println("  SAHAYAK : nine sensors");
  Serial.println("================================================");
  Serial.printf("supply %.2fV   divider x%.3f   RL %.0f ohm\n",
                VCC_GAS, DIVIDER_SCALE, RL_ALL);
  for (int i = 0; i < GAS_COUNT; i++)
    Serial.printf("  %-6s IO%-3d %-4s  Ro %.0f\n",
                  gas[i].name, gas[i].pin, gas[i].silk, gas[i].Ro);

  // ---- sonar ----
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
  Serial.printf("  3 sonars, shared TRIG on IO%d\n", TRIG_PIN);

  // ---- I2C ----
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);       // 100kHz: tolerant of breadboard jumpers
  i2cScan();
  identify();

  bmpOk = bmp.begin(BMP_ADDR);
  Serial.printf("BMP280  : %s\n", bmpOk ? "OK" : "FAILED (try 0x76)");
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
  Serial.println();
  Serial.println("LoRa: starting. IS THE ANTENNA FITTED? Transmitting");
  Serial.println("without one destroys the power amplifier.");
  // Pulse reset manually before handing over to the library. A module
  // left in an odd state from a previous run will not respond to
  // begin() until it has been reset.
  pinMode(LORA_RST, OUTPUT);
  digitalWrite(LORA_RST, LOW);
  delay(20);
  digitalWrite(LORA_RST, HIGH);
  delay(50);

  LoRa.setPins(LORA_NSS, LORA_RST, LORA_DIO0);
  loraOk = LoRa.begin(LORA_FREQ);
  if (!loraOk) {
    // One retry with a longer reset - catches a slow-starting module.
    Serial.println("LoRa    : first attempt failed, retrying...");
    digitalWrite(LORA_RST, LOW);
    delay(100);
    digitalWrite(LORA_RST, HIGH);
    delay(200);
    loraOk = LoRa.begin(LORA_FREQ);
  }
  if (loraOk) {
    LoRa.setSpreadingFactor(LORA_SF);
    LoRa.setSignalBandwidth(LORA_BW);
    LoRa.setCodingRate4(LORA_CR);
    LoRa.setSyncWord(LORA_SYNC);
    LoRa.setTxPower(LORA_TXPWR);
    LoRa.enableCrc();
    Serial.printf("LoRa    : OK   %d byte packets every %dms\n",
                  sizeof(TelemetryPacket), LORA_TX_PERIOD_MS);
  } else {
    Serial.println("LoRa    : FAILED");
    Serial.println("  1. Is VCC on 3.3V and NOT the 5V rail?");
    Serial.printf("  2. Is RST wired to G%d?\n", LORA_RST);
    Serial.println("  3. Are MISO and MOSI swapped? MISO=G19 MOSI=G23");
    Serial.println("  4. Run LORA_DIAGNOSTIC to read the chip directly.");
  }

  Serial.println();
  Serial.println("Ro values are from your last calibration and are still");
  Serial.println("PROVISIONAL. Recalibrate after burn-in and update the");
  Serial.println("RO_ defines at the top of this file.");

  printHelp();
  printHeader();

  for (int i = 0; i < GAS_COUNT; i++) {
    gas[i].mvFiltered = readMv(gas[i].pin);
    gas[i].baseline   = gas[i].mvFiltered;
  }
  tImu = millis();
}

void loop() {
  unsigned long now = millis();

  if (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'c': case 'C':
        for (int i = 0; i < GAS_COUNT; i++) calibrateOne(i);
        printHeader();
        break;
      case '1': calibrateOne(0); printHeader(); break;
      case '2': calibrateOne(1); printHeader(); break;
      case '3': calibrateOne(2); printHeader(); break;
      case '4': calibrateOne(3); printHeader(); break;
      case 'g': case 'G': calibrateGyro(); printHeader(); break;
      case 'z': case 'Z': heading = 0; Serial.println("\nheading zeroed"); break;
      case 'w': case 'W': showRoTable(); printHeader(); break;
      case 's': case 'S': i2cScan();     printHeader(); break;
      case 'i': case 'I': identify();    printHeader(); break;
      case 'r': case 'R': rawDump();     printHeader(); break;
      case 'l': case 'L': loraStatus(); printHeader(); break;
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
          LoRa.setTxPower(LORA_TXPWR);
          LoRa.enableCrc();
        }
        Serial.println(loraOk ? "LoRa restarted OK\n" : "LoRa still failing\n");
        printHeader();
        break;
      case 't': case 'T':
        loraSend();
        Serial.printf("\npacket sent, seq=%u total=%lu\n\n",
                      txSeq, (unsigned long)txCount);
        break;
      case 'h': case 'H': printHelp();   printHeader(); break;
      case 'b': case 'B':
        for (int i = 0; i < GAS_COUNT; i++) gas[i].baseline = gas[i].mvFiltered;
        Serial.println("\nbaselines reset\n");
        printHeader();
        break;
      case 'p': case 'P':
        plotMode = (plotMode + 1) % 4;
        Serial.println();
        if (plotMode == 0)      { Serial.println("TABLE VIEW"); printHeader(); }
        else if (plotMode == 1)   Serial.println("PLOT: gas");
        else if (plotMode == 2)   Serial.println("PLOT: sonar");
        else                      Serial.println("PLOT: orientation");
        break;
    }
  }

  sonarTask();

  // ---- LoRa transmit every 2s ----
  if (loraOk && now - tLora >= LORA_TX_PERIOD_MS) {
    tLora = now;
    loraSend();
  }

  // ---- IMU at 50 Hz ----
  if (mpuOk && now - tImu >= IMU_PERIOD_MS) {
    float dt = (now - tImu) / 1000.0f;
    tImu = now;
    sensors_event_t a, g, t;
    mpu.getEvent(&a, &g, &t);

    float accPitch = atan2(-a.acceleration.x,
                     sqrt(a.acceleration.y * a.acceleration.y +
                          a.acceleration.z * a.acceleration.z)) * 57.2958f;
    float accRoll  = atan2(a.acceleration.y, a.acceleration.z) * 57.2958f;

    // Complementary filter: gyro for fast motion, accelerometer slowly
    // pulling back to truth so pitch and roll never drift.
    pitch = 0.98f * (pitch + (g.gyro.y - gyroYbias) * 57.2958f * dt) + 0.02f * accPitch;
    roll  = 0.98f * (roll  + (g.gyro.x - gyroXbias) * 57.2958f * dt) + 0.02f * accRoll;

    // Heading is pure integration - nothing corrects it, so it drifts.
    heading += (g.gyro.z - gyroZbias) * 57.2958f * dt;
    while (heading >= 360) heading -= 360;
    while (heading < 0)    heading += 360;
  }

  // ---- gas at 10 Hz ----
  if (now - tGas >= GAS_SAMPLE_MS) {
    tGas = now;
    for (int i = 0; i < GAS_COUNT; i++) {
      float mv = readMv(gas[i].pin);
      gas[i].mvFiltered = gas[i].mvFiltered * 0.7f + mv * 0.3f;
    }
  }

  // ---- environment at 2 Hz ----
  if (bmpOk && now - tEnv >= ENV_PERIOD_MS) {
    tEnv = now;
    tempC    = bmp.readTemperature();
    pressHpa = bmp.readPressure() / 100.0f;
  }

  // ---- output at 2 Hz ----
  if (now - tPrint < PRINT_MS) return;
  tPrint = now;

  if (plotMode == 1) {
    Serial.printf("MQ5:%.0f\tMQ6:%.0f\tMQ7:%.0f\tMQ135:%.0f\n",
                  gas[0].mvFiltered, gas[1].mvFiltered,
                  gas[2].mvFiltered, gas[3].mvFiltered);
    return;
  }
  if (plotMode == 2) {
    Serial.printf("front:%d\tleft:%d\tright:%d\n",
                  distance[0], distance[1], distance[2]);
    return;
  }
  if (plotMode == 3) {
    Serial.printf("pitch:%.1f\troll:%.1f\thead:%.1f\n", pitch, roll, heading);
    return;
  }

  Serial.printf("%4lu |", now / 1000);
  for (int i = 0; i < GAS_COUNT; i++) Serial.printf(" %4.0f", gas[i].mvFiltered);
  Serial.print("  |");
  for (int i = 0; i < GAS_COUNT; i++) Serial.printf(" %4.0f", ppmOf(i));
  Serial.printf(" | %5d %3d %3d | %5.1f %5.1f %5.1f | %6.2f %6.1f",
                distance[0], distance[1], distance[2],
                pitch, roll, heading, tempC, pressHpa);

  Serial.printf(" | TX %lu", (unsigned long)txCount);
  if (now < WARMUP_MS) Serial.printf("  WARMUP %lus", (WARMUP_MS - now) / 1000);
  Serial.println();
}

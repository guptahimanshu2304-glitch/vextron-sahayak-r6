/* =====================================================================
   SAHAYAK S06 - BMP280 + MPU6050 + MQ-5 + 3x HC-SR04
   Six sensors, one sketch. Everything stays wired.
   ---------------------------------------------------------------------

   NEW WIRING - add the three sonars, keep everything else untouched

     ALL THREE HC-SR04:
       VCC  -> 5V rail (V5)
       GND  -> GND rail
       TRIG -> G2      <-- ONE wire branching to all three sensors
                           TRIG needs NO divider. It is an ESP32 output
                           at 3.3V and the HC-SR04 reads that fine.

     Each ECHO gets its own 10k/10k divider:
       front ECHO -> [10k] -> G13 -> [10k] -> GND
       left  ECHO -> [10k] -> G14 -> [10k] -> GND
       right ECHO -> [10k] -> G27 -> [10k] -> GND

   ECHO IS A 5V OUTPUT. Feeding 5V straight into an ESP32 pin damages it
   slowly enough that you will blame the code first. Six resistors, three
   dividers, no exceptions.

   ---------------------------------------------------------------------
   POWER CHECK
     ESP32 ~200mA + MQ-5 heater ~150mA + 3x HC-SR04 ~45mA = ~395mA.
   That fits a 500mA laptop USB port. Adding a SECOND gas sensor would
   push you to ~545mA and brown out the board - and a brownout looks
   exactly like a sensor fault. All four gas sensors need an external 5V
   supply with its ground tied to the ESP32 ground.

   ---------------------------------------------------------------------
   WHY THE THREE SONARS FIRE TOGETHER
   One shared TRIG line means all three transmit at the same instant.
   Sequential firing would need three separate TRIG pins and there are
   none spare once gas, I2C, LoRa and motors are allocated.

   It works anyway because the sensors point front / left / right, about
   90 degrees apart, and an HC-SR04 beam cone is only ~15 degrees. Direct
   crosstalk is small. The real risk is indirect - a corridor wall
   bouncing the left ping into the front receiver - and that is handled
   below by a median-of-3 filter plus a jump rejector that discards any
   reading moving more than 50cm in one 60ms cycle. A real robot cannot
   travel 50cm in 60ms, so such a jump is always an echo ghost.

   ---------------------------------------------------------------------
   NOTE ON G2: it is a boot-strap pin and on most boards also drives the
   onboard LED. Safe as TRIG because the HC-SR04's TRIG input is high
   impedance and will not hold G2 high during boot. The LED flickering on
   every ping is harmless, and is a useful "sonar is alive" indicator.

   ---------------------------------------------------------------------
   SERIAL: 115200 baud, line ending "New Line"
     c calibrate MQ-5 Ro     g recalibrate gyro     z zero heading
     b reset gas baseline    r raw gas dump         s I2C scan
     i chip identities       p cycle plotter        h help
   ===================================================================== */

#include <Wire.h>
#include <Adafruit_BMP280.h>
#include <Adafruit_MPU6050.h>

// ================= YOU EDIT THESE TWO =================
#define VCC_GAS        4.70f     // MEASURE the V5 rail
#define DIVIDER_SCALE  2.000f    // 10k/10k = 2.000
// ======================================================

// ---- pins ----
#define I2C_SDA      21
#define I2C_SCL      22
#define MQ5_PIN      36          // silkscreen "SP"
#define TRIG_PIN      2          // silkscreen "G2", shared by all 3
#define ECHO_FRONT   13
#define ECHO_LEFT    14
#define ECHO_RIGHT   27

#define BMP_ADDR  0x76
#define MPU_ADDR  0x68

// ---- MQ-5 ----
#define RL_OHM              1000.0f
#define MQ5_CLEAN_AIR_RATIO 6.5f
#define MQ5_CURVE_A         177.65f
#define MQ5_CURVE_B         -2.560f
#define GAS_WARMUP_MS       180000UL

// ---- sonar ----
#define SONAR_COUNT      3
#define SONAR_PERIOD_MS  60      // faster than ~50ms and the previous
                                 // ping's echo is still in the air
#define ECHO_TIMEOUT_US  25000UL // 25ms ~= 4.3m
#define MAX_JUMP_CM      50
#define OUT_OF_RANGE     255

#define SEA_LEVEL_HPA 1013.25f

Adafruit_BMP280  bmp;
Adafruit_MPU6050 mpu;
bool bmpOk = false, mpuOk = false;

float pitch = 0, roll = 0, heading = 0;
float gyroXbias = 0, gyroYbias = 0, gyroZbias = 0;
float gasMv = 0, gasFiltered = 0, gasBaseline = 0, Ro = 0;
bool  gasCalibrated = false;
float tempC = 0, pressHpa = 0;

const uint8_t echoPins[SONAR_COUNT]  = { ECHO_FRONT, ECHO_LEFT, ECHO_RIGHT };
volatile uint32_t echoRise[SONAR_COUNT], echoWidth[SONAR_COUNT];
volatile bool     echoDone[SONAR_COUNT];
uint8_t sonarHist[SONAR_COUNT][3], sonarHistIdx = 0;
uint8_t sonarLastGood[SONAR_COUNT], distance[SONAR_COUNT];
bool sonarWaiting = false;

uint8_t plotMode = 0;
unsigned long tImu = 0, tGas = 0, tEnv = 0, tSonar = 0, tPrint = 0;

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
// ISRs must be short and in IRAM. No Serial, no float, no millis here.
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
    digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);  // 10us spec pulse
    digitalWrite(TRIG_PIN, LOW);
    sonarWaiting = true;
    return;
  }

  if (sonarWaiting && now - tSonar >= 30) {
    sonarWaiting = false;
    for (int i = 0; i < SONAR_COUNT; i++) {
      uint8_t cm = OUT_OF_RANGE;
      if (echoDone[i] && echoWidth[i] < ECHO_TIMEOUT_US) {
        uint32_t raw = echoWidth[i] / 58;   // 58us per cm, round trip
        cm = (raw < 2 || raw > 400) ? OUT_OF_RANGE : (uint8_t)raw;
      }
      // Jump rejector kills crosstalk ghosts and single bad echoes.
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
  if (millis() < GAS_WARMUP_MS) {
    Serial.println("\n!! Still warming up. Ro will be off. Redo with 'c' later.");
  }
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
  uint32_t raw   = analogRead(MQ5_PIN);
  uint32_t mvPin = analogReadMilliVolts(MQ5_PIN);
  Serial.println();
  Serial.println("--- MQ-5 RAW DIAGNOSTIC ---");
  Serial.printf("analogRead()        : %lu / 4095\n", (unsigned long)raw);
  Serial.printf("mV at the ESP32 pin : %lu mV\n", (unsigned long)mvPin);
  Serial.printf("mV at MQ-5 AOUT     : %.0f mV\n", mvPin * DIVIDER_SCALE);
  Serial.printf("Rs                  : %.0f ohm\n", rsFromMv(mvPin * DIVIDER_SCALE));
  Serial.println();
  if (mvPin < 30) {
    Serial.println("  * Near zero. AOUT not connected, or divider flipped.");
  } else if (mvPin > 3150) {
    Serial.println("  * AT THE CEILING. UNPLUG NOW - the wire is on row A,");
    Serial.println("    not row B. Check before the pin is damaged.");
  } else {
    Serial.println("  * In range. Wiring looks correct.");
  }
  Serial.println("---------------------------");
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

// ================= UI =================
void printHelp() {
  Serial.println();
  Serial.println("  c calibrate MQ-5   g recalibrate gyro   z zero heading");
  Serial.println("  b gas baseline     r raw gas dump       s I2C scan");
  Serial.println("  i identities       p cycle plotter      h help");
  Serial.println();
}

void printHeader() {
  Serial.println();
  Serial.println("t(s)  gas_mV CH4ppm | front left right | pitch  roll  head | tempC   hPa");
}

void setup() {
  Serial.begin(115200);
  delay(300);
  analogReadResolution(12);

  Serial.println();
  Serial.println("================================================");
  Serial.println("  SAHAYAK S06 : BMP280 + MPU6050 + MQ-5 + sonar");
  Serial.println("================================================");

  // ---- sonar pins ----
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

  // ---- I2C ----
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);          // 100kHz: tolerant of breadboard jumpers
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

  // ---- IMU 50 Hz ----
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

  // ---- gas 10 Hz ----
  if (now - tGas >= 100) {
    tGas = now;
    gasMv = readGasMv();
    gasFiltered = gasFiltered * 0.7f + gasMv * 0.3f;
  }

  // ---- environment 2 Hz ----
  if (bmpOk && now - tEnv >= 500) {
    tEnv = now;
    tempC    = bmp.readTemperature();
    pressHpa = bmp.readPressure() / 100.0f;
  }

  // ---- output 2 Hz ----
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

  Serial.printf("%4lu  %6.0f ", now / 1000, gasFiltered);
  if (gasCalibrated) Serial.printf("%6.0f ", gasPpm());
  else               Serial.print("   --- ");
  Serial.printf("| %5d %4d %5d | %5.1f %5.1f %5.1f | %6.2f %6.1f",
                distance[0], distance[1], distance[2],
                pitch, roll, heading, tempC, pressHpa);

  if (now < GAS_WARMUP_MS) Serial.printf("  WARMUP %lus", (GAS_WARMUP_MS - now) / 1000);
  else if (!gasCalibrated) Serial.print("  press 'c'");
  Serial.println();
}

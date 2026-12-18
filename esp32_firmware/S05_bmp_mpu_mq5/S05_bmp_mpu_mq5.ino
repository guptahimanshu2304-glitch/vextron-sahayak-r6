/* =====================================================================
   SAHAYAK S05 - BMP280 + MPU6050 + MQ-5
   Three sensors, one sketch. Everything stays wired.

   Adds the first gas sensor alongside the I2C pair you already have
   working. No pins conflict:
     BMP280 + MPU6050  ->  G21 / G22   (I2C bus, 3.3V)
     MQ-5              ->  SP = IO36   (analog, 5V)
   ---------------------------------------------------------------------

   WIRING - keep BMP280 and MPU6050 exactly as they are, add MQ-5

     MQ-5 VCC  -> V5 rail        <-- 5V, NOT 3.3V. The heater needs it.
     MQ-5 GND  -> GND rail       <-- same ground as everything else
     MQ-5 AOUT -> row A
     10k resistor:  row A -> row B
     10k resistor:  row B -> GND rail
     row B     -> ESP32 SP  (this is IO36)
     MQ-5 DOUT -> leave unconnected

   You now need TWO power rails on the breadboard:
     3.3V rail -> BMP280 VIN, MPU6050 VCC
     5V rail   -> MQ-5 VCC   (from the V5 pin, next to the USB socket)
     ONE shared GND rail for all three. Common ground is mandatory.

   ---------------------------------------------------------------------
   POWER BUDGET - WHY ONLY ONE GAS SENSOR FOR NOW
   One MQ heater draws about 150 mA. Plus the ESP32 at ~200 mA, that is
   ~350 mA, which fits a 500 mA laptop USB port. Adding a second sensor
   is borderline; a third will brown out the board and the readings go
   wild in a way that looks like a sensor fault. When you add MQ-6, MQ-7
   and MQ-135, move all four onto an external 5V supply with its ground
   tied to the ESP32 ground.

   ---------------------------------------------------------------------
   BURN-IN
   These sensors need 24-48 h powered before their first real
   calibration. Until that is done, the Ro you measure here is
   provisional and the ppm numbers are rough. That is fine for proving
   the wiring works - just recalibrate later with 'c'.

   ---------------------------------------------------------------------
   LIBRARIES
     Adafruit BMP280 Library
     Adafruit MPU6050
     Adafruit Unified Sensor

   ---------------------------------------------------------------------
   SERIAL MONITOR: 115200 baud, line ending "New Line"
     c  calibrate MQ-5 Ro in clean air
     g  recalibrate gyro bias (hold still)
     z  zero heading         b  reset gas baseline
     r  raw gas diagnostic   s  I2C scan    i  chip identities
     p  cycle plotter mode   h  help
   ===================================================================== */

#include <Wire.h>
#include <Adafruit_BMP280.h>
#include <Adafruit_MPU6050.h>

// ================= YOU EDIT THESE TWO =================
#define VCC_GAS        4.70f     // MEASURE the V5 rail with a multimeter
#define DIVIDER_SCALE  2.000f    // 10k/10k = 2.000   (10k/15k = 1.6667)
// ======================================================

// ---- pins ----
#define I2C_SDA   21
#define I2C_SCL   22
#define MQ5_PIN   36             // silkscreen "SP" on your board

// ---- I2C addresses ----
#define BMP_ADDR  0x76
#define MPU_ADDR  0x68

// ---- MQ-5 ----
#define RL_OHM              1000.0f   // load resistor on the module
#define MQ5_CLEAN_AIR_RATIO 6.5f
#define MQ5_CURVE_A         177.65f   // methane (CH4) curve
#define MQ5_CURVE_B         -2.560f
#define GAS_WARMUP_MS       180000UL  // 3 min per power-on

#define SEA_LEVEL_HPA 1013.25f

Adafruit_BMP280  bmp;
Adafruit_MPU6050 mpu;
bool bmpOk = false, mpuOk = false;

// ---- state ----
float pitch = 0, roll = 0, heading = 0;
float gyroXbias = 0, gyroYbias = 0, gyroZbias = 0;
float gasMv = 0, gasFiltered = 0, gasBaseline = 0;
float Ro = 0;
bool  gasCalibrated = false;
float tempC = 0, pressHpa = 0, altM = 0;

uint8_t plotMode = 0;            // 0 table, 1 gas plot, 2 imu plot
unsigned long tImu = 0, tGas = 0, tEnv = 0, tPrint = 0;

// ================= I2C helpers =================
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

// ================= MQ-5 =================
// analogReadMilliVolts() applies the chip's factory calibration. Much
// more accurate than scaling analogRead() by hand. Do not replace it.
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
    Serial.println("\n!! Still in the 3 min warm-up. Ro will be off.");
    Serial.println("!! Calibrating anyway - press 'c' again later.");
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
  Serial.printf("divider scale       : %.3f\n", DIVIDER_SCALE);
  Serial.printf("mV at MQ-5 AOUT     : %.0f mV\n", mvPin * DIVIDER_SCALE);
  Serial.printf("VCC_GAS setting     : %.2f V\n", VCC_GAS);
  Serial.printf("Rs                  : %.0f ohm\n", rsFromMv(mvPin * DIVIDER_SCALE));
  Serial.println();
  if (mvPin < 30)
    Serial.println("  * Near zero. AOUT not connected, or divider flipped.");
  else if (mvPin > 3150) {
    Serial.println("  * AT THE CEILING. UNPLUG NOW - wire came off row A,");
    Serial.println("    not row B. Check before you damage the pin.");
  }
  else
    Serial.println("  * In range. Wiring looks correct.");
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
  Serial.println("  c calibrate MQ-5 Ro    g recalibrate gyro");
  Serial.println("  z zero heading         b reset gas baseline");
  Serial.println("  r raw gas dump         s I2C scan    i identities");
  Serial.println("  p cycle plotter        h help");
  Serial.println();
}

void printHeader() {
  Serial.println();
  Serial.println("t(s)  gas_mV  CH4ppm  delta | pitch   roll   head | tempC    hPa");
}

void setup() {
  Serial.begin(115200);
  delay(300);
  analogReadResolution(12);

  Serial.println();
  Serial.println("==========================================");
  Serial.println("  SAHAYAK S05 : BMP280 + MPU6050 + MQ-5");
  Serial.println("==========================================");
  Serial.printf("MQ-5 on IO%d (silkscreen SP)   VCC=%.2fV   divider x%.3f\n",
                MQ5_PIN, VCC_GAS, DIVIDER_SCALE);

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);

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
  Serial.println("MQ-5    : reading (warm-up 3 min, drift is normal)");

  printHelp();
  printHeader();
  tImu = millis();
}

void loop() {
  unsigned long now = millis();

  // ---- commands ----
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
        plotMode = (plotMode + 1) % 3;
        Serial.println();
        if (plotMode == 0) { Serial.println("TABLE VIEW"); printHeader(); }
        else if (plotMode == 1) Serial.println("PLOT: gas");
        else                    Serial.println("PLOT: orientation");
        break;
    }
  }

  // ---- IMU at 50 Hz ----
  if (mpuOk && now - tImu >= 20) {
    float dt = (now - tImu) / 1000.0f;
    tImu = now;
    sensors_event_t a, g, t;
    mpu.getEvent(&a, &g, &t);

    float accPitch = atan2(-a.acceleration.x,
                     sqrt(a.acceleration.y * a.acceleration.y +
                          a.acceleration.z * a.acceleration.z)) * 57.2958f;
    float accRoll  = atan2(a.acceleration.y, a.acceleration.z) * 57.2958f;

    // Complementary filter: gyro for fast motion, accelerometer slowly
    // pulling it back to truth so pitch and roll never drift.
    pitch = 0.98f * (pitch + (g.gyro.y - gyroYbias) * 57.2958f * dt) + 0.02f * accPitch;
    roll  = 0.98f * (roll  + (g.gyro.x - gyroXbias) * 57.2958f * dt) + 0.02f * accRoll;

    // Heading is pure integration. Nothing corrects it, so it drifts.
    heading += (g.gyro.z - gyroZbias) * 57.2958f * dt;
    while (heading >= 360) heading -= 360;
    while (heading < 0)    heading += 360;
  }

  // ---- gas at 10 Hz ----
  if (now - tGas >= 100) {
    tGas = now;
    gasMv = readGasMv();
    gasFiltered = gasFiltered * 0.7f + gasMv * 0.3f;
  }

  // ---- environment at 2 Hz ----
  if (bmpOk && now - tEnv >= 500) {
    tEnv = now;
    tempC    = bmp.readTemperature();
    pressHpa = bmp.readPressure() / 100.0f;
    altM     = bmp.readAltitude(SEA_LEVEL_HPA);
  }

  // ---- output at 2 Hz ----
  if (now - tPrint < 500) return;
  tPrint = now;

  float ppm   = gasPpm();
  float delta = gasFiltered - gasBaseline;

  if (plotMode == 1) {
    Serial.printf("gas_mV:%.0f\tdelta:%.0f\n", gasFiltered, delta);
    return;
  }
  if (plotMode == 2) {
    Serial.printf("pitch:%.1f\troll:%.1f\thead:%.1f\n", pitch, roll, heading);
    return;
  }

  Serial.printf("%4lu  %6.0f  ", now / 1000, gasFiltered);
  if (gasCalibrated) Serial.printf("%6.0f  ", ppm);
  else               Serial.print("   ---  ");
  Serial.printf("%+5.0f | %6.1f %6.1f %6.1f | %6.2f %6.1f",
                delta, pitch, roll, heading, tempC, pressHpa);

  if (now < GAS_WARMUP_MS)   Serial.printf("  WARMUP %lus", (GAS_WARMUP_MS - now) / 1000);
  else if (!gasCalibrated)   Serial.print("  press 'c'");

  Serial.println();
}

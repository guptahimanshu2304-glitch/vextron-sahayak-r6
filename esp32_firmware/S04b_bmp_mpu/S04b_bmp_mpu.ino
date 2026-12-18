/* =====================================================================
   SAHAYAK S04b-BMP - BMP280 + MPU6050
   Both on one I2C bus. Uses the BMP280 library to match your chip.

   Your pressure sensor is a BMP280 (ID 0x58), not a BME280, so this
   sketch uses the BMP280 library. Temperature + pressure, no humidity.
   The MPU6050 adds orientation: pitch, roll, heading.
   ---------------------------------------------------------------------

   WIRING - keep the BMP280 from before, add the MPU6050 to the SAME
   two signal wires. Two sensors, one bus, four wires to the ESP32.

     BMP280 VIN -> 3V3     MPU6050 VCC -> 3V3
     BMP280 GND -> GND     MPU6050 GND -> GND
     BMP280 SDA -> G21     MPU6050 SDA -> G21   (same row)
     BMP280 SCL -> G22     MPU6050 SCL -> G22   (same row)

   MPU6050 AD0 and INT stay unconnected. AD0 low/floating = 0x68.
   All 3.3V. No resistors.

   ---------------------------------------------------------------------
   LIBRARIES
     Adafruit BMP280 Library   (installed for S04a)
     Adafruit MPU6050
     Adafruit Unified Sensor
   Install All for dependencies.

   ---------------------------------------------------------------------
   ABOUT HEADING: it comes from integrating the Z gyro, and there is no
   magnetometer to correct it, so it drifts a few degrees per minute.
   That is expected and is exactly why SAHAYAK is teleoperated. Pitch
   and roll do NOT drift - gravity corrects them through the
   accelerometer.

   MOUNTING: rigid to the chassis (not foam tape), flat, axes aligned to
   the robot, near the centre of rotation, away from the motors.

   ---------------------------------------------------------------------
   SERIAL: 115200, "New Line"
     c recalibrate gyro   z zero heading
     s scan   i identities   p plotter   h help
   ===================================================================== */

#include <Wire.h>
#include <Adafruit_BMP280.h>
#include <Adafruit_MPU6050.h>

#define I2C_SDA   21
#define I2C_SCL   22
#define BMP_ADDR  0x76
#define MPU_ADDR  0x68
#define SEA_LEVEL_HPA 1013.25f

Adafruit_BMP280  bmp;
Adafruit_MPU6050 mpu;
bool bmpOk = false, mpuOk = false;
bool plotterMode = false;

float pitch = 0, roll = 0, heading = 0;
float gyroXbias = 0, gyroYbias = 0, gyroZbias = 0;
unsigned long tImu = 0, tPrint = 0;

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
      if (a == 0x69)              Serial.print("   <- MPU6050 (AD0 high) or AMG8833");
      Serial.println();
      found++;
    }
  }
  Serial.printf("  %d device(s)\n", found);
  if (found == 1)
    Serial.println("  Only one. The other module's VCC/GND/SDA/SCL is loose.");
  Serial.println("----------------");
  Serial.println();
}

void identify() {
  Serial.println();
  Serial.println("--- CHIP IDENTITIES ---");
  uint8_t bmpId = readReg(BMP_ADDR, 0xD0);
  Serial.printf("BMP280 @0x%02X  ID=0x%02X  ", BMP_ADDR, bmpId);
  if (bmpId == 0x58)      Serial.println("BMP280, correct for this sketch");
  else if (bmpId == 0x60) Serial.println("this is a BME280 - use the BME sketch for humidity");
  else if (bmpId == 0xFF) Serial.println("no response");
  else                    Serial.println("unexpected");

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

void calibrateGyro() {
  if (!mpuOk) return;
  Serial.print("\nGyro bias - DO NOT MOVE");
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

void printHelp() {
  Serial.println();
  Serial.println("  c recalibrate gyro   z zero heading");
  Serial.println("  s scan   i identities   p plotter   h help");
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(300);

  Serial.println();
  Serial.println("=====================================");
  Serial.println("  SAHAYAK S04b : BMP280 + MPU6050");
  Serial.println("=====================================");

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

  printHelp();
  Serial.println("pitch   roll    head    tempC    hPa");
  tImu = millis();
}

void loop() {
  unsigned long now = millis();

  if (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'c': case 'C': calibrateGyro(); break;
      case 'z': case 'Z': heading = 0; Serial.println("\nheading zeroed\n"); break;
      case 's': case 'S': i2cScan(); break;
      case 'i': case 'I': identify(); break;
      case 'h': case 'H': printHelp(); break;
      case 'p': case 'P':
        plotterMode = !plotterMode;
        Serial.println(plotterMode ? "\nPLOTTER ON" : "\nPLOTTER OFF");
        break;
    }
  }

  // IMU at 50 Hz
  if (mpuOk && now - tImu >= 20) {
    float dt = (now - tImu) / 1000.0f;
    tImu = now;
    sensors_event_t a, g, t;
    mpu.getEvent(&a, &g, &t);

    float accPitch = atan2(-a.acceleration.x,
                     sqrt(a.acceleration.y*a.acceleration.y +
                          a.acceleration.z*a.acceleration.z)) * 57.2958f;
    float accRoll  = atan2(a.acceleration.y, a.acceleration.z) * 57.2958f;

    pitch = 0.98f * (pitch + (g.gyro.y - gyroYbias) * 57.2958f * dt) + 0.02f * accPitch;
    roll  = 0.98f * (roll  + (g.gyro.x - gyroXbias) * 57.2958f * dt) + 0.02f * accRoll;
    heading += (g.gyro.z - gyroZbias) * 57.2958f * dt;
    while (heading >= 360) heading -= 360;
    while (heading < 0)    heading += 360;
  }

  if (now - tPrint < 500) return;
  tPrint = now;

  float tC = bmpOk ? bmp.readTemperature() : 0;
  float pa = bmpOk ? bmp.readPressure() / 100.0f : 0;

  if (plotterMode) {
    Serial.printf("pitch:%.1f\troll:%.1f\thead:%.1f\n", pitch, roll, heading);
    return;
  }
  Serial.printf("%6.1f  %6.1f  %6.1f  %6.2f  %6.1f\n",
                pitch, roll, heading, tC, pa);
}

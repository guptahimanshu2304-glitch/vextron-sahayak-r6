/* SAHAYAK S04 - I2C BUS : BME280 + MPU6050
 *
 * Gas sensors stay wired. Add two I2C modules on the same two wires.
 *
 * NEW WIRING
 *   BME280  VCC->3.3V  GND->GND  SDA->IO21  SCL->IO22   addr 0x76
 *   MPU6050 VCC->3.3V  GND->GND  SDA->IO21  SCL->IO22   addr 0x68
 *
 * BOTH ARE 3.3V PARTS. Feeding them 5V will destroy them. The MQ
 * sensors run on 5V and these run on 3.3V - do not mix up the rails
 * when you move things around on the breadboard.
 *
 * If the bus scan finds nothing: add 4.7k pull-ups from SDA to 3.3V and
 * SCL to 3.3V. Most breakouts include them, but if you have several
 * modules the combined pull-up can also be too STRONG - if the scan is
 * flaky with both connected but fine with one, that's the cause.
 *
 * Some BME280 clones are at 0x77 instead of 0x76, and some MPU6050
 * boards at 0x69 if AD0 is pulled high. The scanner prints what it
 * actually finds - trust that over the datasheet.
 *
 * NOTE: AMG8833 also lives at 0x69 but it is on the PI, not here. If
 * you see 0x69 on this bus you have wired the thermal camera to the
 * wrong board.
 *
 * LIBRARIES
 *   Adafruit MPU6050, Adafruit Unified Sensor, Adafruit BME280 Library
 *
 * PASS CRITERIA
 *   1. Scanner prints 0x68 and 0x76.
 *   2. Board flat on the table -> pitch and roll both near 0 deg.
 *   3. Stand it on its side -> one axis reads about +/-90 deg.
 *   4. BME280 temperature is within a couple of degrees of the room.
 *      If it reads high, it is sitting in the MQ heaters' warm air -
 *      that matters, because BME280 temp is used to compensate the gas
 *      readings. Mount it AWAY from the MQ sensors on the real robot.
 */

#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_BME280.h>

#define I2C_SDA 21
#define I2C_SCL 22
#define BME_ADDR 0x76

Adafruit_MPU6050 mpu;
Adafruit_BME280  bme;
bool mpuOk = false, bmeOk = false;

// Complementary filter state
float pitch = 0, roll = 0, headingZ = 0;
float gyroZbias = 0;
unsigned long lastImu = 0, lastPrint = 0;

void i2cScan() {
  Serial.println("I2C scan:");
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  found 0x%02X", a);
      if (a == 0x68) Serial.print("  <- MPU6050");
      if (a == 0x76 || a == 0x77) Serial.print("  <- BME280");
      if (a == 0x69) Serial.print("  <- AMG8833? that belongs on the Pi");
      Serial.println();
      found++;
    }
  }
  if (!found) Serial.println("  NOTHING FOUND. Check wiring and pull-ups.");
}

// The gyro has a constant offset even when perfectly still. Measure it
// once at boot and subtract it forever after, or your heading will
// drift several degrees per minute while stationary.
void calibrateGyro() {
  Serial.println("Gyro bias calibration - DO NOT MOVE THE ROBOT (2s)...");
  float sum = 0;
  const int N = 200;
  for (int i = 0; i < N; i++) {
    sensors_event_t a, g, t;
    mpu.getEvent(&a, &g, &t);
    sum += g.gyro.z;
    delay(10);
  }
  gyroZbias = sum / N;
  Serial.printf("gyro Z bias = %.5f rad/s\n", gyroZbias);
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);

  Serial.println();
  Serial.println("=== SAHAYAK S04 : I2C bus ===");
  i2cScan();

  mpuOk = mpu.begin(0x68, &Wire);
  Serial.printf("MPU6050 : %s\n", mpuOk ? "OK" : "FAILED");
  if (mpuOk) {
    mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    calibrateGyro();
  }

  bmeOk = bme.begin(BME_ADDR, &Wire);
  Serial.printf("BME280  : %s\n", bmeOk ? "OK" : "FAILED (try 0x77)");

  Serial.println();
  Serial.println("pitch\troll\thead\ttempC\thum%\thPa");
  lastImu = millis();
}

void loop() {
  unsigned long now = millis();

  // IMU at 50 Hz
  if (mpuOk && now - lastImu >= 20) {
    float dt = (now - lastImu) / 1000.0f;
    lastImu = now;

    sensors_event_t a, g, t;
    mpu.getEvent(&a, &g, &t);

    // Accelerometer gives absolute tilt but is noisy under vibration.
    float accPitch = atan2(-a.acceleration.x,
                     sqrt(a.acceleration.y * a.acceleration.y +
                          a.acceleration.z * a.acceleration.z)) * 57.2958f;
    float accRoll  = atan2(a.acceleration.y, a.acceleration.z) * 57.2958f;

    // Gyro is smooth but drifts. Blend: 98% gyro, 2% accel.
    pitch = 0.98f * (pitch + g.gyro.y * 57.2958f * dt) + 0.02f * accPitch;
    roll  = 0.98f * (roll  + g.gyro.x * 57.2958f * dt) + 0.02f * accRoll;

    // Heading is pure gyro integration - it WILL drift, there is no
    // magnetometer to correct it. This is exactly why SAHAYAK is
    // teleoperated and not autonomous.
    headingZ += (g.gyro.z - gyroZbias) * 57.2958f * dt;
    while (headingZ >= 360) headingZ -= 360;
    while (headingZ < 0)    headingZ += 360;
  }

  if (now - lastPrint >= 500) {
    lastPrint = now;
    float tC = bmeOk ? bme.readTemperature() : 0;
    float hm = bmeOk ? bme.readHumidity() : 0;
    float pa = bmeOk ? bme.readPressure() / 100.0f : 0;
    Serial.printf("%.1f\t%.1f\t%.1f\t%.1f\t%.1f\t%.1f\n",
                  pitch, roll, headingZ, tC, hm, pa);
  }
}

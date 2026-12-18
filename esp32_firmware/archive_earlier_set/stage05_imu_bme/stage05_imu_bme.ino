/* =====================================================================
   SAHAYAK — STAGE 05 — MPU6050 + BME280
   Heading, tilt, and the environmental data that compensates your gas
   readings. Gas sensors are NOT in this sketch — one thing at a time.

   WIRING: same as stage 04. Both on IO21/IO22 at 3.3V.

   ---------------------------------------------------------------------
   WHAT THIS DOES AND DOES NOT GIVE YOU
   ---------------------------------------------------------------------
   Pitch and roll come from the ACCELEROMETER and are absolute — gravity
   is a fixed reference, so they never drift. Use them for the tilt
   failsafe with confidence.

   Heading comes from INTEGRATING the gyro, so it drifts. Typically a few
   degrees per minute after calibration, worse if the chassis vibrates.
   There is no magnetometer on an MPU6050, so there is nothing to correct
   it against. This is exactly why the project is teleoperated: you cannot
   navigate on a heading that quietly rotates under you.

   Stage 07's encoders will bound the position error, not the heading
   error. Be honest about this in the presentation — "we measured the
   drift and designed around it" is a stronger answer than pretending
   it is not there.

   ---------------------------------------------------------------------
   CALIBRATION: keep the board PERFECTLY STILL for the first 3 seconds
   after reset. It averages the gyro bias in that window. If you move it,
   heading will run away and you will think the chip is broken.
   ---------------------------------------------------------------------

   PASS: rotate the board 90deg, heading changes ~90. Put it back,
   returns near the start. Pressure ~995-1005 hPa in Delhi.
   ===================================================================== */

#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_BME280.h>

#define BME_ADDR 0x76        // change to 0x77 if stage 04 said so

Adafruit_MPU6050 mpu;
Adafruit_BME280  bme;
bool bmeOk = false;

float gyroBiasZ = 0.0f;
float heading   = 0.0f;      // degrees, integrated, drifts
float pitch = 0, roll = 0;   // degrees, absolute
uint32_t lastUs = 0;

void calibrateGyro() {
  Serial.println(F("Hold STILL for 3s — measuring gyro bias..."));
  double s = 0; int n = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < 3000) {
    sensors_event_t a, g, tmp;
    mpu.getEvent(&a, &g, &tmp);
    s += g.gyro.z; n++;
    delayMicroseconds(2000);
  }
  gyroBiasZ = (n ? s / n : 0);
  Serial.printf("gyro Z bias = %.5f rad/s\n", gyroBiasZ);
}

void setup() {
  Serial.begin(115200); delay(300);
  Wire.begin(21, 22);
  Serial.println(F("\n=== SAHAYAK stage 05 : IMU + BME280 ==="));

  if (!mpu.begin(0x68, &Wire)) {
    Serial.println(F("MPU6050 NOT FOUND — go back to stage 04."));
    while (1) delay(1000);
  }
  mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
  mpu.setGyroRange(MPU6050_RANGE_250_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  Serial.println(F("MPU6050 ok"));

  bmeOk = bme.begin(BME_ADDR, &Wire);
  Serial.println(bmeOk ? F("BME280 ok") : F("BME280 NOT FOUND (continuing)"));

  calibrateGyro();
  lastUs = micros();
  Serial.println(F("command: g = recalibrate gyro, z = zero heading\n"));
}

void loop() {
  // --- integrate at full speed, every loop ---
  sensors_event_t a, g, tmp;
  mpu.getEvent(&a, &g, &tmp);

  uint32_t now = micros();
  float dt = (now - lastUs) / 1000000.0f;
  lastUs = now;
  if (dt > 0 && dt < 0.5f) {
    heading += (g.gyro.z - gyroBiasZ) * 57.2958f * dt;
    while (heading >= 360) heading -= 360;
    while (heading < 0)    heading += 360;
  }
  pitch = atan2f(-a.acceleration.x,
                 sqrtf(a.acceleration.y * a.acceleration.y +
                       a.acceleration.z * a.acceleration.z)) * 57.2958f;
  roll  = atan2f(a.acceleration.y, a.acceleration.z) * 57.2958f;

  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'g') calibrateGyro();
    else if (c == 'z') { heading = 0; Serial.println(F("heading zeroed")); }
  }

  // --- print at 5Hz ---
  static uint32_t t = 0;
  if (millis() - t < 200) return;
  t = millis();

  Serial.printf("hdg=%6.1f  pitch=%6.1f  roll=%6.1f", heading, pitch, roll);
  if (bmeOk) Serial.printf("  | %.1fC  %.1f%%RH  %.1fhPa",
                           bme.readTemperature(), bme.readHumidity(),
                           bme.readPressure() / 100.0f);
  if (fabsf(pitch) > 45 || fabsf(roll) > 45) Serial.print(F("  *** TILT ***"));
  Serial.println();
}

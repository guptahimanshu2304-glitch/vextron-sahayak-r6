/* =====================================================================
   SAHAYAK S04b - MPU6050 ADDED TO THE BME280
   Both devices now share the same two wires.

   This is the point where the I2C idea clicks: two sensors, two signal
   wires total. Adding the MPU6050 does NOT need new signal pins. You
   branch SDA and SCL to it, and the ESP32 talks to each by address.
     BME280  = 0x76
     MPU6050 = 0x68
   ---------------------------------------------------------------------

   WIRING - keep everything from S04a, add 4 wires

     MPU6050 VCC -> ESP32 3V3    <-- 3.3V ONLY
     MPU6050 GND -> ESP32 GND
     MPU6050 SDA -> ESP32 P21    (same wire as BME280 SDA)
     MPU6050 SCL -> ESP32 P22    (same wire as BME280 SCL)

   Easiest way on a breadboard: put both modules in the same rows as the
   SDA and SCL jumpers, so they share the row electrically. AD0 and INT
   on the MPU6050 stay unconnected. AD0 floating (or low) gives 0x68.

   ---------------------------------------------------------------------
   LIBRARIES - add these to the ones from S04a
     Adafruit MPU6050
     Adafruit Unified Sensor   (already installed for S04a)

   ---------------------------------------------------------------------
   IS IT A REAL MPU6050?
   MPU6500, MPU9250 and various clones are sold as MPU6050. They use a
   different register map and the Adafruit library will either fail or
   produce nonsense. The WHO_AM_I register settles it:
     0x68 = MPU6050, genuine
     0x70 = MPU6500      0x71 = MPU9250      0x73 = MPU9255
   This sketch reads it and tells you before you waste time debugging.

   ---------------------------------------------------------------------
   ABOUT THE HEADING NUMBER
   Heading comes from integrating the Z gyro. There is no magnetometer
   in an MPU6050, so nothing corrects the drift - it will wander several
   degrees per minute even sitting still, and faster once the robot
   vibrates. That is expected, not a fault, and it is precisely why
   SAHAYAK is teleoperated rather than autonomous. Pitch and roll do NOT
   drift, because gravity continuously corrects them through the
   accelerometer.

   ---------------------------------------------------------------------
   MOUNTING (matters more than the code)
     - Rigid to the chassis. Foam tape makes it read vibration.
     - Flat, axes lined up with the robot's axes.
     - As near the centre of rotation as you can manage.
     - Away from the motors - they are a vibration source.

   ---------------------------------------------------------------------
   SERIAL MONITOR: 115200, line ending "New Line"
     c  recalibrate gyro bias (hold still)   z  zero the heading
     s  I2C scan       i  chip identities    p  plotter    h  help
   ===================================================================== */

#include <Wire.h>
#include <Adafruit_BME280.h>
#include <Adafruit_MPU6050.h>

#define I2C_SDA   21
#define I2C_SCL   22
#define BME_ADDR  0x76
#define MPU_ADDR  0x68

Adafruit_BME280  bme;
Adafruit_MPU6050 mpu;
bool bmeOk = false, mpuOk = false;
bool plotterMode = false;

float pitch = 0, roll = 0, heading = 0;
float gyroZbias = 0, gyroXbias = 0, gyroYbias = 0;
unsigned long tImu = 0, tPrint = 0;

// ---------------- raw I2C ----------------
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
      if (a == 0x76 || a == 0x77) Serial.print("   <- BME280");
      if (a == 0x68)              Serial.print("   <- MPU6050");
      if (a == 0x69)              Serial.print("   <- MPU6050 with AD0 high, or AMG8833");
      Serial.println();
      found++;
    }
  }
  Serial.printf("  %d device(s)\n", found);
  if (found == 1)
    Serial.println("  Only one device. The second module's VCC, GND, SDA"
                   "\n  or SCL is not making contact.");
  Serial.println("----------------");
  Serial.println();
}

void identify() {
  Serial.println();
  Serial.println("--- CHIP IDENTITIES ---");

  uint8_t bmeId = readReg(BME_ADDR, 0xD0);
  Serial.printf("BME280 @0x%02X  ID=0x%02X  ", BME_ADDR, bmeId);
  if (bmeId == 0x60)                              Serial.println("BME280, genuine");
  else if (bmeId == 0x58 || bmeId == 0x56 || bmeId == 0x57)
                                                  Serial.println("BMP280 - no humidity");
  else if (bmeId == 0xFF)                         Serial.println("no response");
  else                                            Serial.println("unknown part");

  uint8_t who = readReg(MPU_ADDR, 0x75);   // WHO_AM_I
  Serial.printf("MPU    @0x%02X  ID=0x%02X  ", MPU_ADDR, who);
  switch (who) {
    case 0x68: Serial.println("MPU6050, genuine"); break;
    case 0x70: Serial.println("*** MPU6500, not MPU6050 ***"); break;
    case 0x71: Serial.println("*** MPU9250, not MPU6050 ***"); break;
    case 0x73: Serial.println("*** MPU9255, not MPU6050 ***"); break;
    case 0xFF: Serial.println("no response"); break;
    default:   Serial.println("unknown clone"); break;
  }
  Serial.println("-----------------------");
  Serial.println();
}

// The gyro reports a small non-zero rate even perfectly still. Measure
// that offset once and subtract it forever, or heading drifts fast.
void calibrateGyro() {
  if (!mpuOk) return;
  Serial.println();
  Serial.print("Gyro bias - DO NOT MOVE THE BOARD");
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
  Serial.println(" done");
  Serial.printf("bias x=%.5f y=%.5f z=%.5f rad/s\n",
                gyroXbias, gyroYbias, gyroZbias);
  Serial.println();
}

void printHelp() {
  Serial.println();
  Serial.println("  c = recalibrate gyro   z = zero heading");
  Serial.println("  s = I2C scan   i = identities   p = plotter   h = help");
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(300);

  Serial.println();
  Serial.println("=====================================");
  Serial.println("  SAHAYAK S04b : BME280 + MPU6050");
  Serial.println("=====================================");

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);

  i2cScan();
  identify();

  bmeOk = bme.begin(BME_ADDR, &Wire);
  Serial.printf("BME280  : %s\n", bmeOk ? "OK" : "FAILED");

  mpuOk = mpu.begin(MPU_ADDR, &Wire);
  Serial.printf("MPU6050 : %s\n", mpuOk ? "OK" : "FAILED");

  if (mpuOk) {
    // 4G is plenty for a ground robot and gives better resolution than
    // 8G or 16G. 500 deg/s covers any turn rate this robot can manage.
    // The 21 Hz filter cuts motor vibration without lagging real motion.
    mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    calibrateGyro();
  }

  printHelp();
  Serial.println("pitch   roll    head    tempC   hum%    hPa");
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
        Serial.println();
        Serial.println(plotterMode ? "PLOTTER ON" : "PLOTTER OFF");
        break;
    }
  }

  // ---- IMU at 50 Hz ----
  if (mpuOk && now - tImu >= 20) {
    float dt = (now - tImu) / 1000.0f;
    tImu = now;

    sensors_event_t a, g, t;
    mpu.getEvent(&a, &g, &t);

    // Accelerometer gives absolute tilt from gravity. Accurate on
    // average, but noisy the moment anything vibrates.
    float accPitch = atan2(-a.acceleration.x,
                     sqrt(a.acceleration.y * a.acceleration.y +
                          a.acceleration.z * a.acceleration.z)) * 57.2958f;
    float accRoll  = atan2(a.acceleration.y, a.acceleration.z) * 57.2958f;

    // Complementary filter: trust the gyro for fast motion, let the
    // accelerometer slowly pull it back to truth. 0.98/0.02 gives about
    // a 1 second correction time constant at 50 Hz.
    pitch = 0.98f * (pitch + (g.gyro.y - gyroYbias) * 57.2958f * dt)
          + 0.02f * accPitch;
    roll  = 0.98f * (roll  + (g.gyro.x - gyroXbias) * 57.2958f * dt)
          + 0.02f * accRoll;

    // Heading is pure integration with nothing to correct it. It drifts.
    heading += (g.gyro.z - gyroZbias) * 57.2958f * dt;
    while (heading >= 360) heading -= 360;
    while (heading < 0)    heading += 360;
  }

  // ---- output at 2 Hz ----
  if (now - tPrint < 500) return;
  tPrint = now;

  float tC = bmeOk ? bme.readTemperature() : 0;
  float hu = bmeOk ? bme.readHumidity() : 0;
  float pa = bmeOk ? bme.readPressure() / 100.0f : 0;

  if (plotterMode) {
    Serial.printf("pitch:%.1f\troll:%.1f\thead:%.1f\n", pitch, roll, heading);
    return;
  }

  Serial.printf("%6.1f  %6.1f  %6.1f  %6.2f  %5.1f  %6.1f\n",
                pitch, roll, heading, tC, hu, pa);
}

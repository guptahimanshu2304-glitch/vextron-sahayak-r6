/* =====================================================================
   SAHAYAK S04a - BME280 ALONE
   Temperature, humidity, pressure. First device on the I2C bus.

   Why this comes before the gas sensors matter: BME280's temperature
   and humidity readings are what compensate the MQ gas curves. A hot,
   humid day makes every MQ sensor read high, and without compensation
   that looks exactly like a gas leak.
   ---------------------------------------------------------------------

   WIRING - 4 wires, no resistors

     BME280 VIN (or VCC) -> ESP32  3V3   <-- 3.3V ONLY, NOT 5V
     BME280 GND          -> ESP32  GND
     BME280 SDA          -> ESP32  P21
     BME280 SCL          -> ESP32  P22

   On your NodeMCU-32S all four are clustered at the end away from USB:
     3V3  = upper row, 1st pin
     GND  = lower row, 1st pin
     P22  = lower row, 3rd pin
     P21  = lower row, 6th pin

   If your module has 6 pins (extra CSB and SDO), leave both unconnected.
   SDO floating gives address 0x76 on most boards. If the scan finds
   0x77 instead, change BME_ADDR below.

   ---------------------------------------------------------------------
   LIBRARIES (Tools > Manage Libraries)
     Adafruit BME280 Library
     Adafruit Unified Sensor
   Click "Install All" when it asks about dependencies - it needs
   Adafruit BusIO and will not compile without it.

   ---------------------------------------------------------------------
   IS IT ACTUALLY A BME280?
   A large share of cheap "BME280" modules are really BMP280 - pressure
   and temperature only, no humidity sensor at all. They look identical
   and sit at the same I2C address. This sketch reads the chip ID
   register directly and tells you which one you have, so you find out
   now rather than three days before the demo.
     0x60 = BME280   (temperature + humidity + pressure)
     0x58 = BMP280   (no humidity - it will always read 0)

   ---------------------------------------------------------------------
   SERIAL MONITOR: 115200 baud, line ending "New Line"
     s  rescan the I2C bus      i  chip identity
     p  toggle plotter mode     h  help
   ===================================================================== */

#include <Wire.h>
#include <Adafruit_BME280.h>

#define I2C_SDA   21
#define I2C_SCL   22
#define BME_ADDR  0x76      // try 0x77 if the scan says so

#define SEA_LEVEL_HPA  1013.25f   // for the altitude estimate

Adafruit_BME280 bme;
bool bmeOk = false;
bool plotterMode = false;
uint8_t chipId = 0xFF;
unsigned long tPrint = 0;

// ---------------- raw I2C helpers ----------------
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
      if (a == 0x76 || a == 0x77) Serial.print("   <- BME280 / BMP280");
      if (a == 0x68)              Serial.print("   <- MPU6050 (that's S04b)");
      if (a == 0x69)              Serial.print("   <- AMG8833? belongs on the Pi");
      Serial.println();
      found++;
    }
  }
  if (found == 0) {
    Serial.println("  NOTHING FOUND.");
    Serial.println("  Check, in this order:");
    Serial.println("   1. Is VIN on 3V3 and not floating?");
    Serial.println("   2. Are SDA and SCL swapped? (SDA=P21, SCL=P22)");
    Serial.println("   3. Is GND connected?");
    Serial.println("   4. Only if all else fails: add 4.7k from SDA to");
    Serial.println("      3V3 and SCL to 3V3. Most modules already have");
    Serial.println("      these, so try everything else first.");
  }
  Serial.println("----------------");
  Serial.println();
}

void identifyChip() {
  chipId = readReg(BME_ADDR, 0xD0);   // 0xD0 is the chip ID register
  Serial.println();
  Serial.println("--- CHIP IDENTITY ---");
  Serial.printf("chip ID register 0xD0 = 0x%02X\n", chipId);
  switch (chipId) {
    case 0x60:
      Serial.println("  BME280 confirmed.");
      Serial.println("  Temperature + humidity + pressure. This is what");
      Serial.println("  the project needs. Good.");
      break;
    case 0x58: case 0x56: case 0x57:
      Serial.println("  *** THIS IS A BMP280, NOT A BME280 ***");
      Serial.println("  Pressure and temperature only. NO HUMIDITY.");
      Serial.println("  Humidity will read 0.00 forever - not a bug.");
      Serial.println("  Temperature still works, so MQ temperature");
      Serial.println("  compensation still works. Humidity compensation");
      Serial.println("  does not. Buy a real BME280 when you can.");
      break;
    case 0x61:
      Serial.println("  BME680 - gas + humidity + pressure + temp.");
      Serial.println("  Needs a different library than this sketch uses.");
      break;
    case 0xFF:
      Serial.println("  No response. Nothing is answering at this address.");
      Serial.println("  Run 's' to scan and see what is actually there.");
      break;
    default:
      Serial.printf("  Unknown chip ID 0x%02X. Unexpected part.\n", chipId);
  }
  Serial.println("---------------------");
  Serial.println();
}

void printHelp() {
  Serial.println();
  Serial.println("  s = I2C scan   i = chip identity");
  Serial.println("  p = plotter    h = help");
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(300);

  Serial.println();
  Serial.println("=====================================");
  Serial.println("  SAHAYAK S04a : BME280");
  Serial.println("=====================================");
  Serial.printf("SDA=P%d  SCL=P%d  addr=0x%02X\n", I2C_SDA, I2C_SCL, BME_ADDR);

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);

  i2cScan();
  identifyChip();

  bmeOk = bme.begin(BME_ADDR, &Wire);
  Serial.printf("bme.begin() : %s\n", bmeOk ? "OK" : "FAILED");

  if (!bmeOk) {
    Serial.println();
    Serial.println("Library could not start the sensor.");
    Serial.println("If the scan found 0x77, change BME_ADDR to 0x77.");
    Serial.println("If the scan found nothing, it is a wiring problem.");
  } else {
    // Indoor navigation preset: heavier oversampling, filtered.
    // Reduces noise at the cost of update rate, which is fine at 1 Hz.
    bme.setSampling(Adafruit_BME280::MODE_NORMAL,
                    Adafruit_BME280::SAMPLING_X2,    // temperature
                    Adafruit_BME280::SAMPLING_X16,   // pressure
                    Adafruit_BME280::SAMPLING_X1,    // humidity
                    Adafruit_BME280::FILTER_X16,
                    Adafruit_BME280::STANDBY_MS_500);
  }

  printHelp();
  Serial.println("t(s)   tempC   hum%    hPa      alt_m");
}

void loop() {
  unsigned long now = millis();

  if (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 's': case 'S': i2cScan(); break;
      case 'i': case 'I': identifyChip(); break;
      case 'h': case 'H': printHelp(); break;
      case 'p': case 'P':
        plotterMode = !plotterMode;
        Serial.println();
        Serial.println(plotterMode
          ? "PLOTTER ON - Tools > Serial Plotter"
          : "PLOTTER OFF");
        break;
    }
  }

  if (now - tPrint < 500) return;
  tPrint = now;

  if (!bmeOk) {
    Serial.println("sensor not started - fix wiring, then reset the board");
    delay(1500);
    return;
  }

  float t  = bme.readTemperature();
  float h  = bme.readHumidity();
  float p  = bme.readPressure() / 100.0f;
  float a  = bme.readAltitude(SEA_LEVEL_HPA);

  if (plotterMode) {
    Serial.printf("tempC:%.2f\thum:%.1f\thPa:%.1f\n", t, h, p);
    return;
  }

  Serial.printf("%4lu   %5.2f   %5.1f   %6.1f   %6.1f",
                now / 1000, t, h, p, a);

  if (chipId == 0x58 || chipId == 0x56 || chipId == 0x57)
    Serial.print("   (BMP280 - humidity is fake)");

  Serial.println();
}

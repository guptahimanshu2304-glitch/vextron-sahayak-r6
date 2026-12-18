/* =====================================================================
   SAHAYAK S04a-BMP - BMP280 (the chip you actually have)

   Your module reported chip ID 0x58, which is a BMP280, not a BME280.
   Pressure and temperature only, no humidity. The Adafruit BME280
   library refuses to start it, which is why you saw all zeros. This
   sketch uses the BMP280 library instead, so it works.

   For SAHAYAK this is fine: the gas sensors need TEMPERATURE
   compensation, and that is exactly what a BMP280 provides. You only
   lose humidity compensation, which is a minor refinement.
   ---------------------------------------------------------------------

   WIRING - unchanged from before, 4 wires, no resistors
     BMP280 VIN -> ESP32 3V3    (3.3V only)
     BMP280 GND -> ESP32 GND
     BMP280 SDA -> ESP32 G21
     BMP280 SCL -> ESP32 G22

   ---------------------------------------------------------------------
   LIBRARY TO INSTALL (Tools > Manage Libraries)
     Adafruit BMP280 Library      <-- NOTE: BMP, not BME
   Click "Install All" for dependencies.
   You can keep the BME280 library installed too, no conflict.

   ---------------------------------------------------------------------
   SERIAL MONITOR: 115200 baud, line ending "New Line"
     s  rescan bus    i  chip id    p  plotter    h  help
   ===================================================================== */

#include <Wire.h>
#include <Adafruit_BMP280.h>

#define I2C_SDA   21
#define I2C_SCL   22
#define BMP_ADDR  0x76          // your scan found it here

#define SEA_LEVEL_HPA  1013.25f

Adafruit_BMP280 bmp;
bool bmpOk = false;
bool plotterMode = false;
unsigned long tPrint = 0;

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
      if (a == 0x76 || a == 0x77) Serial.print("   <- BMP280 / BME280");
      if (a == 0x68)              Serial.print("   <- MPU6050");
      Serial.println();
      found++;
    }
  }
  if (found == 0) Serial.println("  NOTHING FOUND - check wiring");
  Serial.println("----------------");
  Serial.println();
}

void identifyChip() {
  uint8_t id = readReg(BMP_ADDR, 0xD0);
  Serial.println();
  Serial.println("--- CHIP IDENTITY ---");
  Serial.printf("chip ID = 0x%02X  ", id);
  if (id == 0x58)      Serial.println("BMP280 - temp + pressure (this sketch is correct)");
  else if (id == 0x60) Serial.println("BME280 - use the S04a_bme280 sketch instead for humidity");
  else if (id == 0xFF) Serial.println("no response");
  else                 Serial.printf("unexpected 0x%02X\n", id);
  Serial.println("---------------------");
  Serial.println();
}

void printHelp() {
  Serial.println();
  Serial.println("  s = scan   i = chip id   p = plotter   h = help");
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(300);

  Serial.println();
  Serial.println("=====================================");
  Serial.println("  SAHAYAK S04a : BMP280");
  Serial.println("=====================================");
  Serial.printf("SDA=G%d  SCL=G%d  addr=0x%02X\n", I2C_SDA, I2C_SCL, BMP_ADDR);

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);

  i2cScan();
  identifyChip();

  bmpOk = bmp.begin(BMP_ADDR);
  Serial.printf("bmp.begin() : %s\n", bmpOk ? "OK" : "FAILED");
  if (!bmpOk)
    Serial.println("If this failed but the scan found 0x76, try BMP_ADDR = 0x77.");

  if (bmpOk) {
    bmp.setSampling(Adafruit_BMP280::MODE_NORMAL,
                    Adafruit_BMP280::SAMPLING_X2,
                    Adafruit_BMP280::SAMPLING_X16,
                    Adafruit_BMP280::FILTER_X16,
                    Adafruit_BMP280::STANDBY_MS_500);
  }

  printHelp();
  Serial.println("t(s)   tempC    hPa      alt_m");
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
        Serial.println(plotterMode ? "\nPLOTTER ON" : "\nPLOTTER OFF");
        break;
    }
  }

  if (now - tPrint < 500) return;
  tPrint = now;

  if (!bmpOk) {
    Serial.println("sensor not started - fix wiring or address, then reset");
    delay(1500);
    return;
  }

  float t = bmp.readTemperature();
  float p = bmp.readPressure() / 100.0f;
  float a = bmp.readAltitude(SEA_LEVEL_HPA);

  if (plotterMode) {
    Serial.printf("tempC:%.2f\thPa:%.1f\n", t, p);
    return;
  }

  Serial.printf("%4lu   %5.2f   %6.1f   %6.1f\n", now / 1000, t, p, a);
}

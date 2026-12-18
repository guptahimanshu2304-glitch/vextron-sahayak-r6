/* =====================================================================
   SAHAYAK — STAGE 04 — I2C SCAN
   Adds nothing functional. Proves the bus before you write driver code.
   Ten minutes here saves an hour of "why won't the IMU init".

   WIRING
     MPU6050 VCC -> 3.3V   SDA -> IO21   SCL -> IO22   GND -> GND
     BME280  VCC -> 3.3V   SDA -> IO21   SCL -> IO22   GND -> GND
     Pull-ups: most breakouts have 4.7k on board. Two boards in parallel
     = 2.35k, still fine. A third would start to be a problem.

   EXPECTED OUTPUT: 0x68 (MPU6050) and 0x76 (BME280). Exactly those two.

   IF YOU SEE:
     nothing      -> SDA/SCL swapped, or no GND between boards, or the
                     module is a 5V-only clone. Check VCC first.
     0x69         -> MPU6050 with AD0 pulled high. Either ground AD0 or
                     change the address in stage 05. NOTE: 0x69 is also
                     the AMG8833's address, and the AMG8833 belongs on
                     the Pi, not here. If both ended up on this bus you
                     have a collision — move the thermal cam back.
     0x77         -> BME280 clone with SDO high. Use 0x77 in stage 05.
     0x76 but it  -> you may have a BMP280 (no humidity) sold as BME280.
     reports no      Stage 05 prints the chip ID so you will know.
     humidity
   ===================================================================== */

#include <Wire.h>

void setup() {
  Serial.begin(115200);
  delay(300);
  Wire.begin(21, 22);
  Wire.setClock(100000);          // start slow. speed up later if you like.
  Serial.println(F("\n=== SAHAYAK stage 04 : I2C scan ==="));
}

void loop() {
  static uint32_t t = 0;
  if (millis() - t < 3000) return;
  t = millis();

  int found = 0;
  Serial.println(F("scanning..."));
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  found 0x%02X", a);
      if (a == 0x68) Serial.print(F("  <- MPU6050"));
      if (a == 0x69) Serial.print(F("  <- MPU6050(AD0 high) or AMG8833(wrong bus!)"));
      if (a == 0x76) Serial.print(F("  <- BME280"));
      if (a == 0x77) Serial.print(F("  <- BME280 alt addr"));
      Serial.println();
      found++;
    }
  }
  if (!found) Serial.println(F("  NOTHING. Check VCC, GND, SDA=21, SCL=22."));
  Serial.printf("total: %d device(s)\n\n", found);
}

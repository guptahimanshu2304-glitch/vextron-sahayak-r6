/* =====================================================================
   SAHAYAK — STAGE 00 — BOARD CHECK
   Nothing is connected. This proves the board, the cable, the driver
   and the toolchain all work before you blame a sensor for their sins.

   WIRING: ESP32 DevKit V1 -> USB -> laptop. That is all.

   PASS: LED blinks. Serial prints at 115200. Chip info looks sane.
   If upload fails: hold BOOT while it says "Connecting...", and check
   you have a DATA usb cable, not a charge-only one.
   ===================================================================== */

#define LED_PIN 2   // onboard LED on most DevKit V1 boards
                    // NOTE: IO2 becomes the sonar TRIG in stage 06.
                    // That is fine, they never coexist.

void setup() {
  Serial.begin(115200);
  delay(500);
  pinMode(LED_PIN, OUTPUT);

  Serial.println();
  Serial.println(F("=== SAHAYAK stage 00 : board check ==="));
  Serial.printf("Chip model    : %s\n", ESP.getChipModel());
  Serial.printf("Chip revision : %d\n", ESP.getChipRevision());
  Serial.printf("CPU freq      : %d MHz\n", getCpuFrequencyMhz());
  Serial.printf("Flash size    : %d bytes\n", ESP.getFlashChipSize());
  Serial.printf("Free heap     : %d bytes\n", ESP.getFreeHeap());
  Serial.printf("Arduino core  : %d.%d.%d\n",
                ESP_ARDUINO_VERSION_MAJOR,
                ESP_ARDUINO_VERSION_MINOR,
                ESP_ARDUINO_VERSION_PATCH);
  Serial.println(F("If you can read this, stage 00 passes."));
  Serial.println(F("Write down the core version. Stage 08 cares about it."));
}

void loop() {
  static uint32_t t = 0;
  static bool on = false;
  if (millis() - t >= 500) {          // non-blocking from the very first
    t = millis();                     // sketch. no delay() anywhere, ever.
    on = !on;
    digitalWrite(LED_PIN, on);
    Serial.printf("alive  uptime=%lus  heap=%u\n", millis() / 1000UL,
                  ESP.getFreeHeap());
  }
}

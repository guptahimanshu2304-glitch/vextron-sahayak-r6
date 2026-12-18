/* SAHAYAK S00 - TOOLCHAIN CHECK
 * Nothing wired. Proves board, USB cable and Arduino setup all work.
 * Do this first. If S00 fails, no later stage will work either.
 *
 * PASS: onboard LED blinks, serial prints a counter, reset button
 *       restarts the count from 0.
 */

#define LED_PIN 2   // onboard LED on most DevKit V1 boards
                    // NOTE: IO2 is also the sonar TRIG from S05 onward.
                    // That is fine - S05 stops using it as an LED.

unsigned long lastBlink = 0, lastPrint = 0;
uint32_t counter = 0;
bool ledState = false;

void setup() {
  Serial.begin(115200);
  delay(300);
  pinMode(LED_PIN, OUTPUT);

  Serial.println();
  Serial.println("=== SAHAYAK S00 : hello ===");
  Serial.printf("Arduino-ESP32 core: %d.%d.%d\n",
                ESP_ARDUINO_VERSION_MAJOR,
                ESP_ARDUINO_VERSION_MINOR,
                ESP_ARDUINO_VERSION_PATCH);
  Serial.printf("CPU freq   : %lu MHz\n", (unsigned long)getCpuFrequencyMhz());
  Serial.printf("Free heap  : %lu bytes\n", (unsigned long)ESP.getFreeHeap());
  Serial.println("If you can read this, the toolchain is good.");
  Serial.println();
}

void loop() {
  unsigned long now = millis();

  // Non-blocking blink. Note: no delay() anywhere in this project.
  // A blocking delay in any loop causes motor stutter later on.
  if (now - lastBlink >= 500) {
    lastBlink = now;
    ledState = !ledState;
    digitalWrite(LED_PIN, ledState);
  }

  if (now - lastPrint >= 1000) {
    lastPrint = now;
    Serial.printf("alive %lu  uptime %lus\n",
                  (unsigned long)counter++, now / 1000);
  }
}

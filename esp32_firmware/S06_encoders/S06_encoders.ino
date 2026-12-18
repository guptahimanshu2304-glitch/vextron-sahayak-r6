/* SAHAYAK S06 - WHEEL ENCODERS (middle wheels)
 *
 * NEW WIRING
 *   Left  middle motor encoder OUT -> IO16
 *   Right middle motor encoder OUT -> IO17
 *   Encoder VCC -> 3.3V (or 5V with a 10k/15k divider on the OUT line)
 *   Encoder GND -> common GND
 *
 * IO16/IO17 WERE THE GPS PINS in the old design doc. GPS moved to the
 * Pi 5 - it is a receive-only satellite device and belongs with the SSD
 * for logging. These two pins are now encoders.
 *
 * CHECK YOUR ENCODER'S OUTPUT VOLTAGE with a multimeter before wiring.
 * Many hall encoders on 12V gearmotors output 5V. If yours does, put a
 * 10k/15k divider on each OUT line, same as the sonar echoes.
 *
 * ONE CHANNEL PER MOTOR = SPEED WITHOUT DIRECTION.
 * You only have two free pins, so no quadrature. That means the encoder
 * tells you HOW FAST the wheel turned but not WHICH WAY. That is fine
 * here: SAHAYAK is teleoperated, so the firmware already knows which
 * direction it commanded, and it applies that sign to the tick count.
 * Ticks are only wrong if the wheel is being back-driven, e.g. sliding
 * down a slope with motors off. Do not trust odometry after a slide.
 *
 * ============================================================
 * MEASURE TICKS_PER_WHEEL_REV BEFORE ODOMETRY MEANS ANYTHING
 * ============================================================
 * Procedure, takes 2 minutes:
 *   1. Flash this sketch. Open serial monitor.
 *   2. Mark the wheel and the chassis with a pen so you can see one
 *      full revolution.
 *   3. Send 'z' to zero the counters.
 *   4. Turn that wheel by hand EXACTLY 10 full revolutions, slowly.
 *   5. Read the tick count. Divide by 10. That is TICKS_PER_WHEEL_REV.
 *   6. Do the same for the other side. They should match. If they do
 *      not, you have two different motors or a flaky connection.
 *
 * Do 10 revolutions rather than 1 - it divides your counting error by
 * ten and averages out gear backlash.
 *
 * Also measure WHEEL_DIAMETER_MM with calipers. Measure the wheel
 * loaded (robot's weight on it) if it is rubber, because a squashed
 * tyre has a smaller effective radius and that error compounds over
 * every metre you drive.
 * ============================================================
 *
 * PASS CRITERIA
 *   1. Spin left wheel by hand -> only the left count rises.
 *   2. Spin fast -> RPM number climbs and is roughly plausible.
 *   3. Stop -> RPM decays to 0 within ~1 second.
 *   4. 10 revolutions gives a consistent tick count across 3 tries
 *      (within about 2%).
 */

#define ENC_LEFT_PIN   16
#define ENC_RIGHT_PIN  17

// ---- FILL THESE IN AFTER MEASURING. The defaults are placeholders. ----
#define TICKS_PER_WHEEL_REV  20.0f   // <<< MEASURE THIS. Not a guess.
#define WHEEL_DIAMETER_MM   100.0f   // <<< MEASURE THIS with calipers.
// -----------------------------------------------------------------------

#define WHEEL_CIRC_MM  (3.14159f * WHEEL_DIAMETER_MM)
#define MM_PER_TICK    (WHEEL_CIRC_MM / TICKS_PER_WHEEL_REV)

volatile uint32_t tickLeft = 0, tickRight = 0;
volatile uint32_t lastTickUsL = 0, lastTickUsR = 0;

uint32_t prevTickLeft = 0, prevTickRight = 0;
float rpmLeft = 0, rpmRight = 0;
float distLeftMm = 0, distRightMm = 0;
unsigned long lastCalc = 0, lastPrint = 0;

// Debounce in the ISR. Cheap hall encoders bounce; without this you get
// double counts at low speed and your odometry reads long.
#define MIN_TICK_INTERVAL_US 500

void IRAM_ATTR isrLeft() {
  uint32_t now = micros();
  if (now - lastTickUsL > MIN_TICK_INTERVAL_US) { lastTickUsL = now; tickLeft++; }
}
void IRAM_ATTR isrRight() {
  uint32_t now = micros();
  if (now - lastTickUsR > MIN_TICK_INTERVAL_US) { lastTickUsR = now; tickRight++; }
}

void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(ENC_LEFT_PIN,  INPUT_PULLUP);
  pinMode(ENC_RIGHT_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_LEFT_PIN),  isrLeft,  RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_RIGHT_PIN), isrRight, RISING);

  Serial.println();
  Serial.println("=== SAHAYAK S06 : wheel encoders ===");
  Serial.printf("TICKS_PER_WHEEL_REV = %.1f  (measure and correct this)\n",
                TICKS_PER_WHEEL_REV);
  Serial.printf("MM_PER_TICK = %.2f mm\n", MM_PER_TICK);
  Serial.println("Send 'z' to zero counters, then turn a wheel 10 revs.");
  Serial.println();
  Serial.println("ticksL\ticksR\trpmL\trpmR\tdistL_mm\tdistR_mm");
  lastCalc = millis();
}

void loop() {
  unsigned long now = millis();

  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'z' || c == 'Z') {
      noInterrupts();
      tickLeft = tickRight = 0;
      interrupts();
      prevTickLeft = prevTickRight = 0;
      distLeftMm = distRightMm = 0;
      Serial.println("--- counters zeroed ---");
    }
  }

  // Recompute speed at 5 Hz. Longer window = smoother, less responsive.
  if (now - lastCalc >= 200) {
    float dt = (now - lastCalc) / 1000.0f;
    lastCalc = now;

    noInterrupts();
    uint32_t tl = tickLeft, tr = tickRight;
    interrupts();

    uint32_t dL = tl - prevTickLeft;
    uint32_t dR = tr - prevTickRight;
    prevTickLeft = tl; prevTickRight = tr;

    rpmLeft  = (dL / TICKS_PER_WHEEL_REV) / dt * 60.0f;
    rpmRight = (dR / TICKS_PER_WHEEL_REV) / dt * 60.0f;

    // Unsigned here. In S09 the commanded DIR bit supplies the sign.
    distLeftMm  += dL * MM_PER_TICK;
    distRightMm += dR * MM_PER_TICK;
  }

  if (now - lastPrint >= 500) {
    lastPrint = now;
    noInterrupts();
    uint32_t tl = tickLeft, tr = tickRight;
    interrupts();
    Serial.printf("%lu\t%lu\t%.0f\t%.0f\t%.0f\t\t%.0f\n",
                  (unsigned long)tl, (unsigned long)tr,
                  rpmLeft, rpmRight, distLeftMm, distRightMm);
  }
}

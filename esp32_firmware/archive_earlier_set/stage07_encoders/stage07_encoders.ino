/* =====================================================================
   SAHAYAK — STAGE 07 — WHEEL ENCODERS (middle wheels)
   Test this BEFORE the motors: you spin the wheel by hand, so there is
   no way to break anything, and stage 08 then gets a free closed-loop
   sanity check.

   WIRING
     Encoder A-out (left  middle motor) -> IO16
     Encoder A-out (right middle motor) -> IO17
     Encoder VCC -> 3.3V   (check your motor's spec — if it is a 5V
                            encoder, its output is 5V and needs the same
                            10k/15k divider as the sonar echoes)
     Encoder GND -> common GND

   ---------------------------------------------------------------------
   SINGLE CHANNEL, NOT QUADRATURE
   ---------------------------------------------------------------------
   You have two free pins, and two motors, so that is one channel each.
   A single channel counts ticks but cannot tell direction — so we take
   direction from the COMMANDED motor direction instead. That is fine
   here because nothing else drives these wheels.

   Where it breaks: if the robot is pushed, or slides backwards down
   rubble while commanded forward, odometry counts those ticks as
   forward travel. Combined with wheel slip on debris, treat the
   distance number as an ESTIMATE, and say so. It bounds your dead
   reckoning error, it does not eliminate it.

   ---------------------------------------------------------------------
   TICKS PER REVOLUTION — YOU MUST MEASURE THIS
   ---------------------------------------------------------------------
   TICKS_PER_REV = encoder CPR x gearbox ratio. A common 12V 60RPM
   encoder motor is 11 CPR x ~90:1 = 990, but yours may differ. Do not
   guess. Method: reset the board, mark the wheel, turn it EXACTLY one
   full revolution slowly by hand, read the count. Repeat 3 times and
   average. Put the answer in TICKS_PER_REV below.

   Then measure the wheel diameter with calipers for WHEEL_DIA_MM.

   PASS: one hand-turn of the wheel = TICKS_PER_REV counts, repeatable
   within a few percent. Count does NOT creep while the wheel is still —
   if it does, you have contact bounce; drop DEBOUNCE_US or add a 0.1uF
   cap from the encoder output to GND.
   ===================================================================== */

#define PIN_ENC_L   16
#define PIN_ENC_R   17

#define TICKS_PER_REV   990.0f    // <-- MEASURE. see above.
#define WHEEL_DIA_MM    65.0f     // <-- MEASURE with calipers.
#define DEBOUNCE_US     150       // ignore edges closer than this

volatile int32_t  tickL = 0, tickR = 0;
volatile uint32_t lastL = 0, lastR = 0;
int8_t dirL = +1, dirR = +1;      // in stage 11 this comes from the
                                  // motor command, not from the encoder

void IRAM_ATTR isrL() {
  uint32_t n = micros();
  if (n - lastL < DEBOUNCE_US) return;
  lastL = n; tickL += dirL;
}
void IRAM_ATTR isrR() {
  uint32_t n = micros();
  if (n - lastR < DEBOUNCE_US) return;
  lastR = n; tickR += dirR;
}

float ticksToMM(int32_t t) {
  return (t / TICKS_PER_REV) * (3.14159265f * WHEEL_DIA_MM);
}

void setup() {
  Serial.begin(115200); delay(300);
  pinMode(PIN_ENC_L, INPUT_PULLUP);
  pinMode(PIN_ENC_R, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L), isrL, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R), isrR, RISING);
  Serial.println(F("\n=== SAHAYAK stage 07 : encoders ==="));
  Serial.println(F("Turn each wheel one full revolution by hand."));
  Serial.printf("Expecting ~%.0f ticks per rev.\n", TICKS_PER_REV);
  Serial.println(F("commands: z = zero counters\n"));
}

void loop() {
  if (Serial.available() && Serial.read() == 'z') {
    noInterrupts(); tickL = 0; tickR = 0; interrupts();
    Serial.println(F("counters zeroed"));
  }

  static uint32_t t = 0;
  if (millis() - t < 250) return;
  t = millis();

  noInterrupts();
  int32_t l = tickL, r = tickR;
  interrupts();

  Serial.printf("L: %6ld ticks (%7.1f mm, %5.2f rev)   "
                "R: %6ld ticks (%7.1f mm, %5.2f rev)\n",
                (long)l, ticksToMM(l), l / TICKS_PER_REV,
                (long)r, ticksToMM(r), r / TICKS_PER_REV);
}

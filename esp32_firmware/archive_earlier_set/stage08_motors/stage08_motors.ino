/* =====================================================================
   SAHAYAK — STAGE 08 — CYTRON MDD10A MOTOR DRIVE
   The stage that can actually hurt you or break the robot. Read all of
   the safety notes before you connect the battery.

   ---------------------------------------------------------------------
   *** WHEELS OFF THE GROUND. CHASSIS ON A BOX. ***
   *** DO NOT SKIP THIS. A skid-steer robot at full duty on a bench
   *** will launch itself off the table and take the LiPo with it.
   ---------------------------------------------------------------------

   WIRING
     MDD10A PWM1 <- IO25      motor left  (2-3 motors paralleled)
     MDD10A DIR1 <- IO26
     MDD10A PWM2 <- IO32      motor right
     MDD10A DIR2 <- IO33
     MDD10A GND  <- ESP32 GND  (signal ground MUST be common)
     MDD10A B+/B- <- 3S LiPo through the 20A fuse
     Motor outputs -> the six BO motors, 3 per channel

   ---------------------------------------------------------------------
   *** HARDWARE FIX REQUIRED — FIRMWARE CANNOT DO THIS ***
   ---------------------------------------------------------------------
   IO25/26/32/33 FLOAT for ~200ms between reset and setup() running.
   The MDD10A sees an undefined input in that window, on every single
   reset, every brownout, every upload. That can be a twitch or it can
   be a full-speed lurch.

   Fit a 10k pulldown from EACH of the four pins to GND. Four resistors.
   Do it before you connect the battery, not after. Put it in the PCB
   chat's netlist as well so it does not get lost.

   ---------------------------------------------------------------------
   FIRST POWER-UP PROCEDURE
   ---------------------------------------------------------------------
   1. Pulldowns fitted. Verified with a multimeter.
   2. Wheels off the ground.
   3. Power the ESP32 from USB ONLY. No battery yet.
   4. Upload. Confirm serial says DISARMED and both duties are 0.
   5. Scope or meter the PWM pins: should be 0V.
   6. NOW connect the battery. Nothing should move.
   7. Type 'a' to arm. Then 'w' for a gentle forward.
   8. Keep one hand on the battery connector the whole time.

   ---------------------------------------------------------------------
   COMMANDS: a=arm  x=DISARM(instant stop)  w/s=throttle  a/d... no —
     use:  w = throttle +10    s = throttle -10
           q = steer left -10  e = steer right +10
           space / x = STOP AND DISARM
           0 = zero throttle and steer, stay armed
   ---------------------------------------------------------------------

   PASS: ramps smoothly both directions, both channels, stops instantly
   on x. Nothing gets warm after 2 minutes. No PWM whine (20kHz is above
   hearing — if you hear a whine, your PWM frequency did not take).
   ===================================================================== */

#define PIN_PWM_L 25
#define PIN_DIR_L 26
#define PIN_PWM_R 32
#define PIN_DIR_R 33

#define PWM_FREQ  20000        // 20kHz: above hearing, within MDD10A spec
#define PWM_RES   10           // 0..1023
#define PWM_MAX   1023

#define RAMP_PER_TICK 25       // duty steps per 20ms -> ~0.8s 0->full.
                               // Ramping is not politeness, it stops the
                               // 6-motor inrush from browning out the ESP32.
#define DEADBAND   8           // below this, just stop. avoids buzzing.
#define TEST_CAP   60          // % — bench testing never needs more

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  #define PWM_ATTACH(p)     ledcAttach((p), PWM_FREQ, PWM_RES)
  #define PWM_WRITE(p,c,d)  ledcWrite((p), (d))
#else
  #define PWM_ATTACH(p)     /* handled in setup for 2.x */
  #define PWM_WRITE(p,c,d)  ledcWrite((c), (d))
#endif

bool  armed = false;
int   throttle = 0, steer = 0;      // -100..100 requested
int   dutyL = 0, dutyR = 0;         // -1023..1023 actual, ramped

void applyChannel(int pin_pwm, int pin_dir, int ch, int duty) {
  bool fwd = (duty >= 0);
  int  mag = abs(duty);
  if (mag < DEADBAND) mag = 0;
  if (mag > PWM_MAX)  mag = PWM_MAX;
  digitalWrite(pin_dir, fwd ? HIGH : LOW);
  PWM_WRITE(pin_pwm, ch, mag);
}

void hardStop() {
  dutyL = dutyR = 0; throttle = 0; steer = 0;
  applyChannel(PIN_PWM_L, PIN_DIR_L, 0, 0);
  applyChannel(PIN_PWM_R, PIN_DIR_R, 1, 0);
}

void setup() {
  Serial.begin(115200); delay(300);

  pinMode(PIN_DIR_L, OUTPUT); digitalWrite(PIN_DIR_L, LOW);
  pinMode(PIN_DIR_R, OUTPUT); digitalWrite(PIN_DIR_R, LOW);

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_PWM_L, PWM_FREQ, PWM_RES);
  ledcAttach(PIN_PWM_R, PWM_FREQ, PWM_RES);
#else
  ledcSetup(0, PWM_FREQ, PWM_RES); ledcAttachPin(PIN_PWM_L, 0);
  ledcSetup(1, PWM_FREQ, PWM_RES); ledcAttachPin(PIN_PWM_R, 1);
#endif
  hardStop();

  Serial.println(F("\n=== SAHAYAK stage 08 : MDD10A ==="));
  Serial.println(F("STATE: DISARMED. Wheels off the ground?"));
  Serial.println(F("a=arm  x=stop+disarm  w/s=throttle  q/e=steer  0=neutral"));
  Serial.printf("bench cap = %d%%\n\n", TEST_CAP);
}

void loop() {
  // ---- commands ----
  if (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'a': armed = true;  Serial.println(F(">> ARMED")); break;
      case 'x': case ' ': armed = false; hardStop();
                Serial.println(F(">> DISARMED, stopped")); break;
      case 'w': throttle += 10; break;
      case 's': throttle -= 10; break;
      case 'q': steer    -= 10; break;
      case 'e': steer    += 10; break;
      case '0': throttle = 0; steer = 0; break;
    }
    throttle = constrain(throttle, -TEST_CAP, TEST_CAP);
    steer    = constrain(steer,    -TEST_CAP, TEST_CAP);
  }

  // ---- mixer + ramp, every 20ms ----
  static uint32_t t = 0;
  if (millis() - t < 20) return;
  t = millis();

  int tgtL = 0, tgtR = 0;
  if (armed) {
    // differential mixer: throttle +/- steer, clipped to +/-100, scaled
    int l = throttle + steer;
    int r = throttle - steer;
    l = constrain(l, -100, 100);
    r = constrain(r, -100, 100);
    tgtL = (int)(l * PWM_MAX / 100.0f);
    tgtR = (int)(r * PWM_MAX / 100.0f);
  }

  // ramp toward target — never step straight to a new duty
  if      (dutyL < tgtL) dutyL = min(dutyL + RAMP_PER_TICK, tgtL);
  else if (dutyL > tgtL) dutyL = max(dutyL - RAMP_PER_TICK, tgtL);
  if      (dutyR < tgtR) dutyR = min(dutyR + RAMP_PER_TICK, tgtR);
  else if (dutyR > tgtR) dutyR = max(dutyR - RAMP_PER_TICK, tgtR);

  applyChannel(PIN_PWM_L, PIN_DIR_L, 0, dutyL);
  applyChannel(PIN_PWM_R, PIN_DIR_R, 1, dutyR);

  static uint32_t p = 0;
  if (millis() - p >= 500) {
    p = millis();
    Serial.printf("%s thr=%4d str=%4d | dutyL=%5d dutyR=%5d\n",
                  armed ? "ARMED   " : "DISARMED", throttle, steer, dutyL, dutyR);
  }
}

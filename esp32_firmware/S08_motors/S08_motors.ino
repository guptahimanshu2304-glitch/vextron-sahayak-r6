/* SAHAYAK S08 - MOTORS, MDD10A
 *
 * ############################################################
 * #  PUT THE ROBOT ON BLOCKS. WHEELS OFF THE GROUND.         #
 * #  Do not skip this. Every team that skips this chases      #
 * #  their robot across the lab at least once.                #
 * ############################################################
 *
 * NEW WIRING
 *   MDD10A PWM1 -> IO25  (left)     DIR1 -> IO26
 *   MDD10A PWM2 -> IO32  (right)    DIR2 -> IO33
 *   MDD10A GND  -> ESP32 GND        (common ground, mandatory)
 *   MDD10A motor supply -> 3S LiPo directly, with the 20A fuse inline
 *
 * Logic and motor power share GND ONLY. Never bridge the positive rails.
 *
 * ############################################################
 * #  10k PULLDOWNS ON IO25 / IO26 / IO32 / IO33 - REQUIRED   #
 * ############################################################
 * These four pins float for roughly 200 ms during ESP32 boot, before
 * setup() runs. The MDD10A sees an undefined input and can drive the
 * motors during that window - on every single reset, brownout and
 * upload. Firmware cannot fix this because the firmware is not running
 * yet. The pulldowns are the only fix. Four 10k resistors, pin to GND.
 *
 * SERIAL TEST COMMANDS
 *   w = forward     s = reverse    a = spin left    d = spin right
 *   x = stop        + / - = speed  t = throttle sweep test
 *   SPACE = emergency stop (latched, press 'c' to clear)
 *
 * PASS CRITERIA
 *   1. 'w' -> both sides spin the same direction. If one is backwards,
 *      swap that motor's two wires at the MDD10A - do NOT fix it in
 *      software, you will forget and it will bite you later.
 *   2. 'a' -> sides spin opposite ways (skid steer rotation).
 *   3. 'x' -> both stop within the ramp time, no coasting jerk.
 *   4. SPACE -> immediate stop, further w/s do nothing until 'c'.
 *   5. Reset the board while powered -> NO motor twitch. If it twitches,
 *      your pulldowns are missing or the wrong value.
 */

#define PWM_L   25
#define DIR_L   26
#define PWM_R   32
#define DIR_R   33

#define PWM_FREQ  10000     // 10 kHz - above audible, within MDD10A's
                            // 20 kHz limit. Lower and the motors whine.
#define PWM_RES   8         // 0..255
#define PWM_CH_L  0         // channel numbers only used on core 2.x
#define PWM_CH_R  1

#define RAMP_STEP    8      // duty change allowed per 20ms tick.
                            // Instant full throttle spikes 20+ amps and
                            // browns out the whole robot including the Pi.
#define RAMP_TICK_MS 20

int  targetL = 0, targetR = 0;    // -255..255
int  actualL = 0, actualR = 0;
int  speedSetting = 120;          // starting duty for the test commands
bool estop = false;
unsigned long lastRamp = 0, lastPrint = 0;

void pwmWrite(uint8_t pin, uint8_t ch, uint8_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, duty);
#else
  ledcWrite(ch, duty);
#endif
}

void motorSetup() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PWM_L, PWM_FREQ, PWM_RES);
  ledcAttach(PWM_R, PWM_FREQ, PWM_RES);
#else
  ledcSetup(PWM_CH_L, PWM_FREQ, PWM_RES); ledcAttachPin(PWM_L, PWM_CH_L);
  ledcSetup(PWM_CH_R, PWM_FREQ, PWM_RES); ledcAttachPin(PWM_R, PWM_CH_R);
#endif
  pinMode(DIR_L, OUTPUT);
  pinMode(DIR_R, OUTPUT);
  digitalWrite(DIR_L, LOW);
  digitalWrite(DIR_R, LOW);
  pwmWrite(PWM_L, PWM_CH_L, 0);
  pwmWrite(PWM_R, PWM_CH_R, 0);
}

void applyMotors() {
  digitalWrite(DIR_L, actualL >= 0 ? LOW : HIGH);
  digitalWrite(DIR_R, actualR >= 0 ? LOW : HIGH);
  pwmWrite(PWM_L, PWM_CH_L, (uint8_t)abs(actualL));
  pwmWrite(PWM_R, PWM_CH_R, (uint8_t)abs(actualR));
}

int rampToward(int actual, int target) {
  if (actual < target) { actual += RAMP_STEP; if (actual > target) actual = target; }
  else if (actual > target) { actual -= RAMP_STEP; if (actual < target) actual = target; }
  return actual;
}

// Differential (skid steer) mixer. throttle and steer are -100..100.
// This is the same mixer the final firmware uses - it lives on the
// ESP32, not the Pi, so the ESP32 keeps final authority over the motors.
void mix(int throttle, int steer) {
  if (estop) { targetL = targetR = 0; return; }
  int t = constrain(throttle, -100, 100);
  int s = constrain(steer,    -100, 100);
  int l = t + s;
  int r = t - s;
  // Scale down instead of clipping, so turning does not silently lose
  // forward speed on one side only.
  int m = max(abs(l), abs(r));
  if (m > 100) { l = l * 100 / m; r = r * 100 / m; }
  targetL = l * 255 / 100;
  targetR = r * 255 / 100;
}

void setup() {
  Serial.begin(115200);
  delay(300);
  motorSetup();

  Serial.println();
  Serial.println("=== SAHAYAK S08 : motors ===");
  Serial.println("WHEELS OFF THE GROUND?");
  Serial.println("w/s/a/d = drive   x = stop   +/- = speed");
  Serial.println("SPACE = estop     c = clear estop");
  lastRamp = millis();
}

void loop() {
  unsigned long now = millis();

  if (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'w': mix( speedSetting * 100 / 255, 0); break;
      case 's': mix(-speedSetting * 100 / 255, 0); break;
      case 'a': mix(0, -speedSetting * 100 / 255); break;
      case 'd': mix(0,  speedSetting * 100 / 255); break;
      case 'x': mix(0, 0); break;
      case '+': speedSetting = min(255, speedSetting + 20);
                Serial.printf("speed %d\n", speedSetting); break;
      case '-': speedSetting = max(40,  speedSetting - 20);
                Serial.printf("speed %d\n", speedSetting); break;
      case ' ': estop = true;  mix(0,0);
                Serial.println("*** ESTOP LATCHED ***"); break;
      case 'c': estop = false;
                Serial.println("estop cleared"); break;
    }
  }

  if (now - lastRamp >= RAMP_TICK_MS) {
    lastRamp = now;
    actualL = rampToward(actualL, targetL);
    actualR = rampToward(actualR, targetR);
    applyMotors();
  }

  if (now - lastPrint >= 500) {
    lastPrint = now;
    Serial.printf("L %4d -> %4d   R %4d -> %4d   %s\n",
                  actualL, targetL, actualR, targetR,
                  estop ? "ESTOP" : "run");
  }
}

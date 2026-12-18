/* SAHAYAK S02 - MQ-5 + MQ-7 (CO)
 *
 * Keep everything from S01. Add MQ-7 physically next to MQ-5.
 *
 * NEW WIRING
 *   MQ-7 VCC  -> 5V supply
 *   MQ-7 GND  -> common GND
 *   MQ-7 AOUT -> [10k] -> IO39 -> [15k] -> GND
 *
 * ============================================================
 * THE MQ-7 HEATER PROBLEM - READ BEFORE FLASHING
 * ============================================================
 * MQ-7 is the only MQ sensor in SAHAYAK that does NOT run constant-on.
 * Its datasheet cycle is:
 *     60 s at 5.0 V  = HIGH / purge phase. Burns off adsorbed gas.
 *                      Readings during this phase are MEANINGLESS.
 *     90 s at 1.4 V  = LOW / sense phase. CO is measured here, and only
 *                      near the END of the 90 s once it has settled.
 *
 * So MQ-7 gives one valid CO number every 150 seconds and is blind for
 * 60 s of every cycle. Telemetry MUST carry an "MQ7 valid" flag so the
 * ground station greys out stale CO instead of showing a purge-phase
 * number as if it were real.
 *
 * Varying the heater needs hardware: a logic-level MOSFET (IRLZ44N)
 * switching the heater's ground, driven by ESP32 PWM. 100% duty = the
 * 5V phase, 28% duty = the 1.4V phase.
 *
 *   MQ-7 heater pin ---> MOSFET drain
 *   MOSFET source   ---> GND
 *   MOSFET gate     ---> IO15 via 220 ohm, plus 10k gate-to-GND
 *
 * IO15 is a boot-strap pin. Safe as an OUTPUT after boot, but the 10k
 * gate pulldown is REQUIRED - it also holds the strap low during boot,
 * which is the state the ESP32 needs.
 *
 * NO MOSFET YET? Set MQ7_DUTY_CYCLE to 0. The sensor runs constant-on,
 * still responds to CO, but as a RELATIVE indicator only. Label it
 * "CO (relative)" on the dashboard. Do not print a ppm number you
 * cannot defend to a judge.
 * ============================================================
 *
 * PASS CRITERIA
 *   1. Both sensors report independently.
 *   2. Gassing MQ-5 does NOT move MQ-7, and vice versa. If it does,
 *      the shared ground is too thin or the 5V supply is sagging.
 *   3. With duty cycle on: phase alternates PURGE(60s)/SENSE(90s) and
 *      CO only reads valid in the last 30s of SENSE.
 *
 * NOTE ON MQ-5: it is being read on the methane (CH4) curve. It is far
 * less methane-selective than an MQ-4 and overlaps heavily with MQ-6.
 * Treat CH4 ppm from this sensor as indicative, not calibrated.
 */

#define MQ7_DUTY_CYCLE  1        // 1 = heater cycling (needs MOSFET)
                                 // 0 = constant-on fallback

// ---------------- pins ----------------
#define MQ5_PIN        36
#define MQ7_PIN        39
#define MQ7_HEATER_PIN 15

// ---------------- shared gas config ----------------
#define VCC_GAS        4.70f     // MEASURE your actual rail
#define DIVIDER_SCALE  1.6667f   // 10k/15k. Use 2.0 for 10k/10k.
#define RL_OHM         1000.0f
#define WARMUP_MS      180000UL
#define CAL_SAMPLES    100

#define MQ5_CLEAN_AIR_RATIO 6.5f
#define MQ5_CURVE_A      177.65f    // CH4 curve for MQ-5
#define MQ5_CURVE_B      -2.560f

#define MQ7_CLEAN_AIR_RATIO 27.0f
#define MQ7_CURVE_A       99.042f   // CO curve
#define MQ7_CURVE_B       -1.518f

// ---------------- MQ-7 heater timing ----------------
#define MQ7_HIGH_MS      60000UL
#define MQ7_LOW_MS       90000UL
#define MQ7_SETTLE_MS    60000UL
#define MQ7_PWM_FREQ     1000
#define MQ7_PWM_RES      8
#define MQ7_PWM_CH       4
#define MQ7_DUTY_HIGH    255
#define MQ7_DUTY_LOW     71

enum Mq7Phase { MQ7_HIGH, MQ7_LOW };
Mq7Phase mq7Phase = MQ7_HIGH;
unsigned long mq7PhaseStart = 0;

float Ro_mq5 = 0, Ro_mq7 = 0;
float mq7LastPpm = 0;
bool  mq7Valid = false;
unsigned long lastPrint = 0;

// ---------------- helpers ----------------
float readSensorMillivolts(uint8_t pin) {
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) sum += analogReadMilliVolts(pin);
  return (sum / 16.0f) * DIVIDER_SCALE;
}

float rsFromMillivolts(float mv) {
  float v = mv / 1000.0f;
  if (v < 0.01f) v = 0.01f;
  if (v > VCC_GAS - 0.01f) v = VCC_GAS - 0.01f;
  return RL_OHM * (VCC_GAS - v) / v;
}

float calibrateRo(uint8_t pin, float cleanAirRatio) {
  float rsSum = 0;
  for (int i = 0; i < CAL_SAMPLES; i++) {
    rsSum += rsFromMillivolts(readSensorMillivolts(pin));
    delay(50);
  }
  return (rsSum / CAL_SAMPLES) / cleanAirRatio;
}

float ppmFromRatio(float ratio, float a, float b) {
  if (ratio <= 0) return 0;
  return a * pow(ratio, b);
}

void heaterWrite(uint8_t duty) {
#if MQ7_DUTY_CYCLE
  #if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(MQ7_HEATER_PIN, duty);
  #else
    ledcWrite(MQ7_PWM_CH, duty);
  #endif
#endif
}

void heaterSetup() {
#if MQ7_DUTY_CYCLE
  #if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(MQ7_HEATER_PIN, MQ7_PWM_FREQ, MQ7_PWM_RES);
  #else
    ledcSetup(MQ7_PWM_CH, MQ7_PWM_FREQ, MQ7_PWM_RES);
    ledcAttachPin(MQ7_HEATER_PIN, MQ7_PWM_CH);
  #endif
  heaterWrite(MQ7_DUTY_HIGH);
  mq7Phase = MQ7_HIGH;
  mq7PhaseStart = millis();
#endif
}

void mq7Task() {
#if MQ7_DUTY_CYCLE
  unsigned long now = millis();
  unsigned long elapsed = now - mq7PhaseStart;
  if (mq7Phase == MQ7_HIGH) {
    mq7Valid = false;
    if (elapsed >= MQ7_HIGH_MS) {
      mq7Phase = MQ7_LOW; mq7PhaseStart = now; heaterWrite(MQ7_DUTY_LOW);
    }
  } else {
    if (elapsed >= MQ7_SETTLE_MS) {
      float rs = rsFromMillivolts(readSensorMillivolts(MQ7_PIN));
      mq7LastPpm = ppmFromRatio(rs / Ro_mq7, MQ7_CURVE_A, MQ7_CURVE_B);
      mq7Valid = true;
    }
    if (elapsed >= MQ7_LOW_MS) {
      mq7Phase = MQ7_HIGH; mq7PhaseStart = now; heaterWrite(MQ7_DUTY_HIGH);
    }
  }
#else
  float rs = rsFromMillivolts(readSensorMillivolts(MQ7_PIN));
  mq7LastPpm = ppmFromRatio(rs / Ro_mq7, MQ7_CURVE_A, MQ7_CURVE_B);
  mq7Valid = true;
#endif
}

void setup() {
  Serial.begin(115200);
  delay(300);
  analogReadResolution(12);
  heaterSetup();

  Serial.println();
  Serial.println("=== SAHAYAK S02 : MQ-5 + MQ-7 ===");
#if MQ7_DUTY_CYCLE
  Serial.println("MQ-7 mode: HEATER DUTY CYCLE (60s purge / 90s sense)");
#else
  Serial.println("MQ-7 mode: CONSTANT-ON FALLBACK - CO is RELATIVE only");
#endif

  Serial.println("Warming up 3 minutes...");
  while (millis() < WARMUP_MS) {
    mq7Task();
    Serial.printf("WARMUP %lus  mq5=%.0fmV  mq7=%.0fmV\n",
                  (WARMUP_MS - millis()) / 1000,
                  readSensorMillivolts(MQ5_PIN),
                  readSensorMillivolts(MQ7_PIN));
    delay(5000);
  }

  Serial.println("Calibrating Ro in clean air...");
  Ro_mq5 = calibrateRo(MQ5_PIN, MQ5_CLEAN_AIR_RATIO);
  Ro_mq7 = calibrateRo(MQ7_PIN, MQ7_CLEAN_AIR_RATIO);
  Serial.printf("Ro_mq5=%.0f  Ro_mq7=%.0f   <-- write both down\n",
                Ro_mq5, Ro_mq7);

#if MQ7_DUTY_CYCLE
  mq7Phase = MQ7_HIGH;
  mq7PhaseStart = millis();
  heaterWrite(MQ7_DUTY_HIGH);
#endif

  Serial.println();
  Serial.println("CH4ppm\tCOppm\tCOvalid\tphase\tphase_t");
}

void loop() {
  mq7Task();

  unsigned long now = millis();
  if (now - lastPrint < 500) return;
  lastPrint = now;

  float rs5  = rsFromMillivolts(readSensorMillivolts(MQ5_PIN));
  float ppm5 = ppmFromRatio(rs5 / Ro_mq5, MQ5_CURVE_A, MQ5_CURVE_B);

  const char* phaseName;
#if MQ7_DUTY_CYCLE
  phaseName = (mq7Phase == MQ7_HIGH) ? "PURGE" : "SENSE";
#else
  phaseName = "CONST";
#endif

  Serial.printf("%.0f\t%.1f\t%s\t%s\t%lus\n",
                ppm5, mq7LastPpm,
                mq7Valid ? "YES" : "no",
                phaseName,
                (now - mq7PhaseStart) / 1000);
}

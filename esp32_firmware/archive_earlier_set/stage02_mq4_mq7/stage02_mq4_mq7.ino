/* =====================================================================
   SAHAYAK — STAGE 02 — MQ-4 (kept) + MQ-7 (CO, heater duty cycled)
   MQ-4 stays exactly as stage 01. Only MQ-7 is new. If MQ-4 misbehaves
   now, the cause is the new sensor loading your 5V rail, not the code.

   ---------------------------------------------------------------------
   WHY MQ-7 IS DIFFERENT FROM EVERY OTHER MQ SENSOR
   ---------------------------------------------------------------------
   The other MQ sensors run their heater constantly. MQ-7 does not. CO
   measurement needs a two-phase cycle:

     HIGH phase : 5.0V heater, 60s  -> burns off adsorbed contaminants.
                                       Readings during this are GARBAGE.
     LOW  phase : 1.4V heater, 90s  -> the actual CO measurement phase.
                                       Read in the LAST ~10s of it.

   Full cycle 150s. So MQ-7 gives you one valid CO number every 2.5 min.
   That is the sensor's physics, not a limitation you can code around.
   Your telemetry MUST carry a validity flag for it (stage 11 does).

   ---------------------------------------------------------------------
   HOW TO MAKE 1.4V FROM 5V
   ---------------------------------------------------------------------
   PWM a low-side N-MOSFET on the heater. The heater is a resistive coil
   (~33 ohm) with seconds of thermal mass, so at 1kHz it sees the AVERAGE
   POWER, not the average voltage. That distinction matters:

     WRONG: duty = 1.4/5      = 28%   -> Vrms 2.65V, 213mW, TOO HOT
     RIGHT: duty = (1.4/5)^2  = 7.8%  -> 59mW, matches 1.4V DC exactly

   Most tutorials online get this wrong and slowly bake the sensor.
   Heater power at 1.4V = 1.4^2/33 = 59mW. Duty 7.8% of 25/33=758mW
   also gives 59mW. That is the check.

   ---------------------------------------------------------------------
   WIRING
   ---------------------------------------------------------------------
   MQ-4: unchanged from stage 01 (AOUT -> 10k/15k -> IO36)

   MQ-7 — you CANNOT just PWM the breakout board's VCC pin, because VCC
   feeds both the heater AND the sensing circuit, and you need the sensing
   circuit alive during the low phase. Two ways round it:

     (a) Use the BARE MQ-7 sensor (6 pins), your own RL on perfboard.
     (b) Use the breakout but CUT the trace between VCC and the H pin,
         then run that H pin to the MOSFET drain. Check your specific
         board first — some break H out on a header already.

     MQ-7 heater H1 -> 5V
     MQ-7 heater H2 -> IRLZ44N DRAIN
     IRLZ44N SOURCE -> GND
     IRLZ44N GATE   -> IO15,  with a 10k resistor GATE->GND
     MQ-7 sense A   -> 5V
     MQ-7 sense B   -> RL (1k) -> GND, and B -> 10k/15k divider -> IO39

   IO15 WARNING: IO15 is a boot-strapping pin and must be LOW at reset.
   The 10k gate pulldown forces it LOW, so this is safe. Leave the
   pulldown off and you get random boot failures. It is not optional.

   IRLZ44N is logic-level (turns on properly from 3.3V). A plain IRF540
   will NOT work here — it needs ~10V on the gate.

   ---------------------------------------------------------------------
   PASS CRITERIA
   ---------------------------------------------------------------------
   - Phase alternates 60s HIGH / 90s LOW forever.
   - co_valid is false during HIGH and during the first 80s of LOW.
   - MQ-4's reading does NOT twitch when the MQ-7 heater switches. If it
     does, your 5V rail is sagging under the ~150mA heater step. Fix the
     supply now, before you have four sensors on it.
   ===================================================================== */

#include <Preferences.h>

// ---------------- pins ----------------
#define PIN_MQ4        36
#define PIN_MQ7        39
#define PIN_MQ7_HEAT   15        // MOSFET gate. 10k pulldown REQUIRED.

// ---------------- electrical ----------------
#define VC             5.0f
#define RL_MQ4         1000.0f   // MEASURE
#define RL_MQ7         1000.0f   // MEASURE
#define DIV_R1         10000.0f
#define DIV_R2         15000.0f
static const float DIV_SCALE = (DIV_R1 + DIV_R2) / DIV_R2;

// ---------------- curves ----------------
#define MQ4_CLEAN_RATIO  4.4f
#define MQ4_A            1012.7f
#define MQ4_B            (-2.786f)
#define MQ7_CLEAN_RATIO  27.5f     // MQ-7 clean-air Rs/Ro
#define MQ7_A            99.042f   // CO curve fit
#define MQ7_B            (-1.518f)

// ---------------- MQ-7 heater cycle ----------------
#define HEAT_HIGH_MS     60000UL   // 5.0V phase
#define HEAT_LOW_MS      90000UL   // 1.4V phase
#define READ_WINDOW_MS   10000UL   // valid only in last 10s of LOW
#define PWM_FREQ         1000
#define PWM_RES          10                    // 0..1023
#define DUTY_HIGH        1023                  // full 5V
#define DUTY_LOW         (int)(0.0784f * 1023) // (1.4/5)^2 -> ~80

// LEDC API differs between ESP32 core 2.x and 3.x
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  #define HEAT_ATTACH()   ledcAttach(PIN_MQ7_HEAT, PWM_FREQ, PWM_RES)
  #define HEAT_WRITE(d)   ledcWrite(PIN_MQ7_HEAT, (d))
#else
  #define HEAT_CH 4
  #define HEAT_ATTACH()   do { ledcSetup(HEAT_CH, PWM_FREQ, PWM_RES); \
                               ledcAttachPin(PIN_MQ7_HEAT, HEAT_CH); } while(0)
  #define HEAT_WRITE(d)   ledcWrite(HEAT_CH, (d))
#endif

Preferences prefs;
float ro_mq4 = NAN, ro_mq7 = NAN;

enum HeatPhase { PH_HIGH, PH_LOW };
HeatPhase phase = PH_HIGH;
uint32_t phaseStart = 0;
float co_ppm = NAN;
bool  co_valid = false;

// ---------------- shared helpers ----------------
float readAoutVolts(int pin) {
  uint32_t acc = 0;
  for (int i = 0; i < 16; i++) acc += analogReadMilliVolts(pin);
  return ((acc / 16.0f) / 1000.0f) * DIV_SCALE;
}
float rsFrom(float vout, float rl) {
  if (vout < 0.02f) return NAN;
  if (vout > VC - 0.02f) return 0.0f;
  return rl * (VC - vout) / vout;
}
float ppmFrom(float rs, float ro, float a, float b) {
  if (isnan(rs) || isnan(ro) || ro <= 0.0f) return NAN;
  return a * powf(rs / ro, b);
}

// ---------------- MQ-7 heater state machine (non-blocking) ----------
void heaterTask() {
  uint32_t el = millis() - phaseStart;

  if (phase == PH_HIGH) {
    if (el >= HEAT_HIGH_MS) {
      phase = PH_LOW; phaseStart = millis();
      HEAT_WRITE(DUTY_LOW);
      Serial.println(F("[MQ7] -> LOW phase (1.4V eq), measuring"));
    }
    return;
  }

  // PH_LOW: sample only in the final window, where the reading is real
  if (el >= HEAT_LOW_MS - READ_WINDOW_MS) {
    float rs = rsFrom(readAoutVolts(PIN_MQ7), RL_MQ7);
    co_ppm   = ppmFrom(rs, ro_mq7, MQ7_A, MQ7_B);
    co_valid = !isnan(co_ppm);
  }
  if (el >= HEAT_LOW_MS) {
    phase = PH_HIGH; phaseStart = millis();
    HEAT_WRITE(DUTY_HIGH);
    co_valid = false;                       // stale the instant we reheat
    Serial.println(F("[MQ7] -> HIGH phase (5V purge), readings invalid"));
  }
}

// ---------------- calibration ----------------
// MQ-7 must be calibrated at the END of a LOW phase. This blocks until
// it reaches one — the only blocking code in the ladder, and it only
// runs when you type 'k'. Never call it from the real firmware.
void calibrateMQ7() {
  Serial.println(F("\n--- MQ-7 CALIBRATION (clean air) ---"));
  Serial.println(F("Waiting for a LOW-phase measurement window..."));
  double sum = 0; int n = 0;
  uint32_t deadline = millis() + 400000UL;   // give it up to 2 full cycles
  while (n < 8 && millis() < deadline) {
    heaterTask();
    uint32_t el = millis() - phaseStart;
    if (phase == PH_LOW && el >= HEAT_LOW_MS - READ_WINDOW_MS) {
      static uint32_t s = 0;
      if (millis() - s >= 1000) {
        s = millis();
        float rs = rsFrom(readAoutVolts(PIN_MQ7), RL_MQ7);
        if (!isnan(rs)) { sum += rs; n++; Serial.print('.'); }
      }
    }
  }
  Serial.println();
  if (n < 5) { Serial.println(F("FAILED. Check MQ-7 wiring / heater.")); return; }
  float rs_air = sum / n;
  ro_mq7 = rs_air / MQ7_CLEAN_RATIO;
  prefs.putFloat("ro_mq7", ro_mq7);
  Serial.printf("MQ-7 Rs(air)=%.1f  Ro=%.1f  [saved]\n", rs_air, ro_mq7);
}

void calibrateMQ4() {
  Serial.println(F("\n--- MQ-4 CALIBRATION (clean air, 60s) ---"));
  double sum = 0; int n = 0; uint32_t t0 = millis(), tick = 0;
  while (millis() - t0 < 60000UL) {
    heaterTask();                            // keep MQ-7 cycling meanwhile
    if (millis() - tick >= 1000) {
      tick = millis();
      float rs = rsFrom(readAoutVolts(PIN_MQ4), RL_MQ4);
      if (!isnan(rs)) { sum += rs; n++; Serial.print('.'); }
    }
  }
  Serial.println();
  if (n < 5) { Serial.println(F("FAILED.")); return; }
  ro_mq4 = (sum / n) / MQ4_CLEAN_RATIO;
  prefs.putFloat("ro_mq4", ro_mq4);
  Serial.printf("MQ-4 Ro=%.1f  [saved]\n", ro_mq4);
}

void setup() {
  Serial.begin(115200);
  delay(300);

  analogSetPinAttenuation(PIN_MQ4, ADC_11db);
  analogSetPinAttenuation(PIN_MQ7, ADC_11db);

  HEAT_ATTACH();
  HEAT_WRITE(DUTY_HIGH);          // always start in the purge phase
  phase = PH_HIGH; phaseStart = millis();

  prefs.begin("sahayak", false);
  ro_mq4 = prefs.getFloat("ro_mq4", NAN);
  ro_mq7 = prefs.getFloat("ro_mq7", NAN);

  Serial.println(F("\n=== SAHAYAK stage 02 : MQ-4 + MQ-7 ==="));
  Serial.printf("MQ-7 low-phase duty = %d/1023 (%.1f%%)\n",
                DUTY_LOW, DUTY_LOW * 100.0f / 1023.0f);
  Serial.printf("Ro mq4=%.1f  mq7=%.1f  (nan = uncalibrated)\n", ro_mq4, ro_mq7);
  Serial.println(F("commands: c = cal MQ-4, k = cal MQ-7\n"));
}

void loop() {
  heaterTask();                    // must run every loop, never starve it

  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'c') calibrateMQ4();
    else if (c == 'k') calibrateMQ7();
  }

  static uint32_t t = 0;
  if (millis() - t < 1000) return;
  t = millis();

  float rs4 = rsFrom(readAoutVolts(PIN_MQ4), RL_MQ4);
  float ch4 = ppmFrom(rs4, ro_mq4, MQ4_A, MQ4_B);

  uint32_t el   = millis() - phaseStart;
  uint32_t dur  = (phase == PH_HIGH) ? HEAT_HIGH_MS : HEAT_LOW_MS;
  uint32_t left = (dur > el) ? (dur - el) / 1000 : 0;

  Serial.printf("CH4=%8.1fppm | MQ7 %s %3lus left | CO=",
                ch4, (phase == PH_HIGH ? "HIGH" : "LOW "), left);
  if (co_valid) Serial.printf("%7.1fppm\n", co_ppm);
  else          Serial.println(F("   ---   (invalid)"));
}

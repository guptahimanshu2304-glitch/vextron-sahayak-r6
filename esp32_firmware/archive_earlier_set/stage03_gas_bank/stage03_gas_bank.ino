/* =====================================================================
   SAHAYAK — STAGE 03 — FULL GAS BANK (MQ-4, MQ-6, MQ-7, MQ-135)
   Adds MQ-6 (LPG) and MQ-135 (broad air quality). Same divider pattern,
   same maths. MQ-7 keeps its duty cycle from stage 02.

   WIRING (each AOUT gets its OWN 10k/15k divider — do not share):
     MQ-6   AOUT -> divider -> IO34
     MQ-135 AOUT -> divider -> IO35
     MQ-4   AOUT -> divider -> IO36     (unchanged)
     MQ-7   sense-> divider -> IO39     (unchanged, heater on IO15)
   All four VCC -> 5V, all GND common with ESP32 GND.

   POWER: each heater is ~150mA at 5V. Four sensors = ~600mA continuous
   on your 5V/2A rail before the servos and sonar take their share.
   Measure the actual draw at this stage. If the rail sags below 4.8V,
   every ppm number in the project is wrong, because Vc appears directly
   in the Rs equation.

   HONEST LABELLING — say this to judges:
     MQ-135 is a BROAD air-quality sensor (NH3, NOx, benzene, smoke).
     It is NOT a CO sensor and NOT a methane sensor. MQ-7 is your CO.
     MQ-4 is your methane. Do not let the dashboard imply otherwise.

   PASS: all four read simultaneously, no interference, rail holds 5V.
   ===================================================================== */

#include <Preferences.h>

#define PIN_MQ6   34
#define PIN_MQ135 35
#define PIN_MQ4   36
#define PIN_MQ7   39
#define PIN_MQ7_HEAT 15

#define VC        5.0f
#define DIV_R1    10000.0f
#define DIV_R2    15000.0f
static const float DIV_SCALE = (DIV_R1 + DIV_R2) / DIV_R2;

// per-sensor: pin, RL (MEASURE EACH), clean-air ratio, curve a, curve b
struct MQ {
  const char* name; int pin; float rl; float cleanRatio;
  float a; float b; const char* key; float ro; float ppm;
};
MQ mq[4] = {
  {"MQ4-CH4",  PIN_MQ4,   1000.0f,  4.4f, 1012.7f, -2.786f, "ro_mq4",  NAN, NAN},
  {"MQ6-LPG",  PIN_MQ6,   1000.0f, 10.0f, 1009.2f, -2.350f, "ro_mq6",  NAN, NAN},
  {"MQ7-CO",   PIN_MQ7,   1000.0f, 27.5f,   99.042f, -1.518f, "ro_mq7",  NAN, NAN},
  {"MQ135-AQ", PIN_MQ135, 1000.0f,  3.6f,  110.47f, -2.862f, "ro_mq135",NAN, NAN}
};
#define IDX_MQ7 2

#define HEAT_HIGH_MS   60000UL
#define HEAT_LOW_MS    90000UL
#define READ_WINDOW_MS 10000UL
#define PWM_FREQ 1000
#define PWM_RES  10
#define DUTY_HIGH 1023
#define DUTY_LOW  ((int)(0.0784f * 1023))

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  #define HEAT_ATTACH() ledcAttach(PIN_MQ7_HEAT, PWM_FREQ, PWM_RES)
  #define HEAT_WRITE(d) ledcWrite(PIN_MQ7_HEAT, (d))
#else
  #define HEAT_CH 4
  #define HEAT_ATTACH() do{ledcSetup(HEAT_CH,PWM_FREQ,PWM_RES); \
                           ledcAttachPin(PIN_MQ7_HEAT,HEAT_CH);}while(0)
  #define HEAT_WRITE(d) ledcWrite(HEAT_CH,(d))
#endif

Preferences prefs;
bool heatHigh = true; uint32_t phaseStart = 0; bool co_valid = false;

float readAout(int pin) {
  uint32_t acc = 0;
  for (int i = 0; i < 16; i++) acc += analogReadMilliVolts(pin);
  return ((acc / 16.0f) / 1000.0f) * DIV_SCALE;
}
float rsFrom(float v, float rl) {
  if (v < 0.02f) return NAN;
  if (v > VC - 0.02f) return 0.0f;
  return rl * (VC - v) / v;
}
float ppmFrom(float rs, float ro, float a, float b) {
  if (isnan(rs) || isnan(ro) || ro <= 0) return NAN;
  return a * powf(rs / ro, b);
}

void heaterTask() {
  uint32_t el = millis() - phaseStart;
  if (heatHigh) {
    if (el >= HEAT_HIGH_MS) { heatHigh = false; phaseStart = millis();
                              HEAT_WRITE(DUTY_LOW); }
  } else {
    if (el >= HEAT_LOW_MS - READ_WINDOW_MS) {
      float rs = rsFrom(readAout(mq[IDX_MQ7].pin), mq[IDX_MQ7].rl);
      mq[IDX_MQ7].ppm = ppmFrom(rs, mq[IDX_MQ7].ro, mq[IDX_MQ7].a, mq[IDX_MQ7].b);
      co_valid = !isnan(mq[IDX_MQ7].ppm);
    }
    if (el >= HEAT_LOW_MS) { heatHigh = true; phaseStart = millis();
                             HEAT_WRITE(DUTY_HIGH); co_valid = false; }
  }
}

// Calibrate every sensor EXCEPT MQ-7 (it needs its low-phase window;
// use stage 02's 'k' command for that one, or run this twice).
void calibrateAll() {
  Serial.println(F("\n--- CLEAN AIR CAL, 60s (MQ-7 excluded) ---"));
  double sum[4] = {0,0,0,0}; int n = 0; uint32_t t0 = millis(), tick = 0;
  while (millis() - t0 < 60000UL) {
    heaterTask();
    if (millis() - tick >= 1000) {
      tick = millis();
      for (int i = 0; i < 4; i++) {
        if (i == IDX_MQ7) continue;
        float rs = rsFrom(readAout(mq[i].pin), mq[i].rl);
        if (!isnan(rs)) sum[i] += rs;
      }
      n++; Serial.print('.');
    }
  }
  Serial.println();
  for (int i = 0; i < 4; i++) {
    if (i == IDX_MQ7 || n == 0) continue;
    mq[i].ro = (sum[i] / n) / mq[i].cleanRatio;
    prefs.putFloat(mq[i].key, mq[i].ro);
    Serial.printf("%-10s Ro=%.1f  [saved]\n", mq[i].name, mq[i].ro);
  }
}

void setup() {
  Serial.begin(115200); delay(300);
  for (int i = 0; i < 4; i++) analogSetPinAttenuation(mq[i].pin, ADC_11db);
  HEAT_ATTACH(); HEAT_WRITE(DUTY_HIGH); phaseStart = millis();
  prefs.begin("sahayak", false);
  for (int i = 0; i < 4; i++) mq[i].ro = prefs.getFloat(mq[i].key, NAN);
  Serial.println(F("\n=== SAHAYAK stage 03 : gas bank ==="));
  Serial.println(F("command: c = calibrate all in clean air\n"));
}

void loop() {
  heaterTask();
  if (Serial.available() && Serial.read() == 'c') calibrateAll();

  static uint32_t t = 0;
  if (millis() - t < 1000) return;
  t = millis();

  for (int i = 0; i < 4; i++) {
    if (i == IDX_MQ7) continue;
    float rs = rsFrom(readAout(mq[i].pin), mq[i].rl);
    mq[i].ppm = ppmFrom(rs, mq[i].ro, mq[i].a, mq[i].b);
  }
  Serial.printf("CH4=%7.0f  LPG=%7.0f  AQ=%7.0f  CO=",
                mq[0].ppm, mq[1].ppm, mq[3].ppm);
  if (co_valid) Serial.printf("%6.0f\n", mq[IDX_MQ7].ppm);
  else Serial.printf("  ---  (%s)\n", heatHigh ? "purging" : "settling");
}

/* =====================================================================
   SAHAYAK — STAGE 01 — MQ-4 (METHANE / CH4)
   First sensor. One sensor, one pin, nothing else running.

   ---------------------------------------------------------------------
   WIRING
   ---------------------------------------------------------------------
     MQ-4 VCC  -> 5V rail   (the heater needs 5V, 3.3V will not work)
     MQ-4 GND  -> common GND  (MUST share ground with the ESP32)
     MQ-4 DOUT -> leave unconnected. It is a comparator against a trimpot,
                  useless for anything quantitative. Ignore it.
     MQ-4 AOUT -> divider -> IO36

     divider:   AOUT ---[ 10k ]---+---[ 15k ]--- GND
                                  |
                                  +--> IO36 (ESP32, input only, ADC1_CH0)

     Why 10k/15k: AOUT swings 0-5V. 5.0 * 15/25 = 3.00V at the tap.
     Your old note said 10k/20k, which gives 3.33V — over the 3.3V rail.
     Do not use 20k.

   ---------------------------------------------------------------------
   BEFORE YOU TRUST A NUMBER
   ---------------------------------------------------------------------
   1. BURN-IN: 24-48h powered at 5V. Non-negotiable. Start it tonight.
   2. MEASURE RL: ohmmeter across the AOUT->GND pads with the sensor
      element unplugged/desoldered. Usually 1k. Put it in RL_OHMS below.
      This is the biggest single error source in the gas chain.
   3. CALIBRATE: type 'c' in serial monitor while in CLEAN AIR.

   ---------------------------------------------------------------------
   PASS CRITERIA
   ---------------------------------------------------------------------
   Reading stable within a few % over 60s. Hold an UNLIT lighter 20cm away
   and press the gas: ppm jumps, then decays back within a minute. If it
   never comes back down, burn-in is not finished.
   ===================================================================== */

#include <Preferences.h>

// ---------------- config ----------------
#define PIN_MQ4        36        // ADC1_CH0, input-only pin
#define VC             5.0f      // sensor supply voltage
#define RL_OHMS        1000.0f   // <-- MEASURE YOURS AND CHANGE THIS
#define DIV_R1         10000.0f  // series resistor (AOUT side)
#define DIV_R2         15000.0f  // shunt resistor (GND side)

// MQ-4 datasheet: Rs/Ro in clean air is about 4.4
#define MQ4_CLEAN_AIR_RATIO   4.4f
// log-log fit of the CH4 curve: ppm = a * (Rs/Ro)^b
#define MQ4_CURVE_A    1012.7f
#define MQ4_CURVE_B    (-2.786f)

#define WARMUP_MS      (60UL * 1000UL)   // settle time after power-on
#define CAL_SECONDS    60

// ----------------------------------------
static const float DIV_SCALE = (DIV_R1 + DIV_R2) / DIV_R2;  // 1.6667
Preferences prefs;
float ro_mq4 = NAN;            // calibrated clean-air resistance
uint32_t bootMs = 0;

// Read AOUT in volts, referred back to the 0-5V side of the divider.
// analogReadMilliVolts() applies the factory eFuse calibration, which is
// far better than raw counts — the ESP32 ADC is badly nonlinear raw.
float readAoutVolts(int pin) {
  uint32_t acc = 0;
  for (int i = 0; i < 16; i++) acc += analogReadMilliVolts(pin);
  float v_tap = (acc / 16.0f) / 1000.0f;
  return v_tap * DIV_SCALE;
}

// Rs = RL * (Vc - Vout) / Vout
float rsFrom(float vout) {
  if (vout < 0.02f) return NAN;          // open circuit / not connected
  if (vout > VC - 0.02f) return 0.0f;    // saturated
  return RL_OHMS * (VC - vout) / vout;
}

float ppmFrom(float rs, float ro, float a, float b) {
  if (isnan(rs) || isnan(ro) || ro <= 0.0f) return NAN;
  return a * powf(rs / ro, b);
}

void calibrate() {
  Serial.println(F("\n--- CALIBRATION ---"));
  Serial.println(F("Sensor must be in CLEAN AIR. Not near solder fumes,"));
  Serial.println(F("not near a stove, ideally outdoors or by a window."));
  Serial.printf("Averaging for %d seconds...\n", CAL_SECONDS);

  double sum = 0; int n = 0;
  uint32_t t0 = millis(), tick = 0;
  while (millis() - t0 < (uint32_t)CAL_SECONDS * 1000UL) {
    if (millis() - tick >= 1000) {
      tick = millis();
      float rs = rsFrom(readAoutVolts(PIN_MQ4));
      if (!isnan(rs)) { sum += rs; n++; }
      Serial.print('.');
    }
  }
  Serial.println();

  if (n < 5) { Serial.println(F("FAILED: no valid samples. Check wiring.")); return; }

  float rs_air = sum / n;
  ro_mq4 = rs_air / MQ4_CLEAN_AIR_RATIO;

  prefs.putFloat("ro_mq4", ro_mq4);
  Serial.printf("Rs(clean air) = %.1f ohm\n", rs_air);
  Serial.printf("Ro            = %.1f ohm   [saved to NVS]\n", ro_mq4);
  Serial.println(F("Recalibrate on demo morning. Ro drifts with the weather.\n"));
}

void setup() {
  Serial.begin(115200);
  delay(300);
  bootMs = millis();

  analogSetPinAttenuation(PIN_MQ4, ADC_11db);   // full ~0-3.1V input range

  prefs.begin("sahayak", false);
  ro_mq4 = prefs.getFloat("ro_mq4", NAN);

  Serial.println(F("\n=== SAHAYAK stage 01 : MQ-4 ==="));
  Serial.printf("RL       = %.0f ohm  (measured? change RL_OHMS if not)\n", RL_OHMS);
  Serial.printf("divider  = %.0f/%.0f  scale x%.4f\n", DIV_R1, DIV_R2, DIV_SCALE);
  if (isnan(ro_mq4)) Serial.println(F("Ro       = NOT CALIBRATED  -> type 'c'"));
  else               Serial.printf("Ro       = %.1f ohm (from NVS)\n", ro_mq4);
  Serial.println(F("commands: c = calibrate in clean air, r = clear Ro\n"));
}

void loop() {
  // serial commands
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'c') calibrate();
    else if (c == 'r') { prefs.remove("ro_mq4"); ro_mq4 = NAN;
                         Serial.println(F("Ro cleared.")); }
  }

  static uint32_t t = 0;
  if (millis() - t < 1000) return;
  t = millis();

  bool warm = (millis() - bootMs) > WARMUP_MS;
  float v   = readAoutVolts(PIN_MQ4);
  float rs  = rsFrom(v);

  Serial.printf("Vaout=%.3fV  Rs=%8.1f", v, rs);
  if (!isnan(ro_mq4)) {
    float ratio = rs / ro_mq4;
    Serial.printf("  Rs/Ro=%6.2f  CH4=%8.1f ppm", ratio,
                  ppmFrom(rs, ro_mq4, MQ4_CURVE_A, MQ4_CURVE_B));
  } else {
    Serial.print(F("  [uncalibrated]"));
  }
  if (!warm) Serial.print(F("  <WARMING UP>"));
  Serial.println();
}

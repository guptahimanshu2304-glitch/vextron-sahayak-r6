/* SAHAYAK S03 - ALL FOUR GAS SENSORS
 *
 * Keep S02 wiring. Add:
 *   MQ-6   AOUT -> [10k] -> IO34 -> [15k] -> GND   (LPG / propane / butane)
 *   MQ-135 AOUT -> [10k] -> IO35 -> [15k] -> GND   (broad air quality)
 *
 * Four dividers, eight resistors. All four MQ modules on the SAME 5V
 * supply and the SAME ground. Total heater draw ~600 mA - still do not
 * run this off the ESP32's 5V pin over USB.
 *
 * WHAT MQ-135 IS NOT
 *   MQ-135 responds to NH3, NOx, benzene, alcohol and smoke together.
 *   It is an air-quality INDEX, not a calibrated reading of any one gas.
 *   It is not a CO sensor (that's MQ-7) and not a methane sensor
 *   (that's MQ-5). Do not let the dashboard label it "CO2 ppm" - that
 *   is the single most common mistake with this part and a judge who
 *   knows sensors will catch it.
 *
 * PASS CRITERIA
 *   1. Four independent readings.
 *   2. Gas one sensor at a time with a lighter. MQ-5 and MQ-6 should
 *      both react to butane (expected - their sensitivity curves
 *      overlap). MQ-7 should barely move.
 *   3. Breathe alcohol / hold a marker near MQ-135. It should spike
 *      while the others stay flat.
 *   4. Unplug one sensor's AOUT. That channel reads ~0 mV and the
 *      other three are UNCHANGED. If they all move, your ground is bad.
 */

#define MQ7_DUTY_CYCLE  1
#define MQ7_HEATER_PIN  15

#define DIVIDER_SCALE  1.6667f
#define VCC_GAS        5.0f
#define RL_OHM         1000.0f
#define WARMUP_MS      180000UL
#define CAL_SAMPLES    100

// Index order used everywhere from here on, including the LoRa packet.
// Do not reorder these without updating the ground station.
enum GasIdx { G_MQ5 = 0, G_MQ6, G_MQ7, G_MQ135, GAS_COUNT };

struct GasSensor {
  const char* name;
  uint8_t     pin;
  float       cleanAirRatio;
  float       curveA;
  float       curveB;
  const char* unit;
  float       Ro;
  float       ppm;
  bool        valid;
};

GasSensor gas[GAS_COUNT] = {
  // name     pin  cleanRatio  A         B        unit
  { "MQ5",    36,  6.5f,      177.65f, -2.560f, "CH4ppm",  0, 0, false },
  { "MQ6",    34, 10.0f,     1009.2f,  -2.350f, "LPGppm",  0, 0, false },
  { "MQ7",    39, 27.0f,       99.042f,-1.518f, "COppm",   0, 0, false },
  { "MQ135",  35,  3.6f,      110.47f, -2.862f, "AQindex", 0, 0, false },
};

// ---- MQ-7 heater cycle (same as S02) ----
#define MQ7_HIGH_MS   60000UL
#define MQ7_LOW_MS    90000UL
#define MQ7_SETTLE_MS 60000UL
#define MQ7_PWM_FREQ  1000
#define MQ7_PWM_RES   8
#define MQ7_PWM_CH    4
#define MQ7_DUTY_HIGH 255
#define MQ7_DUTY_LOW  71

enum Mq7Phase { MQ7_HIGH, MQ7_LOW };
Mq7Phase mq7Phase = MQ7_HIGH;
unsigned long mq7PhaseStart = 0;
unsigned long lastPrint = 0, lastSample = 0;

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

void mq7Task() {
#if MQ7_DUTY_CYCLE
  unsigned long now = millis();
  unsigned long el = now - mq7PhaseStart;
  if (mq7Phase == MQ7_HIGH) {
    gas[G_MQ7].valid = false;
    if (el >= MQ7_HIGH_MS) { mq7Phase = MQ7_LOW;  mq7PhaseStart = now; heaterWrite(MQ7_DUTY_LOW); }
  } else {
    if (el >= MQ7_SETTLE_MS) {
      float rs = rsFromMillivolts(readSensorMillivolts(gas[G_MQ7].pin));
      gas[G_MQ7].ppm = ppmFromRatio(rs / gas[G_MQ7].Ro,
                                    gas[G_MQ7].curveA, gas[G_MQ7].curveB);
      gas[G_MQ7].valid = true;
    }
    if (el >= MQ7_LOW_MS) { mq7Phase = MQ7_HIGH; mq7PhaseStart = now; heaterWrite(MQ7_DUTY_HIGH); }
  }
#else
  float rs = rsFromMillivolts(readSensorMillivolts(gas[G_MQ7].pin));
  gas[G_MQ7].ppm = ppmFromRatio(rs / gas[G_MQ7].Ro,
                                gas[G_MQ7].curveA, gas[G_MQ7].curveB);
  gas[G_MQ7].valid = true;
#endif
}

// Read the three always-on sensors. MQ-7 is handled by mq7Task().
void sampleContinuousGas() {
  for (int i = 0; i < GAS_COUNT; i++) {
    if (i == G_MQ7) continue;
    float rs = rsFromMillivolts(readSensorMillivolts(gas[i].pin));
    gas[i].ppm = ppmFromRatio(rs / gas[i].Ro, gas[i].curveA, gas[i].curveB);
    gas[i].valid = true;
  }
}

void setup() {
  Serial.begin(115200);
  delay(300);
  analogReadResolution(12);

#if MQ7_DUTY_CYCLE
  #if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(MQ7_HEATER_PIN, MQ7_PWM_FREQ, MQ7_PWM_RES);
  #else
    ledcSetup(MQ7_PWM_CH, MQ7_PWM_FREQ, MQ7_PWM_RES);
    ledcAttachPin(MQ7_HEATER_PIN, MQ7_PWM_CH);
  #endif
  heaterWrite(MQ7_DUTY_HIGH);
  mq7PhaseStart = millis();
#endif

  Serial.println();
  Serial.println("=== SAHAYAK S03 : four gas sensors ===");
  Serial.println("Warming up 3 minutes...");
  while (millis() < WARMUP_MS) {
    mq7Task();
    Serial.printf("WARMUP %lus  ", (WARMUP_MS - millis()) / 1000);
    for (int i = 0; i < GAS_COUNT; i++)
      Serial.printf("%s=%.0fmV ", gas[i].name, readSensorMillivolts(gas[i].pin));
    Serial.println();
    delay(5000);
  }

  Serial.println("Calibrating Ro for all four in clean air...");
  for (int i = 0; i < GAS_COUNT; i++) {
    float rsSum = 0;
    for (int n = 0; n < CAL_SAMPLES; n++) {
      rsSum += rsFromMillivolts(readSensorMillivolts(gas[i].pin));
      delay(20);
    }
    gas[i].Ro = (rsSum / CAL_SAMPLES) / gas[i].cleanAirRatio;
    Serial.printf("  Ro_%s = %.0f ohm\n", gas[i].name, gas[i].Ro);
  }
  Serial.println("Record all four Ro values. They go into config.h in S09.");

#if MQ7_DUTY_CYCLE
  mq7Phase = MQ7_HIGH; mq7PhaseStart = millis(); heaterWrite(MQ7_DUTY_HIGH);
#endif

  Serial.println();
  Serial.println("CH4\tLPG\tCO\tAQ\tCOvalid");
}

void loop() {
  unsigned long now = millis();

  mq7Task();

  if (now - lastSample >= 200) { lastSample = now; sampleContinuousGas(); }

  if (now - lastPrint >= 500) {
    lastPrint = now;
    Serial.printf("%.0f\t%.0f\t%.1f\t%.0f\t%s\n",
                  gas[G_MQ5].ppm, gas[G_MQ6].ppm,
                  gas[G_MQ7].ppm, gas[G_MQ135].ppm,
                  gas[G_MQ7].valid ? "YES" : "no");
  }
}

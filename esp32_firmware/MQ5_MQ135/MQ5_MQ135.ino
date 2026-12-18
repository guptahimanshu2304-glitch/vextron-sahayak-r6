/* =====================================================================
   SAHAYAK - MQ-5 + MQ-135
   Second gas sensor added. MQ-5 keeps its proven settings.
   ---------------------------------------------------------------------

   NEW WIRING - keep the MQ-5 exactly as it is, add MQ-135

     MQ-135 VCC  -> 5V rail   (same XL4016 rail as MQ-5)
     MQ-135 GND  -> GND rail
     MQ-135 AOUT -> row C
     10k: row C -> row D
     10k: row D -> GND rail
     row D       -> ESP32 G35   (= IO35)
     MQ-135 DOUT -> leave unconnected

   Same divider shape as the MQ-5, built a second time. Two more 10k.

   ---------------------------------------------------------------------
   POWER: two heaters is about 300 mA. The XL4016 handles that easily at
   5A, BUT your board has a CC trimpot. Meter the output WHILE BOTH
   SENSORS RUN. If it sags below 5V the current limit is clamping - turn
   the CC pot clockwise until it recovers. That is exactly the symptom
   that would otherwise look like "the new sensor broke everything".

   ---------------------------------------------------------------------
   WHAT MQ-135 IS NOT
   It responds to ammonia, nitrogen oxides, benzene, alcohol and smoke
   all together. It is an air-quality INDEX, not a calibrated reading of
   any single gas. It is NOT a CO sensor (that is MQ-7) and NOT a
   methane sensor (that is MQ-4/MQ-5).

   Do not label it "CO2 ppm" on the dashboard. That is the single most
   common mistake with this part, and a judge who knows sensors will
   catch it immediately. Call it "air quality index" and you can defend
   it.

   ---------------------------------------------------------------------
   RL_OHM: your MQ-5 board turned out to be 10k, not the 1k most guides
   assume. Your MQ-135 is probably the same board design, but MEASURE IT
   rather than assuming: module unpowered, meter between AOUT and GND.
   If it reads something other than 10k, change RL_MQ135 below.

   ---------------------------------------------------------------------
   CALIBRATION ORDER - this is what went wrong repeatedly before
     1. Wait for the full 3 min warm-up to finish
     2. Wait for the readings to STOP CHANGING
     3. Calibrate in CLEAN AIR with 'c'
     4. ONLY THEN test with gas
   Calibrating a gassed or still-drifting sensor produces a nonsense Ro.

   ---------------------------------------------------------------------
   SERIAL: 115200 baud, line ending "New Line"
     c calibrate BOTH sensors     5 calibrate MQ-5 only
     1 calibrate MQ-135 only      b reset baselines
     r raw diagnostic             p plotter    h help
   ===================================================================== */

// ============ SUPPLY - YOUR MEASURED VALUES ============
#define VCC_GAS        5.08f     // metered at the XL4016 output
#define DIVIDER_SCALE  2.000f    // 10k / 10k on both sensors
// =======================================================

#define MQ5_PIN     36           // silkscreen "SP"
#define MQ135_PIN   35           // silkscreen "G35"

#define RL_MQ5      10000.0f     // measured on your board
#define RL_MQ135    10000.0f     // MEASURE YOURS. Probably also 10k.

// MQ-5 on the methane curve
#define MQ5_CLEAN_RATIO   6.5f
#define MQ5_A           177.65f
#define MQ5_B            -2.560f
#define MQ5_RO_REF      9730.0f  // your known-good calibration

// MQ-135 broad air quality
#define MQ135_CLEAN_RATIO 3.6f
#define MQ135_A         110.47f
#define MQ135_B          -2.862f
#define MQ135_RO_REF        0.0f // unknown until you calibrate it

#define WARMUP_MS   180000UL
#define SAMPLE_MS      100
#define PRINT_MS       500

struct Gas {
  const char* name;
  uint8_t     pin;
  float       rl;
  float       cleanRatio;
  float       curveA, curveB;
  float       roRef;
  const char* unit;
  float       Ro;
  float       mvFiltered;
  float       baseline;
  bool        calibrated;
};

Gas gas[2] = {
  { "MQ5",   MQ5_PIN,   RL_MQ5,   MQ5_CLEAN_RATIO,   MQ5_A,   MQ5_B,
    MQ5_RO_REF,   "CH4",  0, 0, 0, false },
  { "MQ135", MQ135_PIN, RL_MQ135, MQ135_CLEAN_RATIO, MQ135_A, MQ135_B,
    MQ135_RO_REF, "AQ",   0, 0, 0, false },
};

bool plotterMode = false;
unsigned long tSample = 0, tPrint = 0;

float readMv(uint8_t pin) {
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) sum += analogReadMilliVolts(pin);
  return (sum / 16.0f) * DIVIDER_SCALE;
}

float rsFrom(float mv, float rl) {
  float v = mv / 1000.0f;
  if (v < 0.01f) v = 0.01f;
  if (v > VCC_GAS - 0.01f) v = VCC_GAS - 0.01f;
  return rl * (VCC_GAS - v) / v;
}

float ppmOf(int i) {
  if (!gas[i].calibrated || gas[i].Ro <= 0) return -1;
  float ratio = rsFrom(gas[i].mvFiltered, gas[i].rl) / gas[i].Ro;
  if (ratio <= 0) return 0;
  return gas[i].curveA * pow(ratio, gas[i].curveB);
}

void calibrateOne(int i) {
  if (millis() < WARMUP_MS) {
    Serial.println();
    Serial.println("!! Warm-up not finished. Ro measured now will be wrong.");
    Serial.println("!! Wait for WARMUP to clear, then calibrate again.");
  }

  Serial.printf("\nCalibrating %s in clean air", gas[i].name);
  float rsSum = 0;
  const int N = 100;
  for (int n = 0; n < N; n++) {
    rsSum += rsFrom(readMv(gas[i].pin), gas[i].rl);
    if (n % 20 == 0) Serial.print('.');
    delay(30);
  }
  gas[i].Ro = (rsSum / N) / gas[i].cleanRatio;
  gas[i].calibrated = true;
  gas[i].baseline = gas[i].mvFiltered;

  Serial.printf(" done\n%s Ro = %.0f ohm\n", gas[i].name, gas[i].Ro);

  if (gas[i].roRef > 0) {
    Serial.printf("  reference from your last good run: %.0f ohm\n", gas[i].roRef);
    float r = gas[i].Ro / gas[i].roRef;
    if (r > 0.5f && r < 2.0f)
      Serial.println("  -> in the expected range, this looks good");
    else if (gas[i].Ro < 1000)
      Serial.println("  -> FAR TOO LOW. Sensor was gassed or unsettled. Redo.");
    else
      Serial.println("  -> well off reference, check the reading was stable");
  } else {
    Serial.println("  no reference yet - WRITE THIS NUMBER DOWN, it becomes");
    Serial.println("  your baseline for comparing future calibrations");
    if (gas[i].Ro < 1000)
      Serial.println("  -> under 1000 ohm is suspicious. Was it settled?");
  }
  Serial.println();
}

void rawDump() {
  Serial.println();
  Serial.println("--- RAW DIAGNOSTIC ---");
  for (int i = 0; i < 2; i++) {
    uint32_t mvPin = analogReadMilliVolts(gas[i].pin);
    float aout = mvPin * DIVIDER_SCALE;
    Serial.printf("%s  (IO%d)\n", gas[i].name, gas[i].pin);
    Serial.printf("   mV at pin  : %lu\n", (unsigned long)mvPin);
    Serial.printf("   mV at AOUT : %.0f\n", aout);
    Serial.printf("   RL         : %.0f ohm\n", gas[i].rl);
    Serial.printf("   Rs         : %.0f ohm\n", rsFrom(aout, gas[i].rl));
    if (mvPin < 30)
      Serial.println("   * near zero - AOUT loose or divider flipped");
    else if (mvPin > 3150)
      Serial.println("   * AT THE CEILING - UNPLUG, wire is on the wrong row");
    else
      Serial.println("   * in range, wiring looks correct");
  }
  Serial.printf("VCC_GAS %.2fV   divider x%.3f\n", VCC_GAS, DIVIDER_SCALE);
  Serial.println("----------------------");
  Serial.println();
}

void printHelp() {
  Serial.println();
  Serial.println("  c calibrate both   5 MQ-5 only   1 MQ-135 only");
  Serial.println("  b reset baselines  r raw dump    p plotter   h help");
  Serial.println();
}

void printHeader() {
  Serial.println();
  Serial.println("t(s) | MQ5  mV    Rs/Ro   CH4 | MQ135  mV    Rs/Ro    AQ");
}

void setup() {
  Serial.begin(115200);
  delay(300);
  analogReadResolution(12);

  Serial.println();
  Serial.println("=========================================");
  Serial.println("  SAHAYAK : MQ-5 + MQ-135");
  Serial.println("=========================================");
  Serial.printf("VCC %.2fV   divider x%.3f\n", VCC_GAS, DIVIDER_SCALE);
  for (int i = 0; i < 2; i++)
    Serial.printf("  %-6s IO%d  RL=%.0f ohm\n",
                  gas[i].name, gas[i].pin, gas[i].rl);
  Serial.println();
  Serial.println("Two heaters now - about 300mA. Meter the XL4016 output");
  Serial.println("while BOTH run. If it sags, turn the CC trimpot up.");
  Serial.println();
  Serial.println("Calibrate in CLEAN AIR and only after the readings have");
  Serial.println("stopped changing. Gas testing comes after, never before.");
  printHelp();
  printHeader();

  for (int i = 0; i < 2; i++) {
    gas[i].mvFiltered = readMv(gas[i].pin);
    gas[i].baseline   = gas[i].mvFiltered;
  }
}

void loop() {
  unsigned long now = millis();

  if (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'c': case 'C':
        calibrateOne(0); calibrateOne(1); printHeader(); break;
      case '5': calibrateOne(0); printHeader(); break;
      case '1': calibrateOne(1); printHeader(); break;
      case 'r': case 'R': rawDump();   printHeader(); break;
      case 'h': case 'H': printHelp(); printHeader(); break;
      case 'b': case 'B':
        for (int i = 0; i < 2; i++) gas[i].baseline = gas[i].mvFiltered;
        Serial.println("\nbaselines reset\n");
        printHeader();
        break;
      case 'p': case 'P':
        plotterMode = !plotterMode;
        Serial.println();
        Serial.println(plotterMode ? "PLOTTER ON" : "PLOTTER OFF");
        if (!plotterMode) printHeader();
        break;
    }
  }

  if (now - tSample >= SAMPLE_MS) {
    tSample = now;
    for (int i = 0; i < 2; i++) {
      float mv = readMv(gas[i].pin);
      gas[i].mvFiltered = gas[i].mvFiltered * 0.7f + mv * 0.3f;
    }
  }

  if (now - tPrint < PRINT_MS) return;
  tPrint = now;

  if (plotterMode) {
    Serial.printf("MQ5:%.0f\tMQ135:%.0f\n",
                  gas[0].mvFiltered, gas[1].mvFiltered);
    return;
  }

  Serial.printf("%4lu | ", now / 1000);
  for (int i = 0; i < 2; i++) {
    float rs    = rsFrom(gas[i].mvFiltered, gas[i].rl);
    float ratio = gas[i].calibrated ? rs / gas[i].Ro : 0;
    float ppm   = ppmOf(i);
    Serial.printf("%5.0f  ", gas[i].mvFiltered);
    if (gas[i].calibrated) Serial.printf("%6.2f %6.0f", ratio, ppm);
    else                   Serial.print("   ---    ---");
    if (i == 0) Serial.print(" | ");
  }

  if (now < WARMUP_MS) Serial.printf("  WARMUP %lus", (WARMUP_MS - now) / 1000);
  else if (!gas[0].calibrated || !gas[1].calibrated) Serial.print("  press c");
  Serial.println();
}

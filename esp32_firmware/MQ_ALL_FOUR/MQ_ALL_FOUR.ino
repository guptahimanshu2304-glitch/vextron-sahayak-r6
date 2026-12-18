/* =====================================================================
   SAHAYAK - ALL FOUR MQ GAS SENSORS
   MQ-5 + MQ-6 + MQ-7 + MQ-135 on the XL4016 supply.
   ---------------------------------------------------------------------

   WIRING - four identical dividers, eight 10k resistors

     MQ-5   AOUT -> [10k] -> SP  -> [10k] -> GND     (IO36)
     MQ-6   AOUT -> [10k] -> G34 -> [10k] -> GND     (IO34)
     MQ-7   AOUT -> [10k] -> SN  -> [10k] -> GND     (IO39)
     MQ-135 AOUT -> [10k] -> G35 -> [10k] -> GND     (IO35)

     All four VCC -> 5V rail (XL4016)
     All four GND -> GND rail
     All four DOUT -> leave unconnected

   All four pins are ADC1, which is the only ADC usable while WiFi runs.
   Do not move any of them to ADC2 pins later.

   ---------------------------------------------------------------------
   POWER - THE THING THAT WILL BITE
   Four heaters is about 600 mA. The XL4016 does 5A so the converter is
   fine, BUT your board has a CC trimpot and boards ship with it near
   minimum.

   SET CC BEFORE CONNECTING ALL FOUR:
     1. Connect the sensors, let them run
     2. Meter the XL4016 output WHILE THEY RUN
     3. Holds at ~5.0V -> good
        Sags below 5V  -> CC is clamping, turn it clockwise until the
                          voltage comes back
     4. Aim for a CC setting around 2A

   A sagging rail makes all four sensors read low at once and looks
   exactly like four broken sensors. It is one trimpot.

   ---------------------------------------------------------------------
   MEASURE RL ON EACH MODULE BEFORE TRUSTING THE NUMBERS
   Your MQ-5 turned out to be 10k, not the 1k most guides assume. That
   one wrong constant cost an entire evening. The others are probably
   the same board design, but measure each: module unpowered, meter
   between AOUT and GND. Correct the RL_ values below if they differ.

   ---------------------------------------------------------------------
   MQ-7 IS DIFFERENT FROM THE OTHER THREE
   Its datasheet wants a heater cycle - 60s at 5.0V to purge, then 90s
   at 1.4V to sense, reading only near the end of the low phase. That
   needs a MOSFET on the heater line, which you do not have wired.

   So MQ7_DUTY_CYCLE is 0 below: the sensor runs constant-on. It still
   responds to CO, but as a RELATIVE indicator, not calibrated ppm.
   Label it "CO (relative)" on the dashboard. That is an honest,
   defensible position for the demo - do not print a ppm number you
   cannot stand behind if a judge asks.

   ---------------------------------------------------------------------
   WHAT EACH SENSOR ACTUALLY MEASURES
     MQ-5    LPG and natural gas. Read here on the methane curve.
     MQ-6    LPG, propane, butane. OVERLAPS MQ-5 heavily.
     MQ-7    Carbon monoxide.
     MQ-135  Ammonia, NOx, benzene, alcohol, smoke - all together.
             It is an air quality INDEX, not CO2. Never label it "CO2
             ppm" - that is the classic mistake with this part.

   MQ-5 and MQ-6 overlapping is actually useful: both rising together
   points to LPG, MQ-5 rising faster than MQ-6 points to methane. That
   differential is a good thing to explain to judges.

   ---------------------------------------------------------------------
   CALIBRATION ORDER - this is what went wrong repeatedly before
     1. Let the full 3 minute warm-up finish
     2. Wait for readings to STOP CHANGING
     3. Calibrate in CLEAN AIR
     4. ONLY THEN test with gas
   Calibrating a gassed or drifting sensor gives a nonsense Ro.

   ---------------------------------------------------------------------
   SERIAL: 115200 baud, line ending "New Line"
     c calibrate all four      1 2 3 4 calibrate one (5/6/7/135)
     b reset baselines         r raw diagnostic
     w show Ro table           p plotter     h help
   ===================================================================== */

// ============ SUPPLY - YOUR MEASURED VALUES ============
#define VCC_GAS        5.08f     // metered at the XL4016 output
#define DIVIDER_SCALE  2.000f    // 10k / 10k on all four
// =======================================================

#define MQ7_DUTY_CYCLE 0         // 0 = constant on (no MOSFET fitted)
                                 // 1 = proper 60s/90s cycle, needs a
                                 //     MOSFET on the MQ-7 heater line

#define WARMUP_MS   180000UL
#define SAMPLE_MS      100
#define PRINT_MS       500
#define GAS_COUNT        4

struct Gas {
  const char* name;
  uint8_t     pin;
  const char* silk;
  float       rl;          // MEASURE THIS on each module
  float       cleanRatio;
  float       curveA, curveB;
  float       roRef;       // known-good value, 0 if not measured yet
  const char* unit;
  float       Ro;
  float       mvFiltered;
  float       baseline;
  bool        calibrated;
};

Gas gas[GAS_COUNT] = {
  // name    pin  silk   RL      cleanRatio  curveA   curveB   roRef   unit
  { "MQ5",   36, "SP",  10000.0f,  6.5f,   177.65f, -2.560f, 9730.0f, "CH4" },
  { "MQ6",   34, "G34", 10000.0f, 10.0f,  1009.20f, -2.350f,    0.0f, "LPG" },
  { "MQ7",   39, "SN",  10000.0f, 27.0f,    99.042f,-1.518f,    0.0f, "CO"  },
  { "MQ135", 35, "G35", 10000.0f,  3.6f,   110.47f, -2.862f,    0.0f, "AQ"  },
};

bool plotterMode = false;
unsigned long tSample = 0, tPrint = 0;

// ---------------- reading ----------------
// analogReadMilliVolts applies the chip's factory ADC calibration.
// Far more accurate than scaling analogRead by hand.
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

// ---------------- calibration ----------------
void calibrateOne(int i) {
  if (millis() < WARMUP_MS) {
    Serial.println();
    Serial.println("!! Warm-up not finished - Ro measured now will be wrong.");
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

  Serial.printf(" done\n  %s Ro = %.0f ohm\n", gas[i].name, gas[i].Ro);

  if (gas[i].roRef > 0) {
    Serial.printf("  reference: %.0f ohm  ", gas[i].roRef);
    float r = gas[i].Ro / gas[i].roRef;
    if (r > 0.5f && r < 2.0f)      Serial.println("-> in range, looks good");
    else if (gas[i].Ro < 1000)     Serial.println("-> TOO LOW, sensor was gassed");
    else                           Serial.println("-> off reference, was it stable?");
  } else {
    Serial.println("  no reference yet - WRITE THIS DOWN as your baseline");
    if (gas[i].Ro < 1000)
      Serial.println("  -> under 1000 ohm is suspicious, was it settled?");
  }
}

void calibrateAll() {
  for (int i = 0; i < GAS_COUNT; i++) calibrateOne(i);
  Serial.println();
  Serial.println("All four calibrated. Record the Ro values - press w to");
  Serial.println("see them again.");
  Serial.println();
}

void showRoTable() {
  Serial.println();
  Serial.println("--- Ro TABLE ---");
  Serial.println("sensor   pin   silk   RL      Ro        reference");
  for (int i = 0; i < GAS_COUNT; i++) {
    Serial.printf("%-7s  IO%-3d %-5s %-7.0f ", gas[i].name, gas[i].pin,
                  gas[i].silk, gas[i].rl);
    if (gas[i].calibrated) Serial.printf("%-9.0f ", gas[i].Ro);
    else                   Serial.print("---       ");
    if (gas[i].roRef > 0) Serial.printf("%.0f", gas[i].roRef);
    else                  Serial.print("none yet");
    Serial.println();
  }
  Serial.println("These go into config.h at the integration stage.");
  Serial.println("----------------");
  Serial.println();
}

void rawDump() {
  Serial.println();
  Serial.println("--- RAW DIAGNOSTIC ---");
  int lowCount = 0;
  for (int i = 0; i < GAS_COUNT; i++) {
    uint32_t mvPin = analogReadMilliVolts(gas[i].pin);
    float aout = mvPin * DIVIDER_SCALE;
    Serial.printf("%-6s IO%-2d (%s)  pin %4lu mV   AOUT %5.0f mV   Rs %8.0f  ",
                  gas[i].name, gas[i].pin, gas[i].silk,
                  (unsigned long)mvPin, aout, rsFrom(aout, gas[i].rl));
    if (mvPin < 30)          { Serial.println("* near zero - AOUT loose?"); lowCount++; }
    else if (mvPin > 3150)     Serial.println("* AT CEILING - UNPLUG");
    else                       Serial.println("* in range");
  }
  Serial.printf("VCC_GAS %.2fV   divider x%.3f\n", VCC_GAS, DIVIDER_SCALE);
  if (lowCount >= 3) {
    Serial.println();
    Serial.println("THREE OR MORE READING NEAR ZERO. That is not three bad");
    Serial.println("sensors - it is the shared 5V rail. Meter the XL4016");
    Serial.println("output under load and turn the CC trimpot up.");
  }
  Serial.println("----------------------");
  Serial.println();
}

void printHelp() {
  Serial.println();
  Serial.println("  c calibrate all    1=MQ5  2=MQ6  3=MQ7  4=MQ135");
  Serial.println("  b reset baselines  r raw dump   w Ro table");
  Serial.println("  p plotter          h help");
  Serial.println();
}

void printHeader() {
  Serial.println();
  Serial.println("t(s) |  MQ5   CH4 |  MQ6   LPG |  MQ7    CO | MQ135    AQ");
  Serial.println("     |   mV   ppm |   mV   ppm |   mV   rel |    mV   idx");
}

void setup() {
  Serial.begin(115200);
  delay(300);
  analogReadResolution(12);

  Serial.println();
  Serial.println("===============================================");
  Serial.println("  SAHAYAK : all four MQ gas sensors");
  Serial.println("===============================================");
  Serial.printf("VCC %.2fV   divider x%.3f\n", VCC_GAS, DIVIDER_SCALE);
  for (int i = 0; i < GAS_COUNT; i++)
    Serial.printf("  %-6s IO%-3d silkscreen %-4s  RL %.0f ohm\n",
                  gas[i].name, gas[i].pin, gas[i].silk, gas[i].rl);

  Serial.println();
  Serial.println("Four heaters is about 600 mA. Meter the XL4016 output");
  Serial.println("WHILE THEY RUN. If it sags below 5V the CC trimpot is");
  Serial.println("clamping - turn it clockwise until the voltage recovers.");
#if MQ7_DUTY_CYCLE == 0
  Serial.println();
  Serial.println("MQ-7 is running CONSTANT-ON (no heater MOSFET fitted).");
  Serial.println("Its CO output is RELATIVE, not calibrated ppm. Label it");
  Serial.println("that way on the dashboard.");
#endif
  Serial.println();
  Serial.println("Calibrate in CLEAN AIR after readings settle. Gas testing");
  Serial.println("comes after, never before.");

  printHelp();
  printHeader();

  for (int i = 0; i < GAS_COUNT; i++) {
    gas[i].mvFiltered = readMv(gas[i].pin);
    gas[i].baseline   = gas[i].mvFiltered;
  }
}

void loop() {
  unsigned long now = millis();

  if (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'c': case 'C': calibrateAll();   printHeader(); break;
      case '1': calibrateOne(0); printHeader(); break;
      case '2': calibrateOne(1); printHeader(); break;
      case '3': calibrateOne(2); printHeader(); break;
      case '4': calibrateOne(3); printHeader(); break;
      case 'r': case 'R': rawDump();      printHeader(); break;
      case 'w': case 'W': showRoTable();  printHeader(); break;
      case 'h': case 'H': printHelp();    printHeader(); break;
      case 'b': case 'B':
        for (int i = 0; i < GAS_COUNT; i++) gas[i].baseline = gas[i].mvFiltered;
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
    for (int i = 0; i < GAS_COUNT; i++) {
      float mv = readMv(gas[i].pin);
      // light exponential filter - fast enough to catch a gas event,
      // slow enough not to jitter
      gas[i].mvFiltered = gas[i].mvFiltered * 0.7f + mv * 0.3f;
    }
  }

  if (now - tPrint < PRINT_MS) return;
  tPrint = now;

  if (plotterMode) {
    Serial.printf("MQ5:%.0f\tMQ6:%.0f\tMQ7:%.0f\tMQ135:%.0f\n",
                  gas[0].mvFiltered, gas[1].mvFiltered,
                  gas[2].mvFiltered, gas[3].mvFiltered);
    return;
  }

  Serial.printf("%4lu |", now / 1000);
  for (int i = 0; i < GAS_COUNT; i++) {
    Serial.printf(" %5.0f ", gas[i].mvFiltered);
    if (gas[i].calibrated) Serial.printf("%5.0f", ppmOf(i));
    else                   Serial.print("  ---");
    if (i < GAS_COUNT - 1) Serial.print(" |");
  }

  if (now < WARMUP_MS) {
    Serial.printf("   WARMUP %lus", (WARMUP_MS - now) / 1000);
  } else {
    int uncal = 0;
    for (int i = 0; i < GAS_COUNT; i++) if (!gas[i].calibrated) uncal++;
    if (uncal) Serial.printf("   %d uncalibrated, press c", uncal);
  }
  Serial.println();
}

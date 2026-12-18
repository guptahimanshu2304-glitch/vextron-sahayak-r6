/* =====================================================================
   SAHAYAK - MQ-5 ON XL4016 SUPPLY
   Values below are YOUR measured ones, not defaults.
   ---------------------------------------------------------------------

   POWER ARRANGEMENT
     3S LiPo -> fuse -> XL4016 (set to 5.0V) -> breadboard 5V rail
     ESP32   -> laptop USB (data + its own power)
     ESP32 V5 pin -> DISCONNECTED from the 5V rail

   ONE SOURCE PER RAIL. If the XL4016 and the ESP32's V5 pin both feed
   the same rail they fight each other. Pull the V5 jumper out.

   GROUNDS MUST JOIN. The XL4016 negative and the ESP32 GND meet at the
   breadboard ground rail. Without a common ground the ADC measures
   against a floating reference and returns nonsense.

   ---------------------------------------------------------------------
   WIRING - 6 connections

     XL4016 +out -> 5V rail
     XL4016 -out -> GND rail
     MQ-5 VCC    -> 5V rail
     MQ-5 GND    -> GND rail
     MQ-5 AOUT   -> row A
     ESP32 GND   -> GND rail
     10k: row A -> row B
     10k: row B -> GND rail
     row B      -> ESP32 SP  (silkscreen SP = IO36)
     MQ-5 DOUT  -> nothing

   ---------------------------------------------------------------------
   THE TWO TRIMPOTS ON YOUR XL4016
   It is a CC/CV board. One pot sets voltage, the other sets a current
   limit. Boards often ship with the current pot near minimum.

   Find which is which: meter the output with NO load and turn one pot.
   If the voltage moves, that is CV. The other is CC.

   Set CC properly: connect the MQ-5, let it run, and meter the output
   WHILE IT IS RUNNING.
     holds at ~5.0V  -> CC is above 150mA, nothing to do
     sags below 5V   -> CC is clamping. Turn CC clockwise until the
                        voltage comes back up.
   Aim for a CC setting around 1.5-2A: far above the 600mA that four
   heaters will eventually need, far below the board's 5A rating.

   If the board has a CC indicator LED and it is lit, you are in
   current-limit mode and the setting is too low.

   ---------------------------------------------------------------------
   MEASURING CURRENT - the thing that confused you earlier
   Current cannot be measured across a circuit the way voltage can. The
   meter must sit IN SERIES so the current flows through it:
     1. Meter set to DC current, red probe moved to the A or mA JACK
        (a separate socket - leaving it in the V socket is the usual
        mistake and gives microamp readings)
     2. Disconnect the wire from the buck's + output to the 5V rail
     3. Put the meter in that gap
   With the MQ-5 running you should read about 150 mA.

   You do not actually need this. Voltage under load answers the same
   question with two probes and no rewiring.

   ---------------------------------------------------------------------
   SERIAL: 115200 baud, line ending "New Line"
     c calibrate Ro in clean air   b reset baseline
     r raw diagnostic              p plotter mode      h help
   ===================================================================== */

// ============ YOUR MEASURED VALUES ============
#define VCC_GAS        5.08f     // metered at the XL4016 output
#define DIVIDER_SCALE  2.000f    // 10k / 10k
#define RL_OHM         10000.0f  // measured on YOUR module, not the 1k
                                 // most guides assume. This was the fix.
// ==============================================

#define MQ5_PIN        36        // silkscreen "SP"

#define MQ5_CLEAN_AIR_RATIO 6.5f
#define MQ5_CURVE_A       177.65f   // methane curve
#define MQ5_CURVE_B       -2.560f

#define WARMUP_MS      180000UL  // full 3 minutes. Do not shorten this -
                                 // calibrating early is what produced the
                                 // wrong Ro values of 92 and 147.
#define SAMPLE_MS      100
#define PRINT_MS       500

// Reference from your last good calibration, printed for comparison so
// you can see immediately whether a new Ro is sane.
#define RO_REFERENCE   9730.0f

float Ro = 0;
bool  calibrated = false;
bool  plotterMode = false;
float baselineMv = 0, mvNow = 0, mvFiltered = 0;
unsigned long tSample = 0, tPrint = 0;

float readSensorMv() {
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) sum += analogReadMilliVolts(MQ5_PIN);
  return (sum / 16.0f) * DIVIDER_SCALE;
}

float rsFromMv(float mv) {
  float v = mv / 1000.0f;
  if (v < 0.01f) v = 0.01f;
  if (v > VCC_GAS - 0.01f) v = VCC_GAS - 0.01f;
  return RL_OHM * (VCC_GAS - v) / v;
}

float ppmFrom(float rs) {
  if (!calibrated || Ro <= 0) return -1;
  float ratio = rs / Ro;
  if (ratio <= 0) return 0;
  return MQ5_CURVE_A * pow(ratio, MQ5_CURVE_B);
}

void printBar(float mv) {
  int n = (int)(mv / 120.0f);
  if (n > 40) n = 40;
  if (n < 0) n = 0;
  Serial.print('[');
  for (int i = 0; i < 40; i++) Serial.print(i < n ? '#' : ' ');
  Serial.print(']');
}

// Watch for a settled reading before allowing a trustworthy calibration.
// A drifting sensor gives a meaningless Ro - that is what went wrong
// repeatedly before.
bool looksSettled() {
  static float prev = 0;
  bool settled = (fabs(mvFiltered - prev) < 5.0f);
  prev = mvFiltered;
  return settled;
}

void doCalibrate() {
  if (millis() < WARMUP_MS) {
    Serial.println();
    Serial.println("!! Warm-up not finished. The heater is still coming up");
    Serial.println("!! to temperature and Ro measured now will be wrong.");
    Serial.println("!! Wait for WARMUP to disappear, then press c again.");
    Serial.println();
  }

  Serial.print("\nCalibrating in clean air");
  float rsSum = 0;
  const int N = 100;
  for (int i = 0; i < N; i++) {
    rsSum += rsFromMv(readSensorMv());
    if (i % 20 == 0) Serial.print('.');
    delay(30);
  }
  Ro = (rsSum / N) / MQ5_CLEAN_AIR_RATIO;
  calibrated = true;
  baselineMv = mvFiltered;

  Serial.printf(" done\nRo = %.0f ohm\n", Ro);
  Serial.printf("reference from your last good run: %.0f ohm\n", RO_REFERENCE);

  float ratio = Ro / RO_REFERENCE;
  if (ratio > 0.5f && ratio < 2.0f) {
    Serial.println("-> In the expected range. This looks like a good");
    Serial.println("   clean-air calibration. Write it down.");
  } else if (Ro < 1000) {
    Serial.println("-> FAR TOO LOW. The sensor was almost certainly still");
    Serial.println("   gassed, or had not settled. Move it to clean air,");
    Serial.println("   wait for the reading to stop changing, then redo.");
  } else {
    Serial.println("-> Well off the reference. Check the reading was stable");
    Serial.println("   before you calibrated.");
  }
  Serial.println();
}

void rawDump() {
  uint32_t raw   = analogRead(MQ5_PIN);
  uint32_t mvPin = analogReadMilliVolts(MQ5_PIN);
  Serial.println();
  Serial.println("--- RAW DIAGNOSTIC ---");
  Serial.printf("analogRead()        : %lu / 4095\n", (unsigned long)raw);
  Serial.printf("mV at the ESP32 pin : %lu mV\n", (unsigned long)mvPin);
  Serial.printf("mV at MQ-5 AOUT     : %.0f mV\n", mvPin * DIVIDER_SCALE);
  Serial.printf("VCC_GAS setting     : %.2f V\n", VCC_GAS);
  Serial.printf("RL_OHM setting      : %.0f ohm\n", RL_OHM);
  Serial.printf("Rs                  : %.0f ohm\n", rsFromMv(mvPin * DIVIDER_SCALE));
  if (calibrated) Serial.printf("Rs/Ro               : %.2f\n",
                                rsFromMv(mvPin * DIVIDER_SCALE) / Ro);
  Serial.println();
  if (mvPin < 30) {
    Serial.println("  * Near zero. AOUT loose, or the divider is flipped.");
  } else if (mvPin > 3150) {
    Serial.println("  * AT THE CEILING. UNPLUG NOW - the wire is on row A");
    Serial.println("    instead of row B.");
  } else if (mvPin * DIVIDER_SCALE > VCC_GAS * 900) {
    Serial.println("  * Very close to the supply rail. Either there is gas");
    Serial.println("    present, or RL_OHM is set too high.");
  } else {
    Serial.println("  * In range. Wiring looks correct.");
  }
  Serial.println("----------------------");
  Serial.println();
}

void printHelp() {
  Serial.println();
  Serial.println("  c = calibrate Ro   b = reset baseline");
  Serial.println("  r = raw dump       p = plotter   h = help");
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(300);
  analogReadResolution(12);

  Serial.println();
  Serial.println("=========================================");
  Serial.println("  SAHAYAK : MQ-5 on XL4016 supply");
  Serial.println("=========================================");
  Serial.printf("pin IO%d (SP)   VCC=%.2fV   divider x%.3f   RL=%.0f ohm\n",
                MQ5_PIN, VCC_GAS, DIVIDER_SCALE, RL_OHM);
  Serial.println();
  Serial.println("Check the XL4016 output holds 5V WHILE the sensor runs.");
  Serial.println("If it sags, the CC trimpot is clamping - turn it up.");
  Serial.println();
  Serial.println("Order matters: calibrate in CLEAN AIR first, then test");
  Serial.println("with gas. Calibrating on a gassed sensor is what caused");
  Serial.println("the wrong Ro values earlier.");
  printHelp();
  Serial.println("t(s)   mV    Rs(ohm)   Rs/Ro   ppm   delta  bar");

  mvFiltered = readSensorMv();
  baselineMv = mvFiltered;
}

void loop() {
  unsigned long now = millis();

  if (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'c': case 'C': doCalibrate(); break;
      case 'r': case 'R': rawDump();     break;
      case 'h': case 'H': printHelp();   break;
      case 'b': case 'B':
        baselineMv = mvFiltered;
        Serial.printf("\nbaseline reset to %.0f mV\n\n", baselineMv);
        break;
      case 'p': case 'P':
        plotterMode = !plotterMode;
        Serial.println();
        Serial.println(plotterMode
          ? "PLOTTER ON - Tools > Serial Plotter"
          : "PLOTTER OFF");
        break;
    }
  }

  if (now - tSample >= SAMPLE_MS) {
    tSample = now;
    mvNow = readSensorMv();
    mvFiltered = mvFiltered * 0.7f + mvNow * 0.3f;
  }

  if (now - tPrint < PRINT_MS) return;
  tPrint = now;

  float rs    = rsFromMv(mvFiltered);
  float ratio = calibrated ? rs / Ro : 0;
  float ppm   = ppmFrom(rs);
  float delta = mvFiltered - baselineMv;

  if (plotterMode) {
    Serial.printf("mV:%.0f\tdelta:%.0f\n", mvFiltered, delta);
    return;
  }

  Serial.printf("%4lu  %5.0f  %8.0f  ", now / 1000, mvFiltered, rs);
  if (calibrated) Serial.printf("%6.2f  %5.0f  ", ratio, ppm);
  else            Serial.print("   ---     ---  ");
  Serial.printf("%+5.0f  ", delta);
  printBar(mvFiltered);

  if (now < WARMUP_MS)        Serial.printf("  WARMUP %lus", (WARMUP_MS - now) / 1000);
  else if (!calibrated)       Serial.print("  stable? press c");
  else if (!looksSettled())   Serial.print("  drifting");

  Serial.println();
}

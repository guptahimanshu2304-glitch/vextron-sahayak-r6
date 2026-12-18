/* =====================================================================
   SAHAYAK S01 - MQ-5 (LPG / NATURAL GAS) - LIVE VERSION
   Reading the CH4 (methane) curve. MQ-5 is less methane-selective than
   an MQ-4 would be, and it overlaps heavily with MQ-6. See notes below.
   Data streams from the first second. Nothing blocks.

   This replaces the earlier S01. The old one sat silent for 3 minutes
   before printing anything, which makes it impossible to tell a wiring
   mistake from a warm-up. This version shows you numbers immediately so
   you can confirm the wiring in 5 seconds, and warms up while you watch.
   ---------------------------------------------------------------------

   POWER TODAY: USB cable to your laptop only. No battery. No charger.
   One MQ-5 (~150mA) plus the ESP32 (~200mA) fits in a 500mA USB port.
   This stops being true at S03 when all four sensors are connected.

   ---------------------------------------------------------------------
   WIRING - 6 connections total
   ---------------------------------------------------------------------
     ESP32 5V pin      -> breadboard RED rail      (M-M jumper)
     ESP32 GND pin     -> breadboard BLUE rail     (M-M jumper)
     MQ-5 VCC          -> RED rail                 (M-F jumper)
     MQ-5 GND          -> BLUE rail                (M-F jumper)
     MQ-5 AOUT         -> divider input row        (M-F jumper)
     divider midpoint  -> ESP32 IO36               (M-M jumper)

     MQ-5 DOUT         -> nothing. Leave it.

   Divider, built in the breadboard:
       AOUT row ??[ 10k ]?? midpoint row ??[ 15k ]?? BLUE rail
                                  ?
                                  ??? M-M jumper ?? IO36

   ---------------------------------------------------------------------
   STEP 1 BEFORE FLASHING: MEASURE YOUR ACTUAL 5V
   ---------------------------------------------------------------------
   The ESP32's "5V" pin sits behind a protection diode on most DevKit V1
   boards, so it usually reads 4.6-4.8V, not 5.0V. The Rs equation
   depends on this number directly - if you leave it at 5.0 when the
   real value is 4.7, every resistance you calculate is wrong.

   Meter between the RED rail and the BLUE rail with the board powered.
   Put whatever you read into VCC_GAS below.

   ---------------------------------------------------------------------
   STEP 2 IF YOU HAVE NO 15k RESISTORS
   ---------------------------------------------------------------------
   Use 10k / 10k instead and set DIVIDER_SCALE to 2.0. That gives
   5V -> 2.5V, which is safe and uses 76% of the ADC range. Slightly
   less resolution, entirely usable. Do NOT use 10k/20k - that lands at
   3.33V, above the ADC ceiling.

   ---------------------------------------------------------------------
   SERIAL MONITOR: 115200 baud. Set the line ending dropdown to
   "Newline" so the single-key commands work.

   COMMANDS (type the letter, press Enter)
     c  calibrate Ro in clean air        p  toggle Serial Plotter mode
     r  raw diagnostic dump              b  reset the relative baseline
     h  help
   ===================================================================== */

// ---------------- YOU EDIT THESE TWO ----------------
#define VCC_GAS        4.70f     // <<< MEASURE IT. Do not leave at 5.0.
#define DIVIDER_SCALE  2.000f    // 10k/10k = 2.000  |  10k/15k = 1.6667
// ----------------------------------------------------

#define MQ5_PIN        36
#define RL_OHM         1000.0f   // load resistor ON THE MODULE.
                                 // Most are 1k. Measure between AOUT and
                                 // GND with the module unpowered if the
                                 // numbers look absurd.

#define MQ5_CLEAN_AIR_RATIO 6.5f
#define MQ5_CURVE_A       177.65f
#define MQ5_CURVE_B       -2.560f

#define WARMUP_MS      180000UL  // 3 min. Data still streams during it.
#define SAMPLE_MS      100
#define PRINT_MS       500

float Ro = 0;
bool  calibrated = false;
bool  plotterMode = false;
float baselineMv = 0;
float mvNow = 0, mvFiltered = 0;
unsigned long tSample = 0, tPrint = 0;
uint32_t sampleCount = 0;

// ---------------- reading ----------------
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

// A crude but readable live bar so you can see movement at a glance.
void printBar(float mv) {
  int n = (int)(mv / 100.0f);          // 1 block per 100mV
  if (n > 40) n = 40;
  if (n < 0) n = 0;
  Serial.print('[');
  for (int i = 0; i < 40; i++) Serial.print(i < n ? '#' : ' ');
  Serial.print(']');
}

void doCalibrate() {
  if (millis() < WARMUP_MS) {
    Serial.println();
    Serial.println("!! Still warming up. Ro measured now will be wrong.");
    Serial.println("!! Calibrating anyway - recalibrate with 'c' later.");
  }
  Serial.println();
  Serial.print("Calibrating in clean air");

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

  Serial.println(" done");
  Serial.printf("Ro = %.0f ohm\n", Ro);
  Serial.println(">>> WRITE THIS DOWN. It goes into config.h at S09.");
  Serial.println();
}

void printHelp() {
  Serial.println();
  Serial.println("  c = calibrate Ro   p = plotter mode");
  Serial.println("  r = raw dump       b = reset baseline   h = help");
  Serial.println();
}

void rawDump() {
  uint32_t raw = analogRead(MQ5_PIN);
  uint32_t mvAdc = analogReadMilliVolts(MQ5_PIN);
  Serial.println();
  Serial.println("--- RAW DIAGNOSTIC ---");
  Serial.printf("analogRead()          : %lu / 4095\n", (unsigned long)raw);
  Serial.printf("mV at the ESP32 pin   : %lu mV\n", (unsigned long)mvAdc);
  Serial.printf("divider scale         : %.4f\n", DIVIDER_SCALE);
  Serial.printf("mV at the MQ-5 AOUT   : %.0f mV\n", mvAdc * DIVIDER_SCALE);
  Serial.printf("VCC_GAS setting       : %.2f V\n", VCC_GAS);
  Serial.printf("Rs                    : %.0f ohm\n", rsFromMv(mvAdc * DIVIDER_SCALE));
  Serial.println();
  Serial.println("SANITY CHECKS:");
  if (mvAdc < 30)
    Serial.println("  * Near zero. AOUT not connected, or divider is backwards.");
  else if (mvAdc > 3150)
    Serial.println("  * At the ceiling. Divider missing or wrong ratio. UNPLUG NOW.");
  else
    Serial.println("  * In range. Wiring looks correct.");
  Serial.println("----------------------");
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(300);
  analogReadResolution(12);

  Serial.println();
  Serial.println("=====================================");
  Serial.println("  SAHAYAK S01 : MQ-5 methane, live");
  Serial.println("=====================================");
  Serial.printf("pin IO%d   VCC=%.2fV   divider x%.4f   RL=%.0f\n",
                MQ5_PIN, VCC_GAS, DIVIDER_SCALE, RL_OHM);
  Serial.println();
  Serial.println("Data starts now. Warm-up runs in the background.");
  Serial.println("Readings are unstable for the first 3 minutes - normal.");
  printHelp();
  Serial.println("t(s)   mV    Rs(ohm)  Rs/Ro   ppm    delta   bar");

  mvFiltered = readSensorMv();
  baselineMv = mvFiltered;
}

void loop() {
  unsigned long now = millis();

  // --- commands
  if (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'c': case 'C': doCalibrate(); break;
      case 'p': case 'P':
        plotterMode = !plotterMode;
        Serial.println();
        Serial.println(plotterMode
          ? "PLOTTER MODE ON  - open Tools > Serial Plotter"
          : "PLOTTER MODE OFF - back to table view");
        break;
      case 'r': case 'R': rawDump(); break;
      case 'b': case 'B':
        baselineMv = mvFiltered;
        Serial.printf("\nbaseline reset to %.0f mV\n\n", baselineMv);
        break;
      case 'h': case 'H': printHelp(); break;
    }
  }

  // --- sample at 10 Hz with light smoothing
  if (now - tSample >= SAMPLE_MS) {
    tSample = now;
    mvNow = readSensorMv();
    // exponential filter: fast enough to see a lighter, slow enough to
    // not jitter. Raise 0.3 for snappier, lower for smoother.
    mvFiltered = mvFiltered * 0.7f + mvNow * 0.3f;
    sampleCount++;
  }

  // --- output
  if (now - tPrint >= PRINT_MS) {
    tPrint = now;

    float rs    = rsFromMv(mvFiltered);
    float ratio = calibrated ? rs / Ro : 0;
    float ppm   = ppmFrom(rs);
    float delta = mvFiltered - baselineMv;

    if (plotterMode) {
      // Arduino IDE Serial Plotter format: label:value pairs.
      Serial.printf("mV:%.0f\tdelta:%.0f\n", mvFiltered, delta);
      return;
    }

    Serial.printf("%4lu  %5.0f  %7.0f  ", now / 1000, mvFiltered, rs);

    if (calibrated) Serial.printf("%5.2f  %6.0f  ", ratio, ppm);
    else            Serial.print("  ---     ---   ");

    Serial.printf("%+5.0f  ", delta);
    printBar(mvFiltered);

    if (now < WARMUP_MS) Serial.printf("  WARMUP %lus", (WARMUP_MS - now) / 1000);
    else if (!calibrated) Serial.print("  press 'c'");

    Serial.println();
  }
}

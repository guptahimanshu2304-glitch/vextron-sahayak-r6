/* =====================================================================
   SAHAYAK - FOUR MQ SENSORS + LIVE RAIL MONITOR
   The ESP32 now measures its own 5V supply, so a sagging rail reports
   itself instead of silently corrupting every gas reading.
   ---------------------------------------------------------------------

   GAS WIRING - four identical dividers, eight 10k resistors

     MQ-5   AOUT -> [10k] -> SP  -> [10k] -> GND     (IO36)
     MQ-6   AOUT -> [10k] -> G34 -> [10k] -> GND     (IO34)
     MQ-7   AOUT -> [10k] -> SN  -> [10k] -> GND     (IO39)
     MQ-135 AOUT -> [10k] -> G35 -> [10k] -> GND     (IO35)

   NEW - RAIL MONITOR, uses one 15k and one 10k

     5V rail -> [15k] -> G32 -> [10k] -> GND         (IO32)

   Note the ratio is INVERTED compared with the gas dividers: the bigger
   resistor is on top. 5.08V becomes 2.03V, which sits comfortably below
   the ADC ceiling. If you used 10k/15k here you would get 3.05V, right
   at the limit, and it would clip.

   ---------------------------------------------------------------------
   WHY NOT USE 10k/15k ON THE GAS DIVIDERS TOO
   Tempting, since 15k gives more ADC range. Two reasons not to:
     1. Your Ro reference of 9730 was measured on the 10k/10k scale.
        Change the divider and every calibration is invalid.
     2. During a gas event your MQ-5 hit 4756 mV at AOUT. On 10k/10k
        that is 2378 mV at the pin - fine. On 10k/15k it would be
        2854 mV, and a stronger gas hit would clip.
   Keep 10k/10k for gas. The 15k is better spent on the rail monitor.

   ---------------------------------------------------------------------
   CAPACITOR PLACEMENT

   1000uF electrolytic x2
     - one across the XL4016 output, + to 5V, - to GND
     - one across the 5V rail near the MQ cluster
     These are reservoirs. Four heaters switching draws current in steps,
     and without bulk capacitance the rail dips on every step. Those dips
     show up as noise on all four gas readings at once.

   470uF electrolytic
     - across the 3.3V rail when you add BMP280, MPU6050 and LoRa back.
     LoRa in particular pulls 120 mA in short bursts during transmit.

   100nF ceramic, one per module
     - right at each module's own VCC and GND pins, as close as possible.
     Electrolytics are slow and handle the big slow dips. Ceramics are
     fast and kill high frequency noise the electrolytics cannot see.
     You want both, not one or the other.

   POLARITY: electrolytics have a stripe down one side marking the
   NEGATIVE leg, and that leg goes to ground. Backwards electrolytics
   heat up and vent. Ceramics have no polarity.

   ---------------------------------------------------------------------
   WHAT THE RAIL MONITOR BUYS YOU
   Four heaters is about 600 mA. Your XL4016 has a CC trimpot that ships
   near minimum on many boards. If CC clamps, the rail sags, and ALL
   FOUR sensors read low together - which looks like four broken sensors
   but is one trimpot.

   With the monitor wired, the sketch prints the live rail voltage and
   warns you the moment it drops. It also feeds the measured voltage
   into the resistance maths instead of a hardcoded constant, so gas
   readings stay correct even as the rail moves.

   ---------------------------------------------------------------------
   SERIAL: 115200 baud, line ending "New Line"
     c calibrate all four      1 2 3 4 calibrate one
     b reset baselines         r raw diagnostic
     v rail voltage detail     w Ro table
     p plotter                 h help
   ===================================================================== */

// ================= CONFIGURATION =================
#define RAIL_MONITOR    1        // 0 if you have not wired the 15k/10k
#define RAIL_PIN        32       // silkscreen G32
#define RAIL_SCALE      2.500f   // 15k/10k -> 10/25 = 0.4 -> invert 2.5
#define VCC_FALLBACK    5.08f    // used if the monitor is off or implausible

#define DIVIDER_SCALE   2.000f   // 10k/10k on all four gas dividers
#define MQ7_DUTY_CYCLE  0        // no heater MOSFET fitted

#define RAIL_NOMINAL    5.00f
#define RAIL_SAG_WARN   4.80f    // below this, something is wrong

#define WARMUP_MS   180000UL
#define SAMPLE_MS      100
#define PRINT_MS       500
#define GAS_COUNT        4
// =================================================

struct Gas {
  const char* name;
  uint8_t     pin;
  const char* silk;
  float       rl;
  float       cleanRatio;
  float       curveA, curveB;
  float       roRef;
  float       Ro;
  float       mvFiltered;
  float       baseline;
  bool        calibrated;
};

Gas gas[GAS_COUNT] = {
  { "MQ5",   36, "SP",  10000.0f,  6.5f,  177.65f, -2.560f, 9730.0f, 0,0,0,false },
  { "MQ6",   34, "G34", 10000.0f, 10.0f, 1009.20f, -2.350f,    0.0f, 0,0,0,false },
  { "MQ7",   39, "SN",  10000.0f, 27.0f,   99.042f,-1.518f,    0.0f, 0,0,0,false },
  { "MQ135", 35, "G35", 10000.0f,  3.6f,  110.47f, -2.862f,    0.0f, 0,0,0,false },
};

float railVolts = VCC_FALLBACK;
float railMin   = 99.0f;
bool  railValid = false;
bool  plotterMode = false;
unsigned long tSample = 0, tPrint = 0;

// ---------------- rail monitor ----------------
void readRail() {
#if RAIL_MONITOR
  uint32_t sum = 0;
  for (int i = 0; i < 8; i++) sum += analogReadMilliVolts(RAIL_PIN);
  float v = (sum / 8.0f) * RAIL_SCALE / 1000.0f;

  // Sanity: anything outside 3-6V means the divider is not wired, or is
  // wired wrong. Fall back rather than corrupt every gas reading.
  if (v > 3.0f && v < 6.5f) {
    railVolts = v;
    railValid = true;
    if (v < railMin) railMin = v;
  } else {
    railValid = false;
    railVolts = VCC_FALLBACK;
  }
#else
  railVolts = VCC_FALLBACK;
  railValid = false;
#endif
}

float vcc() { return railValid ? railVolts : VCC_FALLBACK; }

// ---------------- gas ----------------
float readMv(uint8_t pin) {
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) sum += analogReadMilliVolts(pin);
  return (sum / 16.0f) * DIVIDER_SCALE;
}

float rsFrom(float mv, float rl) {
  float v  = mv / 1000.0f;
  float vc = vcc();
  if (v < 0.01f) v = 0.01f;
  if (v > vc - 0.01f) v = vc - 0.01f;
  return rl * (vc - v) / v;
}

float ppmOf(int i) {
  if (!gas[i].calibrated || gas[i].Ro <= 0) return -1;
  float ratio = rsFrom(gas[i].mvFiltered, gas[i].rl) / gas[i].Ro;
  if (ratio <= 0) return 0;
  return gas[i].curveA * pow(ratio, gas[i].curveB);
}

void calibrateOne(int i) {
  if (millis() < WARMUP_MS) {
    Serial.println("\n!! Warm-up not finished - Ro will be wrong. Redo later.");
  }
  if (railValid && railVolts < RAIL_SAG_WARN) {
    Serial.printf("\n!! RAIL IS SAGGING (%.2fV). Fix the CC trimpot before\n", railVolts);
    Serial.println("!! calibrating, or every Ro will be wrong.");
  }

  Serial.printf("\nCalibrating %s in clean air", gas[i].name);
  float rsSum = 0;
  const int N = 100;
  for (int n = 0; n < N; n++) {
    readRail();
    rsSum += rsFrom(readMv(gas[i].pin), gas[i].rl);
    if (n % 20 == 0) Serial.print('.');
    delay(30);
  }
  gas[i].Ro = (rsSum / N) / gas[i].cleanRatio;
  gas[i].calibrated = true;
  gas[i].baseline = gas[i].mvFiltered;

  Serial.printf(" done\n  %s Ro = %.0f ohm\n", gas[i].name, gas[i].Ro);
  if (gas[i].roRef > 0) {
    Serial.printf("  reference %.0f ohm  ", gas[i].roRef);
    float r = gas[i].Ro / gas[i].roRef;
    if (r > 0.5f && r < 2.0f)  Serial.println("-> in range, looks good");
    else if (gas[i].Ro < 1000) Serial.println("-> TOO LOW, sensor was gassed");
    else                       Serial.println("-> off reference, was it stable?");
  } else {
    Serial.println("  no reference yet - WRITE THIS DOWN as your baseline");
  }
}

void calibrateAll() {
  for (int i = 0; i < GAS_COUNT; i++) calibrateOne(i);
  Serial.println("\nAll four done. Press w to see the table.\n");
}

void showRail() {
  Serial.println();
  Serial.println("--- RAIL MONITOR ---");
#if RAIL_MONITOR
  if (railValid) {
    Serial.printf("live rail   : %.3f V\n", railVolts);
    Serial.printf("lowest seen : %.3f V\n", railMin);
    Serial.printf("nominal     : %.2f V\n", RAIL_NOMINAL);
    if (railMin < RAIL_SAG_WARN) {
      Serial.println();
      Serial.println("THE RAIL HAS SAGGED BELOW 4.80V AT SOME POINT.");
      Serial.println("That is the XL4016 CC trimpot clamping. Turn it");
      Serial.println("clockwise until the voltage holds under load.");
      Serial.println("Aim for a CC setting around 2A.");
    } else {
      Serial.println("\nRail is holding. CC is set high enough.");
    }
  } else {
    Serial.println("Reading is implausible - the 15k/10k divider into G32");
    Serial.println("is probably not wired, or is wired the wrong way up.");
    Serial.println("The 15k goes on TOP, the 10k to ground.");
    Serial.printf("Falling back to the fixed %.2fV constant.\n", VCC_FALLBACK);
  }
#else
  Serial.println("Rail monitor disabled. Set RAIL_MONITOR to 1 and wire");
  Serial.println("the 15k/10k divider from the 5V rail into G32.");
#endif
  Serial.println("--------------------");
  Serial.println();
}

void rawDump() {
  Serial.println();
  Serial.println("--- RAW DIAGNOSTIC ---");
  Serial.printf("rail: %.3f V %s\n", railVolts, railValid ? "(measured)" : "(fallback)");
  int lowCount = 0;
  for (int i = 0; i < GAS_COUNT; i++) {
    uint32_t mvPin = analogReadMilliVolts(gas[i].pin);
    float aout = mvPin * DIVIDER_SCALE;
    Serial.printf("%-6s IO%-2d (%-3s) pin %4lu mV  AOUT %5.0f mV  Rs %8.0f  ",
                  gas[i].name, gas[i].pin, gas[i].silk,
                  (unsigned long)mvPin, aout, rsFrom(aout, gas[i].rl));
    if (mvPin < 30)        { Serial.println("* near zero"); lowCount++; }
    else if (mvPin > 3150)   Serial.println("* AT CEILING - UNPLUG");
    else                     Serial.println("* in range");
  }
  if (lowCount >= 3) {
    Serial.println();
    Serial.println("Three or more near zero is not three bad sensors - it is");
    Serial.println("the shared rail. Press v.");
  }
  Serial.println("----------------------");
  Serial.println();
}

void showRoTable() {
  Serial.println();
  Serial.println("--- Ro TABLE ---");
  Serial.println("sensor   pin  silk  RL       Ro         reference");
  for (int i = 0; i < GAS_COUNT; i++) {
    Serial.printf("%-7s  IO%-3d %-4s %-8.0f ", gas[i].name, gas[i].pin,
                  gas[i].silk, gas[i].rl);
    if (gas[i].calibrated) Serial.printf("%-10.0f ", gas[i].Ro);
    else                   Serial.print("---        ");
    if (gas[i].roRef > 0) Serial.printf("%.0f", gas[i].roRef);
    else                  Serial.print("none yet");
    Serial.println();
  }
  Serial.println("----------------");
  Serial.println();
}

void printHelp() {
  Serial.println();
  Serial.println("  c calibrate all   1=MQ5 2=MQ6 3=MQ7 4=MQ135");
  Serial.println("  v rail voltage    w Ro table   r raw dump");
  Serial.println("  b reset baselines p plotter    h help");
  Serial.println();
}

void printHeader() {
  Serial.println();
  Serial.println("t(s) rail |  MQ5   CH4 |  MQ6   LPG |  MQ7    CO | MQ135    AQ");
}

void setup() {
  Serial.begin(115200);
  delay(300);
  analogReadResolution(12);

  Serial.println();
  Serial.println("==================================================");
  Serial.println("  SAHAYAK : four MQ sensors + rail monitor");
  Serial.println("==================================================");
  for (int i = 0; i < GAS_COUNT; i++)
    Serial.printf("  %-6s IO%-3d silk %-4s  RL %.0f ohm\n",
                  gas[i].name, gas[i].pin, gas[i].silk, gas[i].rl);
#if RAIL_MONITOR
  Serial.printf("  rail   IO%-3d silk G32   15k/10k divider\n", RAIL_PIN);
#endif

  readRail();
  Serial.println();
  if (railValid) Serial.printf("Rail reads %.3f V\n", railVolts);
  else           Serial.println("Rail monitor not responding - check the 15k/10k into G32");

#if MQ7_DUTY_CYCLE == 0
  Serial.println();
  Serial.println("MQ-7 is CONSTANT-ON (no heater MOSFET). Its CO output is");
  Serial.println("RELATIVE, not calibrated ppm. Label it that way.");
#endif

  Serial.println();
  Serial.println("Capacitors: 1000uF across the XL4016 output, 1000uF on the");
  Serial.println("5V rail near the sensors, 100nF at each module's own pins.");
  Serial.println("Striped leg of an electrolytic is negative - to ground.");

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
      case 'c': case 'C': calibrateAll();  printHeader(); break;
      case '1': calibrateOne(0); printHeader(); break;
      case '2': calibrateOne(1); printHeader(); break;
      case '3': calibrateOne(2); printHeader(); break;
      case '4': calibrateOne(3); printHeader(); break;
      case 'v': case 'V': showRail();     printHeader(); break;
      case 'w': case 'W': showRoTable();  printHeader(); break;
      case 'r': case 'R': rawDump();      printHeader(); break;
      case 'h': case 'H': printHelp();    printHeader(); break;
      case 'b': case 'B':
        for (int i = 0; i < GAS_COUNT; i++) gas[i].baseline = gas[i].mvFiltered;
        railMin = railVolts;
        Serial.println("\nbaselines and rail minimum reset\n");
        printHeader();
        break;
      case 'p': case 'P':
        plotterMode = !plotterMode;
        Serial.println(plotterMode ? "\nPLOTTER ON" : "\nPLOTTER OFF");
        if (!plotterMode) printHeader();
        break;
    }
  }

  if (now - tSample >= SAMPLE_MS) {
    tSample = now;
    readRail();
    for (int i = 0; i < GAS_COUNT; i++) {
      float mv = readMv(gas[i].pin);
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

  Serial.printf("%4lu %.2f |", now / 1000, railVolts);
  for (int i = 0; i < GAS_COUNT; i++) {
    Serial.printf(" %5.0f ", gas[i].mvFiltered);
    if (gas[i].calibrated) Serial.printf("%5.0f", ppmOf(i));
    else                   Serial.print("  ---");
    if (i < GAS_COUNT - 1) Serial.print(" |");
  }

  if (railValid && railVolts < RAIL_SAG_WARN)
    Serial.printf("  RAIL LOW %.2fV - press v", railVolts);
  else if (now < WARMUP_MS)
    Serial.printf("  WARMUP %lus", (WARMUP_MS - now) / 1000);
  else {
    int uncal = 0;
    for (int i = 0; i < GAS_COUNT; i++) if (!gas[i].calibrated) uncal++;
    if (uncal) Serial.printf("  %d uncalibrated, press c", uncal);
  }
  Serial.println();
}

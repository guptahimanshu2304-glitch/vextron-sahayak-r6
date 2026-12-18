/* =====================================================================
   SAHAYAK - SEVEN SENSORS
   MQ-5 + MQ-6 + MQ-7 + MQ-135 + 3x HC-SR04

   Your measured calibration values are already in. Nothing to edit
   unless you change the supply or re-measure a load resistor.
   ---------------------------------------------------------------------

   PIN MAP - silkscreen name on your board, then the number in code

     MQ-5     SP    IO36    divider 10k/10k
     MQ-6     G34   IO34    divider 10k/10k
     MQ-7     SN    IO39    divider 10k/10k
     MQ-135   G35   IO35    divider 10k/10k
     TRIG     G2    IO2     shared by all three sonars, NO divider
     ECHO F   G13   IO13    divider 10k/10k
     ECHO L   G14   IO14    divider 10k/10k
     ECHO R   G27   IO27    divider 10k/10k

   14 resistors. Gas sensors and sonars all on the 5V rail, single
   shared ground.

   ---------------------------------------------------------------------
   MEASURED VALUES FROM YOUR BENCH
     supply     5.08 V at the XL4016 output
     divider    10k / 10k, scale 2.000
     RL         10k on every module (NOT the 1k most guides assume)
     Ro         MQ-5 6128, MQ-6 3101, MQ-7 2232, MQ-135 18824

   Those Ro values are PROVISIONAL until the sensors have had 24-48h of
   burn-in. Expect them to drift. Recalibrate with 'c' afterwards and
   update the RO_ defines below with the settled numbers.

   ---------------------------------------------------------------------
   POWER: four heaters ~600mA plus sonars ~45mA. The XL4016 carries this
   fine, but if the CC trimpot is set low the rail sags and ALL FOUR gas
   channels read low together. That looks like four dead sensors and is
   one trimpot. The 'r' command detects this case and says so.

   ---------------------------------------------------------------------
   WHY THE SONARS FIRE TOGETHER
   One shared TRIG means all three transmit at the same instant -
   sequential firing would need three separate pins and there are none
   spare. It works because they point front/left/right about 90 degrees
   apart and the beam cone is only ~15 degrees. Indirect crosstalk from
   wall bounces is removed below by a median-of-3 filter plus a jump
   rejector: any reading moving more than 50cm in one 60ms cycle is
   discarded, because a real robot cannot travel 50cm in 60ms.

   MOUNT THEM AT LEAST 5CM APART pointing genuinely different ways. Laid
   side by side facing forward they will hear each other constantly.

   ---------------------------------------------------------------------
   MQ-7 runs constant-on - no heater MOSFET is fitted. Its CO output is
   a RELATIVE indicator, not calibrated ppm. Label it that way on the
   dashboard rather than printing a number you cannot defend.

   MQ-135 is broad air quality - ammonia, NOx, benzene, alcohol, smoke
   together. It is NOT a CO2 sensor. Never label it "CO2 ppm".

   ---------------------------------------------------------------------
   CALIBRATION ORDER
     1. Let the 3 minute warm-up finish
     2. Wait for readings to STOP CHANGING
     3. Calibrate in CLEAN AIR with 'c'
     4. ONLY THEN test with gas
   Calibrating a gassed or drifting sensor produces a nonsense Ro.

   ---------------------------------------------------------------------
   SERIAL: 115200 baud, line ending "New Line"
     c calibrate all gas      1 2 3 4  calibrate one (MQ5/6/7/135)
     w Ro table               b reset baselines
     r raw diagnostic         p cycle plotter views
     h help
   ===================================================================== */

// ================= SUPPLY - MEASURED =================
#define VCC_GAS        5.08f
#define DIVIDER_SCALE  2.000f
// =====================================================

// ================= Ro - MEASURED, PROVISIONAL ========
#define RO_MQ5      6128.0f
#define RO_MQ6      3101.0f
#define RO_MQ7      2232.0f
#define RO_MQ135   18824.0f
#define RL_ALL     10000.0f
// =====================================================

#define TRIG_PIN      2
#define ECHO_FRONT   13
#define ECHO_LEFT    14
#define ECHO_RIGHT   27

#define WARMUP_MS   180000UL
#define GAS_SAMPLE_MS  100
#define PRINT_MS       500
#define GAS_COUNT        4

#define SONAR_COUNT      3
#define SONAR_PERIOD_MS 60      // faster than ~50ms and the previous
                                // ping's echo is still in the air
#define ECHO_TIMEOUT_US 25000UL // 25ms is about 4.3m
#define MAX_JUMP_CM     50
#define OUT_OF_RANGE   255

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
  { "MQ5",   36, "SP",  RL_ALL,  6.5f,  177.65f,  -2.560f, RO_MQ5,   RO_MQ5,   0, 0, true },
  { "MQ6",   34, "G34", RL_ALL, 10.0f, 1009.20f,  -2.350f, RO_MQ6,   RO_MQ6,   0, 0, true },
  { "MQ7",   39, "SN",  RL_ALL, 27.0f,   99.042f, -1.518f, RO_MQ7,   RO_MQ7,   0, 0, true },
  { "MQ135", 35, "G35", RL_ALL,  3.6f,  110.47f,  -2.862f, RO_MQ135, RO_MQ135, 0, 0, true },
};

const uint8_t echoPins[SONAR_COUNT]  = { ECHO_FRONT, ECHO_LEFT, ECHO_RIGHT };
const char*   sonarName[SONAR_COUNT] = { "front", "left", "right" };

volatile uint32_t echoRise[SONAR_COUNT], echoWidth[SONAR_COUNT];
volatile bool     echoDone[SONAR_COUNT];
uint8_t sonarHist[SONAR_COUNT][3], sonarHistIdx = 0;
uint8_t sonarLastGood[SONAR_COUNT], distance[SONAR_COUNT];
bool sonarWaiting = false;

uint8_t plotMode = 0;
unsigned long tGas = 0, tSonar = 0, tPrint = 0;

// ================= GAS =================
// analogReadMilliVolts applies the chip's factory ADC calibration -
// much more accurate than scaling analogRead by hand.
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
    Serial.println("!! Warm-up not finished - Ro measured now will be wrong.");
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

  Serial.printf(" done\n  %s Ro = %.0f ohm   (was %.0f)\n",
                gas[i].name, gas[i].Ro, gas[i].roRef);
  float r = gas[i].Ro / gas[i].roRef;
  if (r > 0.5f && r < 2.0f)   Serial.println("  -> in range, looks good");
  else if (gas[i].Ro < 1000)  Serial.println("  -> TOO LOW, sensor was gassed. Redo in clean air.");
  else                        Serial.println("  -> well off, was the reading stable?");
}

void showRoTable() {
  Serial.println();
  Serial.println("--- Ro TABLE ---");
  Serial.println("sensor   pin  silk   RL      Ro now    at flash");
  for (int i = 0; i < GAS_COUNT; i++)
    Serial.printf("%-7s  IO%-3d %-5s %-7.0f %-9.0f %.0f\n",
                  gas[i].name, gas[i].pin, gas[i].silk,
                  gas[i].rl, gas[i].Ro, gas[i].roRef);
  Serial.println("Update the RO_ defines at the top after burn-in.");
  Serial.println("----------------");
  Serial.println();
}

// ================= SONAR =================
// ISRs must be short and in IRAM. No Serial, no float, no millis.
void IRAM_ATTR echoISR(int i) {
  if (digitalRead(echoPins[i])) echoRise[i] = micros();
  else { echoWidth[i] = micros() - echoRise[i]; echoDone[i] = true; }
}
void IRAM_ATTR isrF() { echoISR(0); }
void IRAM_ATTR isrL() { echoISR(1); }
void IRAM_ATTR isrR() { echoISR(2); }

uint8_t med3(uint8_t a, uint8_t b, uint8_t c) {
  if (a > b) { uint8_t t = a; a = b; b = t; }
  if (b > c) { uint8_t t = b; b = c; c = t; }
  if (a > b) { uint8_t t = a; a = b; b = t; }
  return b;
}

void sonarTask() {
  unsigned long now = millis();

  if (!sonarWaiting && now - tSonar >= SONAR_PERIOD_MS) {
    tSonar = now;
    for (int i = 0; i < SONAR_COUNT; i++) echoDone[i] = false;
    digitalWrite(TRIG_PIN, LOW);  delayMicroseconds(2);
    digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);  // 10us spec pulse
    digitalWrite(TRIG_PIN, LOW);
    sonarWaiting = true;
    return;
  }

  if (sonarWaiting && now - tSonar >= 30) {
    sonarWaiting = false;
    for (int i = 0; i < SONAR_COUNT; i++) {
      uint8_t cm = OUT_OF_RANGE;
      if (echoDone[i] && echoWidth[i] < ECHO_TIMEOUT_US) {
        uint32_t raw = echoWidth[i] / 58;   // 58us per cm, round trip
        cm = (raw < 2 || raw > 400) ? OUT_OF_RANGE : (uint8_t)raw;
      }
      // Jump rejector kills crosstalk ghosts and single bad echoes.
      if (sonarLastGood[i] != OUT_OF_RANGE && cm != OUT_OF_RANGE) {
        int d = (int)cm - (int)sonarLastGood[i];
        if (d > MAX_JUMP_CM || d < -MAX_JUMP_CM) cm = sonarLastGood[i];
      }
      sonarHist[i][sonarHistIdx] = cm;
      distance[i] = med3(sonarHist[i][0], sonarHist[i][1], sonarHist[i][2]);
      if (distance[i] != OUT_OF_RANGE) sonarLastGood[i] = distance[i];
    }
    sonarHistIdx = (sonarHistIdx + 1) % 3;
  }
}

// ================= DIAGNOSTICS =================
void rawDump() {
  Serial.println();
  Serial.println("--- RAW DIAGNOSTIC ---");
  int lowCount = 0;
  for (int i = 0; i < GAS_COUNT; i++) {
    uint32_t mvPin = analogReadMilliVolts(gas[i].pin);
    float aout = mvPin * DIVIDER_SCALE;
    Serial.printf("%-6s IO%-2d (%-3s) pin %4lu mV  AOUT %5.0f mV  Rs %8.0f  ",
                  gas[i].name, gas[i].pin, gas[i].silk,
                  (unsigned long)mvPin, aout, rsFrom(aout, gas[i].rl));
    if (mvPin < 30)        { Serial.println("* near zero - AOUT loose?"); lowCount++; }
    else if (mvPin > 3150)   Serial.println("* AT CEILING - UNPLUG");
    else                     Serial.println("* in range");
  }
  Serial.println();
  for (int i = 0; i < SONAR_COUNT; i++)
    Serial.printf("sonar %-6s IO%-2d  %d cm%s\n",
                  sonarName[i], echoPins[i], distance[i],
                  distance[i] == OUT_OF_RANGE ? "  (out of range)" : "");
  Serial.printf("\nVCC_GAS %.2fV   divider x%.3f\n", VCC_GAS, DIVIDER_SCALE);

  if (lowCount >= 3) {
    Serial.println();
    Serial.println("THREE OR MORE GAS CHANNELS NEAR ZERO. That is not three");
    Serial.println("bad sensors - it is the shared 5V rail sagging. Meter the");
    Serial.println("XL4016 output under load and turn the CC trimpot up.");
  }
  Serial.println("----------------------");
  Serial.println();
}

void printHelp() {
  Serial.println();
  Serial.println("  c calibrate all gas   1=MQ5 2=MQ6 3=MQ7 4=MQ135");
  Serial.println("  w Ro table   b reset baselines   r raw dump");
  Serial.println("  p cycle plotter   h help");
  Serial.println();
}

void printHeader() {
  Serial.println();
  Serial.println("t(s) |  MQ5  MQ6  MQ7 MQ135 |  CH4  LPG   CO   AQ | front left right");
}

void setup() {
  Serial.begin(115200);
  delay(300);
  analogReadResolution(12);

  Serial.println();
  Serial.println("================================================");
  Serial.println("  SAHAYAK : seven sensors");
  Serial.println("================================================");
  Serial.printf("supply %.2fV   divider x%.3f   RL %.0f ohm\n",
                VCC_GAS, DIVIDER_SCALE, RL_ALL);
  for (int i = 0; i < GAS_COUNT; i++)
    Serial.printf("  %-6s IO%-3d %-4s  Ro %.0f\n",
                  gas[i].name, gas[i].pin, gas[i].silk, gas[i].Ro);

  // ---- sonar ----
  pinMode(TRIG_PIN, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);
  for (int i = 0; i < SONAR_COUNT; i++) {
    pinMode(echoPins[i], INPUT);
    distance[i] = OUT_OF_RANGE;
    sonarLastGood[i] = OUT_OF_RANGE;
    for (int j = 0; j < 3; j++) sonarHist[i][j] = OUT_OF_RANGE;
  }
  attachInterrupt(digitalPinToInterrupt(ECHO_FRONT), isrF, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ECHO_LEFT),  isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ECHO_RIGHT), isrR, CHANGE);
  Serial.println("  3 sonars, shared TRIG on G2");

  Serial.println();
  Serial.println("Ro values above are loaded from the last calibration and");
  Serial.println("are PROVISIONAL until burn-in finishes. Recalibrate with");
  Serial.println("'c' after 24-48h and update the RO_ defines.");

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
      case 'c': case 'C':
        for (int i = 0; i < GAS_COUNT; i++) calibrateOne(i);
        printHeader();
        break;
      case '1': calibrateOne(0); printHeader(); break;
      case '2': calibrateOne(1); printHeader(); break;
      case '3': calibrateOne(2); printHeader(); break;
      case '4': calibrateOne(3); printHeader(); break;
      case 'w': case 'W': showRoTable(); printHeader(); break;
      case 'r': case 'R': rawDump();     printHeader(); break;
      case 'h': case 'H': printHelp();   printHeader(); break;
      case 'b': case 'B':
        for (int i = 0; i < GAS_COUNT; i++) gas[i].baseline = gas[i].mvFiltered;
        Serial.println("\nbaselines reset\n");
        printHeader();
        break;
      case 'p': case 'P':
        plotMode = (plotMode + 1) % 3;
        Serial.println();
        if (plotMode == 0)      { Serial.println("TABLE VIEW"); printHeader(); }
        else if (plotMode == 1)   Serial.println("PLOT: gas");
        else                      Serial.println("PLOT: sonar");
        break;
    }
  }

  sonarTask();

  if (now - tGas >= GAS_SAMPLE_MS) {
    tGas = now;
    for (int i = 0; i < GAS_COUNT; i++) {
      float mv = readMv(gas[i].pin);
      // light exponential filter - quick enough to catch a gas event,
      // slow enough not to jitter
      gas[i].mvFiltered = gas[i].mvFiltered * 0.7f + mv * 0.3f;
    }
  }

  if (now - tPrint < PRINT_MS) return;
  tPrint = now;

  if (plotMode == 1) {
    Serial.printf("MQ5:%.0f\tMQ6:%.0f\tMQ7:%.0f\tMQ135:%.0f\n",
                  gas[0].mvFiltered, gas[1].mvFiltered,
                  gas[2].mvFiltered, gas[3].mvFiltered);
    return;
  }
  if (plotMode == 2) {
    Serial.printf("front:%d\tleft:%d\tright:%d\n",
                  distance[0], distance[1], distance[2]);
    return;
  }

  Serial.printf("%4lu |", now / 1000);
  for (int i = 0; i < GAS_COUNT; i++) Serial.printf(" %4.0f", gas[i].mvFiltered);
  Serial.print(" |");
  for (int i = 0; i < GAS_COUNT; i++) Serial.printf(" %4.0f", ppmOf(i));
  Serial.printf(" | %5d %4d %5d", distance[0], distance[1], distance[2]);

  if (now < WARMUP_MS) Serial.printf("  WARMUP %lus", (WARMUP_MS - now) / 1000);
  Serial.println();
}

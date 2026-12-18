/* SAHAYAK S05 - THREE HC-SR04 ON A SHARED TRIGGER
 *
 * NEW WIRING
 *   All 3 TRIG  -> IO2   (one wire to all three, this is the constraint)
 *   Front ECHO  -> [10k] -> IO13 -> [15k] -> GND
 *   Left  ECHO  -> [10k] -> IO14 -> [15k] -> GND
 *   Right ECHO  -> [10k] -> IO27 -> [15k] -> GND
 *   VCC 5V, GND common.
 *
 * ECHO IS A 5V OUTPUT. Feeding 5V into an ESP32 GPIO will kill the pin,
 * usually slowly enough that you blame the code first. The dividers on
 * the three ECHO lines are not optional. TRIG is an ESP32 output at
 * 3.3V and the HC-SR04 reads that fine, so TRIG needs no divider.
 *
 * ============================================================
 * WHY THIS IS NOT "SEQUENTIAL FIRING"
 * ============================================================
 * The old design doc said sequential firing fixes crosstalk. With ONE
 * shared TRIG line that is impossible - pulsing IO2 makes all three
 * sensors transmit at the same instant, by definition. Separate TRIGs
 * would need 2 more GPIOs and after gas + I2C + encoders + LoRa +
 * motors there are none left on a 30-pin DevKit.
 *
 * What this sketch does instead:
 *   - Fire once, catch all three echoes on pin-change interrupts in the
 *     same 60 ms window. This is also 3x faster than sequential.
 *   - The sensors point front/left/right ~90 deg apart and the HC-SR04
 *     beam cone is only ~15 deg, so direct crosstalk is small.
 *   - Indirect crosstalk (corridor walls) is killed in software by a
 *     median-of-3 filter plus a jump rejector: any reading that moves
 *     more than 50 cm in one 60 ms cycle is discarded as an echo ghost,
 *     because a real robot cannot travel 50 cm in 60 ms.
 * ============================================================
 *
 * IO2 NOTE: this was the LED pin in S00. It is now TRIG. If your board
 * has the LED hard-wired to IO2 it will flicker on every ping - that is
 * harmless and is actually a useful "sonar is running" indicator.
 *
 * PASS CRITERIA
 *   1. Point at a wall 50 cm away with a tape measure. Reading within
 *      +/-2 cm.
 *   2. Point at open air / ceiling -> 255 (out of range).
 *   3. Wave your hand across one sensor -> only that channel changes.
 *   4. Stand in a corridor. Readings stay steady, no random spikes.
 *      Spikes here mean the filter needs tightening, not new hardware.
 */

#define TRIG_PIN      2
#define ECHO_FRONT   13
#define ECHO_LEFT    14
#define ECHO_RIGHT   27

#define SONAR_COUNT   3
#define PING_PERIOD_MS 60      // 60ms between pings. Faster than ~50ms and
                               // the previous ping's echo is still in the air.
#define ECHO_TIMEOUT_US 25000UL// 25ms ~= 4.3m. Beyond that we call it 255.
#define MAX_JUMP_CM    50      // reject impossible jumps between cycles
#define OUT_OF_RANGE  255

const uint8_t echoPins[SONAR_COUNT] = { ECHO_FRONT, ECHO_LEFT, ECHO_RIGHT };
const char*   sonarName[SONAR_COUNT] = { "front", "left", "right" };

volatile uint32_t echoRise[SONAR_COUNT];
volatile uint32_t echoWidth[SONAR_COUNT];
volatile bool     echoDone[SONAR_COUNT];

uint8_t history[SONAR_COUNT][3];   // rolling window for the median
uint8_t histIdx = 0;
uint8_t distance[SONAR_COUNT];     // filtered output, cm
uint8_t lastGood[SONAR_COUNT];

unsigned long lastPing = 0, lastPrint = 0;
bool waitingForEcho = false;

// ISRs must be in IRAM and must be short. No Serial, no float, no
// millis-heavy work in here.
void IRAM_ATTR echoISR(int idx) {
  if (digitalRead(echoPins[idx])) {
    echoRise[idx] = micros();
  } else {
    echoWidth[idx] = micros() - echoRise[idx];
    echoDone[idx] = true;
  }
}
void IRAM_ATTR isrFront() { echoISR(0); }
void IRAM_ATTR isrLeft()  { echoISR(1); }
void IRAM_ATTR isrRight() { echoISR(2); }

uint8_t median3(uint8_t a, uint8_t b, uint8_t c) {
  if (a > b) { uint8_t t = a; a = b; b = t; }
  if (b > c) { uint8_t t = b; b = c; c = t; }
  if (a > b) { uint8_t t = a; a = b; b = t; }
  return b;
}

void firePing() {
  for (int i = 0; i < SONAR_COUNT; i++) echoDone[i] = false;
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);        // 10us is the HC-SR04 spec trigger width.
  digitalWrite(TRIG_PIN, LOW);  // microsecond delays are fine, they do not
  waitingForEcho = true;        // starve the loop the way delay() would.
}

void collectEchoes() {
  for (int i = 0; i < SONAR_COUNT; i++) {
    uint8_t cm;
    if (echoDone[i] && echoWidth[i] < ECHO_TIMEOUT_US) {
      // speed of sound 343 m/s -> 58 us per cm round trip
      uint32_t raw = echoWidth[i] / 58;
      cm = (raw < 2 || raw > 400) ? OUT_OF_RANGE : (uint8_t)raw;
    } else {
      cm = OUT_OF_RANGE;
    }

    // Jump rejector: kills crosstalk ghosts and single bad echoes.
    if (lastGood[i] != OUT_OF_RANGE && cm != OUT_OF_RANGE) {
      int delta = (int)cm - (int)lastGood[i];
      if (delta > MAX_JUMP_CM || delta < -MAX_JUMP_CM) cm = lastGood[i];
    }

    history[i][histIdx] = cm;
    distance[i] = median3(history[i][0], history[i][1], history[i][2]);
    if (distance[i] != OUT_OF_RANGE) lastGood[i] = distance[i];
  }
  histIdx = (histIdx + 1) % 3;
}

void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(TRIG_PIN, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);

  for (int i = 0; i < SONAR_COUNT; i++) {
    pinMode(echoPins[i], INPUT);
    distance[i] = OUT_OF_RANGE;
    lastGood[i] = OUT_OF_RANGE;
    for (int j = 0; j < 3; j++) history[i][j] = OUT_OF_RANGE;
  }

  attachInterrupt(digitalPinToInterrupt(ECHO_FRONT), isrFront, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ECHO_LEFT),  isrLeft,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(ECHO_RIGHT), isrRight, CHANGE);

  Serial.println();
  Serial.println("=== SAHAYAK S05 : sonar x3, shared trigger ===");
  Serial.println("front\tleft\tright   (cm, 255 = out of range)");
}

void loop() {
  unsigned long now = millis();

  if (!waitingForEcho && now - lastPing >= PING_PERIOD_MS) {
    lastPing = now;
    firePing();
  }

  // Echo window closed - gather whatever the ISRs captured.
  if (waitingForEcho && now - lastPing >= 30) {
    waitingForEcho = false;
    collectEchoes();
  }

  if (now - lastPrint >= 250) {
    lastPrint = now;
    Serial.printf("%d\t%d\t%d\n", distance[0], distance[1], distance[2]);
  }
}

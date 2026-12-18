/* =====================================================================
   SAHAYAK — STAGE 06 — 3x HC-SR04, INTERRUPT DRIVEN
   Adds obstacle sensing. Interrupt-based, so no pulseIn(), so no
   blocking — this is the version that carries into stage 11 unchanged.

   ---------------------------------------------------------------------
   *** ECHO IS A 5V OUTPUT. IT WILL DAMAGE THE ESP32. ***
   ---------------------------------------------------------------------
   Every ECHO line needs its own divider. Three sensors, three dividers:

     ECHO ---[ 10k ]---+---[ 15k ]--- GND
                       |
                       +--> ESP32 pin      5.0 * 15/25 = 3.00V. Safe.

   TRIG is driven at 3.3V straight from IO2. Most HC-SR04 accept that.
   A few clones want a real 5V trigger — if exactly one sensor never
   responds and its wiring is right, that is the reason. Fix with a
   2N2222 or a spare MOSFET channel, not by feeding it 5V logic.

   WIRING
     all three TRIG -> IO2 (shared)     all VCC -> 5V, all GND common
     ECHO front -> divider -> IO13
     ECHO left  -> divider -> IO14
     ECHO right -> divider -> IO27

   ---------------------------------------------------------------------
   A CONTRADICTION IN YOUR HANDOFF DOC — READ THIS
   ---------------------------------------------------------------------
   Your software doc says "fire the 3 sensors SEQUENTIALLY with a 30-60ms
   gap, sequential firing is the crosstalk fix". But it also puts all
   three TRIG pins on one shared IO2. You cannot do both. One shared TRIG
   physically fires all three at the same instant.

   And you have no spare GPIOs to split them — after gas, I2C, LoRa,
   motors, encoders and the echoes, the DevKit V1 is full. IO34/35/36/39
   are input-only so they cannot help, and IO1/IO3 are the Pi's serial.

   Practical answer for a 15-day deadline: keep the shared TRIG, fire all
   three together, and MOUNT THEM AT LEAST 60 DEGREES APART so the beam
   cones (~15 deg each) barely overlap. With that spacing, crosstalk is
   mostly theoretical. Test it in this stage — that is what the pass
   criterion below is for.

   If you DO see crosstalk, cheapest fixes in order:
     1. angle them further apart / add foam collars between them
     2. drop to 2 sonars (front + one side), free a pin, split the TRIGs
     3. 74HC138 3-to-8 demux driven by 2 pins — proper fix, needs a part

   ---------------------------------------------------------------------
   PASS: wave a hand, distance tracks it smoothly. Point all three at
   open space: no reading should flicker between ~20cm and ~200cm.
   Flicker in open space IS crosstalk. Consistent 255 = no echo = fine.
   ===================================================================== */

#define PIN_TRIG   2
#define PIN_ECHO_F 13
#define PIN_ECHO_L 14
#define PIN_ECHO_R 27

#define CYCLE_MS      60      // 60ms between pings. ~16Hz. Do not go
                              // faster or the previous ping's echoes
                              // are still bouncing round the room.
#define TIMEOUT_US    25000UL // ~4.3m. Beyond that we call it "no echo".
#define MAX_CM        400
#define NO_ECHO       255     // sentinel, matches the telemetry byte

const uint8_t echoPins[3] = { PIN_ECHO_F, PIN_ECHO_L, PIN_ECHO_R };
const char*   echoName[3] = { "front", "left ", "right" };

volatile uint32_t riseUs[3]  = {0,0,0};
volatile uint32_t widthUs[3] = {0,0,0};
volatile bool     gotEcho[3] = {false,false,false};

uint8_t distCm[3] = {NO_ECHO, NO_ECHO, NO_ECHO};
uint32_t pingAt = 0;
bool waiting = false;

// One handler per pin. digitalRead in an IRAM ISR is fine on ESP32.
void IRAM_ATTR echoISR(int i) {
  if (digitalRead(echoPins[i])) {
    riseUs[i] = micros();
  } else if (riseUs[i]) {
    widthUs[i] = micros() - riseUs[i];
    gotEcho[i] = true;
    riseUs[i] = 0;
  }
}
void IRAM_ATTR isr0() { echoISR(0); }
void IRAM_ATTR isr1() { echoISR(1); }
void IRAM_ATTR isr2() { echoISR(2); }

void firePing() {
  for (int i = 0; i < 3; i++) { gotEcho[i] = false; riseUs[i] = 0; }
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(3);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);          // the datasheet's 10us trigger pulse.
  digitalWrite(PIN_TRIG, LOW);    // 10us of blocking is acceptable.
  pingAt = micros();
  waiting = true;
}

void collect() {
  for (int i = 0; i < 3; i++) {
    if (gotEcho[i]) {
      uint32_t w = widthUs[i];
      uint32_t cm = w / 58UL;                    // speed of sound, round trip
      distCm[i] = (cm == 0 || cm > MAX_CM) ? NO_ECHO : (uint8_t)cm;
    } else {
      distCm[i] = NO_ECHO;                       // timed out = clear ahead
    }
  }
}

void setup() {
  Serial.begin(115200); delay(300);
  pinMode(PIN_TRIG, OUTPUT);
  digitalWrite(PIN_TRIG, LOW);
  for (int i = 0; i < 3; i++) pinMode(echoPins[i], INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_ECHO_F), isr0, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ECHO_L), isr1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ECHO_R), isr2, CHANGE);
  Serial.println(F("\n=== SAHAYAK stage 06 : sonar x3 ==="));
  Serial.println(F("255 = no echo (clear). Watch for flicker in open space.\n"));
}

void loop() {
  static uint32_t last = 0;

  if (!waiting && millis() - last >= CYCLE_MS) {
    last = millis();
    firePing();
  }
  if (waiting && (micros() - pingAt) > TIMEOUT_US) {
    waiting = false;
    collect();
  }

  static uint32_t t = 0;
  if (millis() - t < 200) return;
  t = millis();

  uint8_t mn = 255;
  for (int i = 0; i < 3; i++) if (distCm[i] < mn) mn = distCm[i];

  for (int i = 0; i < 3; i++) Serial.printf("%s=%3u  ", echoName[i], distCm[i]);
  Serial.printf("| min=%3u %s\n", mn, (mn < 30) ? "*** FORWARD VETO ***" : "");
}

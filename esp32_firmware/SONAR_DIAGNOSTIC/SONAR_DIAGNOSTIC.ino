/* =====================================================================
   SAHAYAK - HC-SR04 SONAR DIAGNOSTIC
   Tests the three sonars one at a time, with raw numbers instead of
   filtered distances. Use this to find out WHY front and right read 255.

   This sketch does NOT use the median filter or the jump rejector, so
   what you see is exactly what the pin sees. Nothing is hidden.

   ---------------------------------------------------------------------
   WIRING - unchanged, keep everything as it is

     All three VCC  -> 5V rail   (HC-SR04 does NOT work on 3.3V)
     All three GND  -> GND rail
     All three TRIG -> G2        (one shared wire, no divider)
     front ECHO -> divider -> G13
     left  ECHO -> divider -> G14
     right ECHO -> divider -> G27

   The divider wire to the ESP32 must come from the MIDDLE point between
   the two 10k resistors, not from the sensor side.

   ---------------------------------------------------------------------
   WHAT EACH TEST TELLS YOU

   TEST 1 - IDLE PIN LEVEL (no pinging, just watching the pin)
     all LOW            = normal, pin is connected and quiet
     all HIGH           = stuck high. Divider wired wrong, or ECHO is
                          feeding 5V straight in, or the sensor is faulty
     mixture HIGH/LOW   = the pin is FLOATING - nothing is really
                          connected to it. This is the usual cause of a
                          reading that jumps between 255 and random small
                          numbers

   TEST 2 - TRIG PIN CHECK
     Toggles G2 and confirms the ESP32 can actually drive it. If this
     fails the pin is damaged or something else is holding it down.

   TEST 3 - RAW ECHO PULSE, one sensor at a time
     Prints the echo pulse width in MICROSECONDS, before any maths.
       0 us          = the sensor never answered. No power, TRIG not
                       reaching it, or ECHO not connected
       150-23000 us  = working. Divide by 58 to get centimetres
       over 25000 us = out of range, or the sensor is in a bad state

   ---------------------------------------------------------------------
   SERIAL: 115200 baud, line ending "New Line"
     1  test FRONT only      2  test LEFT only     3  test RIGHT only
     a  test all three       i  idle pin level test
     t  trigger pin test     h  help
   ===================================================================== */

#define TRIG_PIN    2
#define ECHO_FRONT 13
#define ECHO_LEFT  14
#define ECHO_RIGHT 27

#define ECHO_TIMEOUT_US 30000UL

const uint8_t echoPins[3]  = { ECHO_FRONT, ECHO_LEFT, ECHO_RIGHT };
const char*   sonarName[3] = { "FRONT", "LEFT ", "RIGHT" };
const uint8_t echoGpio[3]  = { 13, 14, 27 };

int  activeSensor = -1;          // -1 = all
unsigned long tLast = 0;

// ---------------------------------------------------------------------
void idleLevelTest() {
  Serial.println();
  Serial.println("--- TEST 1: IDLE PIN LEVEL (not pinging) ---");
  Serial.println("Watching each ECHO pin 200 times with no trigger.");
  Serial.println();

  for (int i = 0; i < 3; i++) {
    int high = 0;
    for (int n = 0; n < 200; n++) {
      if (digitalRead(echoPins[i])) high++;
      delayMicroseconds(500);
    }
    int low = 200 - high;

    Serial.printf("%s (G%d)  HIGH %3d / LOW %3d   ->  ",
                  sonarName[i], echoGpio[i], high, low);

    if (high == 0) {
      Serial.println("LOW always - normal, pin looks connected");
    } else if (high == 200) {
      Serial.println("STUCK HIGH - divider wrong, or 5V reaching the pin");
    } else if (high > 180) {
      Serial.println("mostly HIGH - suspicious, check the divider");
    } else {
      Serial.println("FLOATING - nothing connected to this pin");
    }
  }
  Serial.println("--------------------------------------------");
  Serial.println();
}

// ---------------------------------------------------------------------
void trigPinTest() {
  Serial.println();
  Serial.println("--- TEST 2: TRIGGER PIN ---");

  pinMode(TRIG_PIN, OUTPUT);

  digitalWrite(TRIG_PIN, LOW);
  delay(5);
  int readLow = digitalRead(TRIG_PIN);

  digitalWrite(TRIG_PIN, HIGH);
  delay(5);
  int readHigh = digitalRead(TRIG_PIN);

  digitalWrite(TRIG_PIN, LOW);

  Serial.printf("G%d driven LOW  -> reads %d\n", TRIG_PIN, readLow);
  Serial.printf("G%d driven HIGH -> reads %d\n", TRIG_PIN, readHigh);

  if (readLow == 0 && readHigh == 1) {
    Serial.println("-> TRIG pin is working correctly.");
    Serial.println("   If sensors still fail, the TRIG WIRE is the");
    Serial.println("   problem, not the pin. Check the jumper from G2");
    Serial.println("   to the shared row, and each sensor's TRIG wire.");
  } else {
    Serial.println("-> TRIG PIN IS NOT RESPONDING.");
    Serial.println("   Something is holding it. Unplug the TRIG jumper");
    Serial.println("   and run this test again. If it passes with the");
    Serial.println("   wire out, one sensor is pulling the line down.");
  }
  Serial.println("---------------------------");
  Serial.println();
}

// ---------------------------------------------------------------------
// Fire the shared trigger once, then measure ONE echo pin.
unsigned long measureOne(int idx) {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(4);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  return pulseIn(echoPins[idx], HIGH, ECHO_TIMEOUT_US);
}

void printReading(int idx) {
  unsigned long us = measureOne(idx);

  Serial.printf("%s (G%-2d)  raw %6lu us  ",
                sonarName[idx], echoGpio[idx], us);

  if (us == 0) {
    Serial.println("NO ECHO - sensor never answered");
  } else if (us < 100) {
    Serial.println("pulse too short - noise, not a real echo");
  } else if (us > 25000) {
    Serial.printf("%4lu cm  (out of range)\n", us / 58);
  } else {
    Serial.printf("%4lu cm  OK\n", us / 58);
  }
}

// ---------------------------------------------------------------------
void printHelp() {
  Serial.println();
  Serial.println("  1 = FRONT only    2 = LEFT only    3 = RIGHT only");
  Serial.println("  a = all three     i = idle level   t = trig pin");
  Serial.println("  h = help");
  Serial.println();
  Serial.println("Hold your hand 20-30 cm in front of the sensor being");
  Serial.println("tested and watch whether the number changes.");
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(400);

  pinMode(TRIG_PIN, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);
  for (int i = 0; i < 3; i++) pinMode(echoPins[i], INPUT);

  Serial.println();
  Serial.println("=============================================");
  Serial.println("  SAHAYAK : HC-SR04 sonar diagnostic");
  Serial.println("=============================================");
  Serial.printf("TRIG on G%d (shared)   ECHO on G13 G14 G27\n", TRIG_PIN);
  Serial.println();
  Serial.println("Raw values only. No filtering, nothing hidden.");

  idleLevelTest();
  trigPinTest();
  printHelp();

  Serial.println("Now pinging all three, one per line, twice a second.");
  Serial.println();
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case '1': activeSensor = 0; Serial.println("\n>> FRONT only\n"); break;
      case '2': activeSensor = 1; Serial.println("\n>> LEFT only\n");  break;
      case '3': activeSensor = 2; Serial.println("\n>> RIGHT only\n"); break;
      case 'a': case 'A': activeSensor = -1; Serial.println("\n>> all three\n"); break;
      case 'i': case 'I': idleLevelTest(); break;
      case 't': case 'T': trigPinTest();   break;
      case 'h': case 'H': printHelp();     break;
    }
  }

  if (millis() - tLast < 500) return;
  tLast = millis();

  if (activeSensor >= 0) {
    printReading(activeSensor);
  } else {
    for (int i = 0; i < 3; i++) {
      printReading(i);
      delay(60);            // gap so one ping does not bleed into the next
    }
    Serial.println();
  }
}

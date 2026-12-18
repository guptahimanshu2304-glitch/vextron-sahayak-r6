/* =====================================================================
   SAHAYAK - NEO-6M GPS TEST
   Standalone. Unplug the other sensors for this, fewer variables.

   In the final robot GPS lives on the Raspberry Pi, not the ESP32.
   This is a bench test to answer one question before demo day: does
   this module get a fix, and how long does it take? Cold start can be
   5 to 15 minutes, and indoors it may never fix at all. Better to find
   that out now.
   ---------------------------------------------------------------------

   WIRING
     GPS VCC -> 5V rail        (the NEO-6M board has its own regulator)
     GPS GND -> GND rail
     GPS TX  -> [10k] -> G16 -> [10k] -> GND      (divider)
     GPS RX  -> G17            (direct, no divider needed)

   TX GOES TO RX AND RX GOES TO TX. Crossed, never straight across.
   The module's TX is its output, so it feeds the ESP32's receive pin.

   Why the divider on TX: most NEO-6M boards output 3.3V logic and would
   be fine direct, but some clones output 5V. The divider costs two
   resistors and removes the risk. G17 to GPS RX needs nothing because
   3.3V from the ESP32 is a valid high for the module.

   ---------------------------------------------------------------------
   THE ANTENNA MUST SEE SKY
   This is the part people get wrong. GPS signals do not pass through
   concrete. Indoors on a lab bench you will very likely get ZERO
   satellites forever, and conclude the module is broken when it is not.

   Put the ceramic patch antenna on a windowsill facing out, or take the
   laptop outside. Antenna flat, metal side down, sky above it.

   FIRST FIX TAKES TIME. A module that has never had a fix must download
   the satellite almanac, which takes 30 to 60 seconds of clean signal
   minimum, often several minutes. After that, later fixes take seconds
   because the data is cached - but only if the module keeps power or
   has a working backup battery.

   ---------------------------------------------------------------------
   NO LIBRARY NEEDED. This sketch parses the NMEA sentences itself, so
   there is nothing to install. TinyGPS++ comes later on the Pi side.

   ---------------------------------------------------------------------
   SERIAL: 115200 baud, line ending "New Line"
     r  toggle raw NMEA view - shows exactly what the module sends
     s  satellite and fix summary
     h  help
   ===================================================================== */

#define GPS_RX_PIN 16      // ESP32 receives here <- GPS TX
#define GPS_TX_PIN 17      // ESP32 transmits here -> GPS RX
#define GPS_BAUD   9600    // NEO-6M default

HardwareSerial GPS(2);     // UART2

bool     rawMode = false;
char     line[128];
uint8_t  lineIdx = 0;

// parsed state
bool     haveFix = false;
int      satsInView = 0, satsUsed = 0;
float    latitude = 0, longitude = 0, altitude = 0, hdop = 0;
char     timeUTC[16] = "--:--:--";
uint32_t sentenceCount = 0, badChecksum = 0;
unsigned long tStatus = 0, firstFixMs = 0;

// NMEA checksum is the XOR of everything between $ and *
bool checksumOk(const char* s) {
  const char* star = strchr(s, '*');
  if (!star || strlen(star) < 3) return false;
  uint8_t calc = 0;
  for (const char* p = s + 1; p < star; p++) calc ^= (uint8_t)*p;
  uint8_t given = (uint8_t)strtol(star + 1, nullptr, 16);
  return calc == given;
}

// NMEA gives ddmm.mmmm - degrees and decimal MINUTES, not decimal
// degrees. Feeding the raw number into a map puts you in the wrong
// country. This converts properly.
float nmeaToDegrees(const char* val, const char* hemi) {
  if (!val || !*val) return 0;
  float raw = atof(val);
  int deg = (int)(raw / 100);
  float min = raw - (deg * 100);
  float dec = deg + min / 60.0f;
  if (hemi && (*hemi == 'S' || *hemi == 'W')) dec = -dec;
  return dec;
}

// split a sentence into comma-separated fields
int splitFields(char* s, char* out[], int maxFields) {
  int n = 0;
  char* p = s;
  out[n++] = p;
  while (*p && n < maxFields) {
    if (*p == ',') { *p = 0; out[n++] = p + 1; }
    p++;
  }
  return n;
}

void parseSentence(char* s) {
  sentenceCount++;
  if (!checksumOk(s)) { badChecksum++; return; }

  char work[128];
  strncpy(work, s, sizeof(work) - 1);
  work[sizeof(work) - 1] = 0;

  char* f[24];
  int n = splitFields(work, f, 24);
  if (n < 2) return;

  // GGA: fix quality, satellites used, altitude
  if (strstr(f[0], "GGA") && n >= 10) {
    if (f[1][0]) {
      snprintf(timeUTC, sizeof(timeUTC), "%.2s:%.2s:%.2s", f[1], f[1] + 2, f[1] + 4);
    }
    int quality = atoi(f[6]);
    haveFix   = (quality > 0);
    satsUsed  = atoi(f[7]);
    hdop      = atof(f[8]);
    altitude  = atof(f[9]);
    if (haveFix) {
      latitude  = nmeaToDegrees(f[2], f[3]);
      longitude = nmeaToDegrees(f[4], f[5]);
      if (firstFixMs == 0) {
        firstFixMs = millis();
        Serial.println();
        Serial.println("*********************************************");
        Serial.printf("  FIRST FIX after %lu seconds\n", firstFixMs / 1000);
        Serial.println("*********************************************");
        Serial.println();
      }
    }
  }
  // GSV: how many satellites the receiver can see at all
  else if (strstr(f[0], "GSV") && n >= 4) {
    satsInView = atoi(f[3]);
  }
}

void printStatus() {
  Serial.println();
  Serial.println("--- GPS STATUS ---");
  Serial.printf("sentences received : %lu\n", (unsigned long)sentenceCount);
  Serial.printf("bad checksums      : %lu\n", (unsigned long)badChecksum);
  Serial.printf("satellites in view : %d\n", satsInView);
  Serial.printf("satellites used    : %d\n", satsUsed);
  Serial.printf("fix                : %s\n", haveFix ? "YES" : "no");
  if (haveFix) {
    Serial.printf("latitude           : %.6f\n", latitude);
    Serial.printf("longitude          : %.6f\n", longitude);
    Serial.printf("altitude           : %.1f m\n", altitude);
    Serial.printf("HDOP               : %.1f  (under 2 is good)\n", hdop);
    Serial.printf("time UTC           : %s\n", timeUTC);
    Serial.printf("time to first fix  : %lu s\n", firstFixMs / 1000);
    Serial.println();
    Serial.printf("Paste into a map:  %.6f, %.6f\n", latitude, longitude);
  }
  Serial.println();

  if (sentenceCount == 0) {
    Serial.println("NO DATA AT ALL from the module. That is a wiring fault,");
    Serial.println("not a satellite problem. Check, in order:");
    Serial.println("  1. TX and RX crossed? GPS TX must go to G16.");
    Serial.println("  2. Is VCC actually on the 5V rail?");
    Serial.println("  3. Is GND connected?");
    Serial.println("  4. Some clones run at 4800 baud - try changing");
    Serial.println("     GPS_BAUD to 4800 and reflashing.");
  } else if (!haveFix) {
    Serial.println("Module IS talking, so the wiring is fine. It just has");
    Serial.println("no satellites yet. This is normal indoors.");
    Serial.println("  - Put the antenna on a windowsill facing outward,");
    Serial.println("    or take it outside.");
    Serial.println("  - First fix needs 30-60s of clean sky minimum, and");
    Serial.println("    often several minutes on a brand new module.");
    Serial.println("  - Antenna flat, metal side down, sky above.");
  }
  Serial.println("------------------");
  Serial.println();
}

void printHelp() {
  Serial.println();
  Serial.println("  r = toggle raw NMEA view   s = status   h = help");
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(300);
  GPS.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);

  Serial.println();
  Serial.println("========================================");
  Serial.println("  SAHAYAK : NEO-6M GPS test");
  Serial.println("========================================");
  Serial.printf("UART2  RX=G%d (from GPS TX)  TX=G%d (to GPS RX)  %d baud\n",
                GPS_RX_PIN, GPS_TX_PIN, GPS_BAUD);
  Serial.println();
  Serial.println("The module's own LED tells you a lot:");
  Serial.println("  not blinking = no fix yet");
  Serial.println("  blinking 1Hz = FIX ACQUIRED");
  Serial.println();
  Serial.println("PUT THE ANTENNA WHERE IT CAN SEE SKY. Indoors you will");
  Serial.println("very likely get zero satellites no matter how long you");
  Serial.println("wait, and that is not a fault.");
  printHelp();
  Serial.println("t(s)  sentences  inView  used  fix  lat         lon");
}

void loop() {
  // ---- read NMEA, one character at a time, non-blocking ----
  while (GPS.available()) {
    char c = GPS.read();
    if (rawMode) Serial.write(c);

    if (c == '\n' || c == '\r') {
      if (lineIdx > 6) { line[lineIdx] = 0; parseSentence(line); }
      lineIdx = 0;
    } else if (lineIdx < sizeof(line) - 1) {
      line[lineIdx++] = c;
    }
  }

  // ---- commands ----
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'r' || c == 'R') {
      rawMode = !rawMode;
      Serial.println();
      Serial.println(rawMode
        ? "RAW NMEA ON - every character the module sends"
        : "RAW NMEA OFF");
      Serial.println();
    } else if (c == 's' || c == 'S') {
      printStatus();
    } else if (c == 'h' || c == 'H') {
      printHelp();
    }
  }

  if (rawMode) return;

  // ---- table, once a second ----
  unsigned long now = millis();
  if (now - tStatus < 1000) return;
  tStatus = now;

  Serial.printf("%4lu  %9lu  %6d  %4d  %3s  ",
                now / 1000, (unsigned long)sentenceCount,
                satsInView, satsUsed, haveFix ? "YES" : "no");
  if (haveFix) Serial.printf("%.6f  %.6f", latitude, longitude);
  else         Serial.print("   ---         ---");

  if (sentenceCount == 0 && now > 5000) Serial.print("   NO DATA - check wiring");
  Serial.println();
}

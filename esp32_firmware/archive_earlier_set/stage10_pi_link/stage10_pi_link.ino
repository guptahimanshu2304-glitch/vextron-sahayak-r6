/* =====================================================================
   SAHAYAK — STAGE 10 — FRAMED SERIAL LINK TO THE PI 5
   No sensors in this sketch. It sends fake telemetry and accepts real
   commands, so you can prove the framing, the CRC and the timeout
   behaviour without any sensor noise in the way.

   WIRING: one USB cable, ESP32 -> Pi 5. Pi sees /dev/ttyUSB0
   (CP2102) or /dev/ttyACM0 (some boards). 115200 8N1.

   ---------------------------------------------------------------------
   *** FROM THIS STAGE ON: NO Serial.print() ANYWHERE. EVER. ***
   ---------------------------------------------------------------------
   UART0 is now a binary protocol channel. One stray debug string
   corrupts the stream and the Pi starts dropping frames. You will blame
   the cable. It is not the cable.

   Use LOGF() below, which wraps text in a proper 0x85 frame. Any debug
   you need goes through it or it does not exist.

   ---------------------------------------------------------------------
   FRAME:  A5 5A | LEN | TYPE | SEQ | PAYLOAD[LEN] | CRC_L | CRC_H
   CRC16-CCITT (poly 0x1021, init 0xFFFF) over TYPE..PAYLOAD.
   7 bytes overhead. LEN max 64.
   ---------------------------------------------------------------------

   PASS: run pi_link_test.py on the Pi. Zero CRC failures over 60s.
   Then unplug the USB — the ESP32 must report SAFE_STOP within 1s
   (watch the onboard LED: it goes to a fast blink).
   ===================================================================== */

#define MAGIC0 0xA5
#define MAGIC1 0x5A
#define MAX_PAYLOAD 64

// Pi -> ESP32
#define CMD_DRIVE       0x01
#define CMD_ESTOP       0x02
#define CMD_CLEAR_ESTOP 0x03
#define CMD_PING        0x04
// ESP32 -> Pi
#define TLM_FAST        0x81
#define TLM_SLOW        0x82
#define EVT             0x83
#define ACK             0x84
#define LOGMSG          0x85

#define PI_TIMEOUT_MS   1000
#define PI_DEGRADE_MS   300
#define LED_PIN         2

uint16_t crc16(const uint8_t* d, size_t n) {
  uint16_t c = 0xFFFF;
  while (n--) {
    c ^= (uint16_t)(*d++) << 8;
    for (int i = 0; i < 8; i++)
      c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
  }
  return c;
}

uint8_t txSeq = 0;

void sendFrame(uint8_t type, const uint8_t* pl, uint8_t len) {
  uint8_t buf[MAX_PAYLOAD + 2];
  buf[0] = type; buf[1] = txSeq++;
  if (len) memcpy(&buf[2], pl, len);
  uint16_t c = crc16(buf, len + 2);
  Serial.write(MAGIC0); Serial.write(MAGIC1);
  Serial.write(len);
  Serial.write(buf, len + 2);
  Serial.write((uint8_t)(c & 0xFF));
  Serial.write((uint8_t)(c >> 8));
}

// the ONLY legal way to print anything from here on
void LOGF(const char* fmt, ...) {
  char b[MAX_PAYLOAD];
  va_list ap; va_start(ap, fmt);
  int n = vsnprintf(b, sizeof(b), fmt, ap);
  va_end(ap);
  if (n > 0) sendFrame(LOGMSG, (uint8_t*)b, (uint8_t)min(n, MAX_PAYLOAD));
}

// ---------------- receiver state machine ----------------
enum RxState { WAIT_M0, WAIT_M1, WAIT_LEN, WAIT_BODY };
RxState rxs = WAIT_M0;
uint8_t rxLen = 0, rxBuf[MAX_PAYLOAD + 4], rxIdx = 0;

uint32_t lastPiMs = 0;
int8_t   reqThrottle = 0, reqSteer = 0;
bool     estop = false;
uint32_t goodFrames = 0, badCrc = 0;

void handleFrame(uint8_t type, uint8_t seq, uint8_t* pl, uint8_t len) {
  lastPiMs = millis();
  goodFrames++;
  switch (type) {
    case CMD_DRIVE:
      if (len >= 2) { reqThrottle = (int8_t)pl[0]; reqSteer = (int8_t)pl[1]; }
      break;
    case CMD_ESTOP:
      estop = true; reqThrottle = reqSteer = 0;
      LOGF("ESTOP latched");
      break;
    case CMD_CLEAR_ESTOP:
      if (reqThrottle == 0 && reqSteer == 0) { estop = false; LOGF("ESTOP cleared"); }
      else LOGF("clear refused: throttle not zero");
      break;
    case CMD_PING: {
      uint8_t a[2] = { seq, 0 };
      sendFrame(ACK, a, 2);
      break;
    }
  }
}

void pollSerial() {
  while (Serial.available()) {
    uint8_t b = Serial.read();
    switch (rxs) {
      case WAIT_M0: if (b == MAGIC0) rxs = WAIT_M1; break;
      case WAIT_M1: rxs = (b == MAGIC1) ? WAIT_LEN : WAIT_M0; break;
      case WAIT_LEN:
        if (b > MAX_PAYLOAD) { rxs = WAIT_M0; break; }
        rxLen = b; rxIdx = 0; rxs = WAIT_BODY; break;
      case WAIT_BODY:
        rxBuf[rxIdx++] = b;
        if (rxIdx == rxLen + 4) {            // type+seq+payload+crc16
          uint16_t got = rxBuf[rxLen + 2] | (rxBuf[rxLen + 3] << 8);
          if (got == crc16(rxBuf, rxLen + 2))
            handleFrame(rxBuf[0], rxBuf[1], &rxBuf[2], rxLen);
          else badCrc++;
          rxs = WAIT_M0;                     // resync either way
        }
        break;
    }
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  delay(200);
  lastPiMs = millis();
  LOGF("stage10 up, waiting for Pi");
}

void loop() {
  pollSerial();

  uint32_t since = millis() - lastPiMs;
  bool safeStop = (since > PI_TIMEOUT_MS) || estop;
  bool degraded = (since > PI_DEGRADE_MS);

  // LED: slow = healthy, fast = link lost
  static uint32_t lt = 0; static bool on = false;
  uint32_t period = safeStop ? 100 : 800;
  if (millis() - lt >= period) { lt = millis(); on = !on; digitalWrite(LED_PIN, on); }

  // fake TLM_FAST at 10Hz
  static uint32_t tf = 0;
  if (millis() - tf >= 100) {
    tf = millis();
    uint8_t p[12];
    p[0] = 120; p[1] = 200; p[2] = 255;              // sonar
    int16_t hdg = 901; memcpy(&p[3], &hdg, 2);       // 90.1 deg
    p[5] = 2; p[6] = 1;                              // pitch, roll
    p[7] = safeStop ? 0 : reqThrottle;
    p[8] = safeStop ? 0 : reqThrottle;
    uint16_t flags = (safeStop ? 1 : 0) | (degraded ? 2 : 0) | (estop ? 4 : 0);
    memcpy(&p[9], &flags, 2);
    p[11] = 0;
    sendFrame(TLM_FAST, p, 12);
  }

  // fake TLM_SLOW at 1Hz
  static uint32_t ts = 0;
  if (millis() - ts >= 1000) {
    ts = millis();
    uint8_t p[10] = {0};
    uint16_t v = 11400; memcpy(&p[0], &v, 2);
    sendFrame(TLM_SLOW, p, 10);
  }

  // report link health once a second, through LOGF only
  static uint32_t tl = 0;
  if (millis() - tl >= 5000) {
    tl = millis();
    LOGF("frames=%lu badcrc=%lu %s", goodFrames, badCrc,
         safeStop ? "SAFE_STOP" : (degraded ? "DEGRADED" : "ACTIVE"));
  }
}

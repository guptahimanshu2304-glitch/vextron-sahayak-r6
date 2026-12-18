/* =====================================================================
   SAHAYAK — STAGE 11 — FULL ESP32 FIRMWARE
   Everything from stages 01-10, one cooperative scheduler, one failsafe
   state machine. This is the flight firmware.

   Do NOT start here. If you have not passed stages 01-10 individually,
   this file will fail and you will have no idea which of nine subsystems
   caused it. That is the whole reason for the ladder.

   ---------------------------------------------------------------------
   PIN MAP (authoritative for this file)
   ---------------------------------------------------------------------
     IO34 MQ-6      IO35 MQ-135    IO36 MQ-4      IO39 MQ-7 sense
     IO15 MQ-7 heater gate (MOSFET, 10k pulldown REQUIRED)
     IO21 SDA       IO22 SCL       (MPU6050 0x68, BME280 0x76)
     IO2  sonar TRIG (shared)
     IO13 echo front  IO14 echo left  IO27 echo right   (all via 10k/15k)
     IO16 encoder L   IO17 encoder R
     IO25 PWM L   IO26 DIR L   IO32 PWM R   IO33 DIR R  (10k pulldowns!)
     IO5 LoRa NSS  IO18 SCK  IO19 MISO  IO23 MOSI  IO4 DIO0
     UART0 (USB) = Pi link. NOTHING ELSE MAY PRINT ON IT.

     GPS is on the Pi 5, not here. Lat/lon arrive over the serial link
     and are relayed out over LoRa.

   ---------------------------------------------------------------------
   AUTONOMY: teleoperated only, with assisted obstacle stop.
   No autonomous navigation. Dead reckoning at ~0.09 m/m of error cannot
   support path planning, and a robot that loses itself inside a
   collapsed building is worse than no robot. Perception is advisory.
   ---------------------------------------------------------------------

   PRIORITY (hard-coded, never reorder):
     ESTOP > tilt/battery > obstacle veto > Pi drive > LoRa drive
   ===================================================================== */

#include <Wire.h>
#include <SPI.h>
#include <LoRa.h>
#include <Preferences.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_BME280.h>
#include <esp_task_wdt.h>

// ===================== PINS =====================
#define PIN_MQ6 34
#define PIN_MQ135 35
#define PIN_MQ4 36
#define PIN_MQ7 39
#define PIN_MQ7_HEAT 15
#define PIN_TRIG 2
#define PIN_ECHO_F 13
#define PIN_ECHO_L 14
#define PIN_ECHO_R 27
#define PIN_ENC_L 16
#define PIN_ENC_R 17
#define PIN_PWM_L 25
#define PIN_DIR_L 26
#define PIN_PWM_R 32
#define PIN_DIR_R 33
#define PIN_LORA_NSS 5
#define PIN_LORA_DIO0 4

// ===================== TUNABLES =====================
#define VC 5.0f
#define DIV_SCALE 1.66667f            // 10k/15k divider
#define RL_OHMS 1000.0f               // MEASURE YOURS

#define OBSTACLE_STOP_CM 30           // forward veto distance (Pi control)
#define OBSTACLE_STOP_LORA_CM 50      // wider veto when driving over LoRa
#define LORA_THROTTLE_CAP 40          // % — LoRa latency is ~100ms+1s
#define TILT_LIMIT_DEG 45
#define PI_DEGRADE_MS 300
#define PI_TIMEOUT_MS 1000
#define LORA_TIMEOUT_MS 3000
#define WDT_SECONDS 2

#define PWM_FREQ 20000
#define PWM_RES 10
#define PWM_MAX 1023
#define RAMP_PER_TICK 25
#define DEADBAND 8

#define TICKS_PER_REV 990.0f          // MEASURE (stage 07)
#define WHEEL_DIA_MM 65.0f            // MEASURE

// ===================== PROTOCOL =====================
#define MAGIC0 0xA5
#define MAGIC1 0x5A
#define MAX_PAYLOAD 64
#define CMD_DRIVE 0x01
#define CMD_ESTOP 0x02
#define CMD_CLEAR_ESTOP 0x03
#define CMD_PING 0x04
#define CMD_POS 0x07                  // Pi pushes GPS lat/lon down to us
#define TLM_FAST 0x81
#define TLM_SLOW 0x82
#define EVT 0x83
#define ACK 0x84
#define LOGMSG 0x85

// flags bitfield (telemetry, both links)
#define F_SAFESTOP  0x0001
#define F_DEGRADED  0x0002
#define F_ESTOP     0x0004
#define F_OBSTACLE  0x0008
#define F_TILT      0x0010
#define F_LOWBATT   0x0020
#define F_CO_VALID  0x0040
#define F_GAS_ALARM 0x0080
#define F_LORA_CTRL 0x0100

// ===================== STATE =====================
enum SysState { ST_BOOT, ST_IDLE, ST_ACTIVE, ST_DEGRADED, ST_SAFE_STOP, ST_ESTOP };
SysState state = ST_BOOT;

Preferences prefs;
Adafruit_MPU6050 mpu;
Adafruit_BME280 bme;
bool bmeOk = false, mpuOk = false;

float heading = 0, pitch = 0, roll = 0, gyroBiasZ = 0;
uint32_t lastImuUs = 0;

struct GasCh { int pin; float ro; float ppm; const char* key; float ratio, a, b; };
GasCh gas[4] = {
  { PIN_MQ4,   NAN, NAN, "ro_mq4",   4.4f, 1012.7f, -2.786f },
  { PIN_MQ6,   NAN, NAN, "ro_mq6",  10.0f, 1009.2f, -2.350f },
  { PIN_MQ7,   NAN, NAN, "ro_mq7",  27.5f,   99.042f, -1.518f },
  { PIN_MQ135, NAN, NAN, "ro_mq135", 3.6f,  110.47f, -2.862f }
};
#define G_MQ4 0
#define G_MQ6 1
#define G_MQ7 2
#define G_MQ135 3

bool heatHigh = true; uint32_t heatPhaseStart = 0; bool coValid = false;
#define HEAT_HIGH_MS 60000UL
#define HEAT_LOW_MS 90000UL
#define READ_WINDOW_MS 10000UL
#define DUTY_HIGH 1023
#define DUTY_LOW ((int)(0.0784f * 1023))   // (1.4/5)^2 — power match

volatile uint32_t riseUs[3] = {0,0,0}, widthUs[3] = {0,0,0};
volatile bool gotEcho[3] = {false,false,false};
const uint8_t echoPins[3] = { PIN_ECHO_F, PIN_ECHO_L, PIN_ECHO_R };
uint8_t distCm[3] = {255,255,255};
uint32_t pingAt = 0; bool sonarWaiting = false;

volatile int32_t tickL = 0, tickR = 0;
volatile uint32_t lastEncL = 0, lastEncR = 0;
int8_t encDirL = 1, encDirR = 1;

int reqThrottle = 0, reqSteer = 0;       // from whichever link has control
int dutyL = 0, dutyR = 0;
bool estopLatched = false, loraControl = false;
uint16_t sysFlags = 0;
float vbat = 12.0f;
int32_t posLat = 0, posLon = 0;          // pushed down by the Pi
uint8_t victimCount = 0;

uint32_t lastPiMs = 0, lastLoraRxMs = 0;
uint8_t txSeqSerial = 0, txSeqLora = 0, lastCmdSeqSeen = 0;

// ===================== SERIAL FRAMING =====================
uint16_t crc16(const uint8_t* d, size_t n) {
  uint16_t c = 0xFFFF;
  while (n--) {
    c ^= (uint16_t)(*d++) << 8;
    for (int i = 0; i < 8; i++)
      c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
  }
  return c;
}

void sendFrame(uint8_t type, const uint8_t* pl, uint8_t len) {
  uint8_t b[MAX_PAYLOAD + 2];
  b[0] = type; b[1] = txSeqSerial++;
  if (len) memcpy(&b[2], pl, len);
  uint16_t c = crc16(b, len + 2);
  Serial.write(MAGIC0); Serial.write(MAGIC1); Serial.write(len);
  Serial.write(b, len + 2);
  Serial.write((uint8_t)(c & 0xFF)); Serial.write((uint8_t)(c >> 8));
}

// The ONLY legal way to emit text. A raw Serial.print() here corrupts
// the Pi's byte stream and you will lose an evening to it.
void LOGF(const char* fmt, ...) {
  char b[MAX_PAYLOAD]; va_list ap; va_start(ap, fmt);
  int n = vsnprintf(b, sizeof(b), fmt, ap); va_end(ap);
  if (n > 0) sendFrame(LOGMSG, (uint8_t*)b, (uint8_t)min(n, MAX_PAYLOAD));
}
void sendEvent(uint8_t code, uint16_t arg) {
  uint8_t p[3] = { code, (uint8_t)(arg & 0xFF), (uint8_t)(arg >> 8) };
  sendFrame(EVT, p, 3);
}

// ===================== GAS =====================
float readAout(int pin) {
  uint32_t acc = 0;
  for (int i = 0; i < 8; i++) acc += analogReadMilliVolts(pin);
  return ((acc / 8.0f) / 1000.0f) * DIV_SCALE;
}
float rsFrom(float v) {
  if (v < 0.02f) return NAN;
  if (v > VC - 0.02f) return 0.0f;
  return RL_OHMS * (VC - v) / v;
}
float ppmFrom(float rs, const GasCh& g) {
  if (isnan(rs) || isnan(g.ro) || g.ro <= 0) return NAN;
  return g.a * powf(rs / g.ro, g.b);
}

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  #define HEAT_WRITE(d) ledcWrite(PIN_MQ7_HEAT, (d))
  #define PWM_W(p, ch, d) ledcWrite((p), (d))
#else
  #define HEAT_CH 4
  #define HEAT_WRITE(d) ledcWrite(HEAT_CH, (d))
  #define PWM_W(p, ch, d) ledcWrite((ch), (d))
#endif

void gasTask() {
  // MQ-7 heater cycle — never let this starve, it is timing critical
  uint32_t el = millis() - heatPhaseStart;
  if (heatHigh) {
    if (el >= HEAT_HIGH_MS) { heatHigh = false; heatPhaseStart = millis();
                              HEAT_WRITE(DUTY_LOW); }
  } else {
    if (el >= HEAT_LOW_MS - READ_WINDOW_MS) {
      gas[G_MQ7].ppm = ppmFrom(rsFrom(readAout(PIN_MQ7)), gas[G_MQ7]);
      coValid = !isnan(gas[G_MQ7].ppm);
    }
    if (el >= HEAT_LOW_MS) { heatHigh = true; heatPhaseStart = millis();
                             HEAT_WRITE(DUTY_HIGH); coValid = false; }
  }
  // the three constant-heater sensors
  for (int i = 0; i < 4; i++) {
    if (i == G_MQ7) continue;
    gas[i].ppm = ppmFrom(rsFrom(readAout(gas[i].pin)), gas[i]);
  }
}

// scale a ppm to a 0-255 index for the tiny LoRa packet
uint8_t gasIndex(float ppm, float full) {
  if (isnan(ppm) || ppm <= 0) return 0;
  float v = ppm / full * 255.0f;
  return (uint8_t)constrain(v, 0.0f, 255.0f);
}

// ===================== SONAR =====================
void IRAM_ATTR echoISR(int i) {
  if (digitalRead(echoPins[i])) riseUs[i] = micros();
  else if (riseUs[i]) { widthUs[i] = micros() - riseUs[i]; gotEcho[i] = true; riseUs[i] = 0; }
}
void IRAM_ATTR isrF() { echoISR(0); }
void IRAM_ATTR isrL() { echoISR(1); }
void IRAM_ATTR isrR() { echoISR(2); }

void sonarTask() {
  static uint32_t last = 0;
  if (!sonarWaiting && millis() - last >= 60) {
    last = millis();
    for (int i = 0; i < 3; i++) { gotEcho[i] = false; riseUs[i] = 0; }
    digitalWrite(PIN_TRIG, LOW); delayMicroseconds(3);
    digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10);
    digitalWrite(PIN_TRIG, LOW);
    pingAt = micros(); sonarWaiting = true;
  }
  if (sonarWaiting && (micros() - pingAt) > 25000UL) {
    sonarWaiting = false;
    for (int i = 0; i < 3; i++) {
      if (gotEcho[i]) {
        uint32_t cm = widthUs[i] / 58UL;
        distCm[i] = (cm == 0 || cm > 400) ? 255 : (uint8_t)cm;
      } else distCm[i] = 255;
    }
  }
}
uint8_t minSonar() {
  uint8_t m = 255;
  for (int i = 0; i < 3; i++) if (distCm[i] < m) m = distCm[i];
  return m;
}

// ===================== ENCODERS =====================
void IRAM_ATTR encISRL() {
  uint32_t n = micros(); if (n - lastEncL < 150) return; lastEncL = n; tickL += encDirL;
}
void IRAM_ATTR encISRR() {
  uint32_t n = micros(); if (n - lastEncR < 150) return; lastEncR = n; tickR += encDirR;
}
float odomMM() {
  noInterrupts(); int32_t l = tickL, r = tickR; interrupts();
  return ((l + r) / 2.0f / TICKS_PER_REV) * (3.14159265f * WHEEL_DIA_MM);
}

// ===================== IMU =====================
void imuTask() {
  if (!mpuOk) return;
  sensors_event_t a, g, t;
  mpu.getEvent(&a, &g, &t);
  uint32_t now = micros();
  float dt = (now - lastImuUs) / 1000000.0f;
  lastImuUs = now;
  if (dt > 0 && dt < 0.5f) {
    heading += (g.gyro.z - gyroBiasZ) * 57.2958f * dt;
    while (heading >= 360) heading -= 360;
    while (heading < 0) heading += 360;
  }
  pitch = atan2f(-a.acceleration.x,
                 sqrtf(a.acceleration.y * a.acceleration.y +
                       a.acceleration.z * a.acceleration.z)) * 57.2958f;
  roll = atan2f(a.acceleration.y, a.acceleration.z) * 57.2958f;
}

// ===================== MOTORS =====================
void applyChannel(int pwmPin, int dirPin, int ch, int duty) {
  bool fwd = (duty >= 0);
  int mag = abs(duty);
  if (mag < DEADBAND) mag = 0;
  if (mag > PWM_MAX) mag = PWM_MAX;
  digitalWrite(dirPin, fwd ? HIGH : LOW);
  PWM_W(pwmPin, ch, mag);
}
void hardStop() {
  dutyL = dutyR = 0;
  applyChannel(PIN_PWM_L, PIN_DIR_L, 0, 0);
  applyChannel(PIN_PWM_R, PIN_DIR_R, 1, 0);
}

void motorTask() {
  static uint32_t t = 0;
  if (millis() - t < 20) return;
  t = millis();

  int thr = reqThrottle, str = reqSteer;
  bool moving = (state == ST_ACTIVE || state == ST_DEGRADED);

  if (!moving) { thr = 0; str = 0; }

  // LoRa control is slower and blinder — cap it
  if (loraControl) thr = constrain(thr, -LORA_THROTTLE_CAP, LORA_THROTTLE_CAP);

  // obstacle veto: forward only. reverse and rotate always allowed, or
  // the robot can wedge itself against a wall with no way out.
  uint8_t veto = loraControl ? OBSTACLE_STOP_LORA_CM : OBSTACLE_STOP_CM;
  if (thr > 0 && distCm[0] < veto) { thr = 0; sysFlags |= F_OBSTACLE; }
  else sysFlags &= ~F_OBSTACLE;

  int l = constrain(thr + str, -100, 100);
  int r = constrain(thr - str, -100, 100);
  int tgtL = (int)(l * PWM_MAX / 100.0f);
  int tgtR = (int)(r * PWM_MAX / 100.0f);

  if (dutyL < tgtL) dutyL = min(dutyL + RAMP_PER_TICK, tgtL);
  else if (dutyL > tgtL) dutyL = max(dutyL - RAMP_PER_TICK, tgtL);
  if (dutyR < tgtR) dutyR = min(dutyR + RAMP_PER_TICK, tgtR);
  else if (dutyR > tgtR) dutyR = max(dutyR - RAMP_PER_TICK, tgtR);

  encDirL = (dutyL >= 0) ? 1 : -1;      // single-channel encoders take
  encDirR = (dutyR >= 0) ? 1 : -1;      // direction from the command

  applyChannel(PIN_PWM_L, PIN_DIR_L, 0, dutyL);
  applyChannel(PIN_PWM_R, PIN_DIR_R, 1, dutyR);
}

// ===================== FAILSAFE =====================
void failsafeTask() {
  uint32_t sincePi = millis() - lastPiMs;
  uint32_t sinceLora = millis() - lastLoraRxMs;

  sysFlags &= ~(F_TILT | F_LOWBATT | F_DEGRADED | F_SAFESTOP);

  bool tilt = mpuOk && (fabsf(pitch) > TILT_LIMIT_DEG || fabsf(roll) > TILT_LIMIT_DEG);
  bool lowBatt = (vbat < 10.5f);          // 3S: 3.5V/cell
  if (tilt) sysFlags |= F_TILT;
  if (lowBatt) sysFlags |= F_LOWBATT;

  if (estopLatched) { state = ST_ESTOP; sysFlags |= F_ESTOP | F_SAFESTOP; hardStop(); return; }

  if (tilt || lowBatt) {
    if (state != ST_SAFE_STOP) {
      sendEvent(tilt ? 0x10 : 0x11, 0);
      LOGF(tilt ? "SAFE_STOP tilt" : "SAFE_STOP battery");
    }
    state = ST_SAFE_STOP; sysFlags |= F_SAFESTOP; hardStop(); return;
  }

  // link arbitration: Pi first, LoRa as fallback
  if (sincePi < PI_DEGRADE_MS) {
    loraControl = false; state = ST_ACTIVE;
  } else if (sincePi < PI_TIMEOUT_MS) {
    loraControl = false; state = ST_DEGRADED; sysFlags |= F_DEGRADED;
  } else if (sinceLora < LORA_TIMEOUT_MS) {
    // Pi is gone but the radio still hears us. Keep driving, slowly.
    // Sensing and LoRa telemetry continue even with a dead Pi — the
    // ground station keeps getting gas and position from a brainless
    // robot, which is a real capability, and it is free.
    loraControl = true; state = ST_DEGRADED;
    sysFlags |= F_DEGRADED | F_LORA_CTRL;
  } else {
    loraControl = false;
    if (state != ST_SAFE_STOP) LOGF("SAFE_STOP both links lost");
    state = ST_SAFE_STOP; sysFlags |= F_SAFESTOP;
    reqThrottle = reqSteer = 0;
  }
}

// ===================== PI LINK RX =====================
enum RxState { WAIT_M0, WAIT_M1, WAIT_LEN, WAIT_BODY };
RxState rxs = WAIT_M0;
uint8_t rxLen = 0, rxBuf[MAX_PAYLOAD + 4], rxIdx = 0;
bool sawZeroThrottle = false;

void handleFrame(uint8_t type, uint8_t seq, uint8_t* pl, uint8_t len) {
  lastPiMs = millis();
  lastCmdSeqSeen = seq;
  switch (type) {
    case CMD_DRIVE:
      if (len >= 2) {
        int8_t t = (int8_t)pl[0], s = (int8_t)pl[1];
        if (t == 0 && s == 0) sawZeroThrottle = true;
        // after a SAFE_STOP, require one explicit zero command before
        // motion resumes. never auto-resume at the previous speed.
        if (state == ST_SAFE_STOP && !sawZeroThrottle) { t = 0; s = 0; }
        reqThrottle = t; reqSteer = s;
      }
      break;
    case CMD_ESTOP:
      estopLatched = true; reqThrottle = reqSteer = 0; hardStop();
      sendEvent(0x01, 0); break;
    case CMD_CLEAR_ESTOP:
      if (reqThrottle == 0 && reqSteer == 0) {
        estopLatched = false; sawZeroThrottle = false;
        state = ST_SAFE_STOP; LOGF("estop cleared");
      } else LOGF("clear refused, throttle nonzero");
      break;
    case CMD_PING: { uint8_t a[2] = { seq, 0 }; sendFrame(ACK, a, 2); break; }
    case CMD_POS:
      if (len >= 8) { memcpy(&posLat, pl, 4); memcpy(&posLon, pl + 4, 4); }
      break;
  }
}

void piRxTask() {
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
        if (rxIdx == rxLen + 4) {
          uint16_t got = rxBuf[rxLen + 2] | (rxBuf[rxLen + 3] << 8);
          if (got == crc16(rxBuf, rxLen + 2))
            handleFrame(rxBuf[0], rxBuf[1], &rxBuf[2], rxLen);
          rxs = WAIT_M0;
        }
        break;
    }
  }
}

// ===================== TELEMETRY OUT =====================
void tlmFastTask() {
  static uint32_t t = 0;
  if (millis() - t < 100) return;         // 10Hz
  t = millis();
  uint8_t p[12];
  p[0] = distCm[0]; p[1] = distCm[1]; p[2] = distCm[2];
  int16_t h = (int16_t)(heading * 10); memcpy(&p[3], &h, 2);
  p[5] = (int8_t)pitch; p[6] = (int8_t)roll;
  p[7] = (int8_t)(dutyL * 100 / PWM_MAX);
  p[8] = (int8_t)(dutyR * 100 / PWM_MAX);
  uint16_t f = sysFlags | (coValid ? F_CO_VALID : 0);
  memcpy(&p[9], &f, 2);
  p[11] = 0;
  sendFrame(TLM_FAST, p, 12);
}

void tlmSlowTask() {
  static uint32_t t = 0;
  if (millis() - t < 1000) return;        // 1Hz
  t = millis();
  uint8_t p[24]; memset(p, 0, sizeof(p));
  uint16_t g0 = (uint16_t)(isnan(gas[0].ppm) ? 0 : gas[0].ppm);
  uint16_t g1 = (uint16_t)(isnan(gas[1].ppm) ? 0 : gas[1].ppm);
  uint16_t g2 = (uint16_t)(isnan(gas[2].ppm) ? 0 : gas[2].ppm);
  uint16_t g3 = (uint16_t)(isnan(gas[3].ppm) ? 0 : gas[3].ppm);
  memcpy(&p[0], &g0, 2); memcpy(&p[2], &g1, 2);
  memcpy(&p[4], &g2, 2); memcpy(&p[6], &g3, 2);
  int16_t tp = bmeOk ? (int16_t)(bme.readTemperature() * 10) : 0;
  uint16_t hu = bmeOk ? (uint16_t)(bme.readHumidity() * 10) : 0;
  uint16_t pr = bmeOk ? (uint16_t)(bme.readPressure() / 100.0f) : 0;
  memcpy(&p[8], &tp, 2); memcpy(&p[10], &hu, 2); memcpy(&p[12], &pr, 2);
  int32_t odo = (int32_t)odomMM(); memcpy(&p[14], &odo, 4);
  uint16_t vb = (uint16_t)(vbat * 1000); memcpy(&p[18], &vb, 2);
  p[20] = coValid ? 1 : 0;
  sendFrame(TLM_SLOW, p, 22);
}

// ===================== LoRa =====================
void loraTxTask() {
  static uint32_t t = 0;
  if (millis() - t < 1000) return;        // 1Hz, top of the second.
  t = millis();                           // the other ~900ms is RX time —
                                          // the SX1278 is half duplex.
  uint8_t b[24]; memset(b, 0, 24);
  b[0] = 0x10;
  b[1] = txSeqLora++;
  b[2] = lastCmdSeqSeen;                  // free ACK, zero extra airtime
  memcpy(&b[3], &posLat, 4);
  memcpy(&b[7], &posLon, 4);
  b[11] = (uint8_t)(heading / 2);
  b[12] = gasIndex(gas[G_MQ4].ppm,   10000);
  b[13] = gasIndex(gas[G_MQ6].ppm,   10000);
  b[14] = gasIndex(gas[G_MQ7].ppm,    1000);
  b[15] = gasIndex(gas[G_MQ135].ppm,  1000);
  b[16] = minSonar();
  b[17] = (uint8_t)constrain((vbat - 9.0f) * 20.0f, 0.0f, 255.0f);
  uint16_t f = sysFlags | (coValid ? F_CO_VALID : 0);
  memcpy(&b[18], &f, 2);
  b[20] = victimCount;
  b[21] = (uint8_t)(millis() / 60000UL);

  LoRa.beginPacket();
  LoRa.write(b, 24);
  LoRa.endPacket(true);                   // async — do NOT block the loop
}

void loraRxTask() {
  int sz = LoRa.parsePacket();
  if (sz < 8) return;
  uint8_t b[16]; int n = 0;
  while (LoRa.available() && n < 16) b[n++] = LoRa.read();
  if ((b[0] & 0xF0) != 0x10) return;
  lastLoraRxMs = millis();
  lastCmdSeqSeen = b[1];
  uint8_t cmd = b[2];
  if (cmd == 0x01 && n >= 7) {            // drive
    if (loraControl) { reqThrottle = (int8_t)b[5]; reqSteer = (int8_t)b[6]; }
  } else if (cmd == 0x02) {
    estopLatched = true; hardStop();
  } else if (cmd == 0x03) {
    if (reqThrottle == 0 && reqSteer == 0) estopLatched = false;
  }
}

// ===================== SETUP =====================
void setup() {
  Serial.begin(115200);

  // motors FIRST, before anything can take time. pins must be defined
  // and low as early as possible. the 10k pulldowns cover the ~200ms
  // before this line runs — firmware alone cannot.
  pinMode(PIN_DIR_L, OUTPUT); digitalWrite(PIN_DIR_L, LOW);
  pinMode(PIN_DIR_R, OUTPUT); digitalWrite(PIN_DIR_R, LOW);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_PWM_L, PWM_FREQ, PWM_RES);
  ledcAttach(PIN_PWM_R, PWM_FREQ, PWM_RES);
  ledcAttach(PIN_MQ7_HEAT, 1000, PWM_RES);
#else
  ledcSetup(0, PWM_FREQ, PWM_RES); ledcAttachPin(PIN_PWM_L, 0);
  ledcSetup(1, PWM_FREQ, PWM_RES); ledcAttachPin(PIN_PWM_R, 1);
  ledcSetup(HEAT_CH, 1000, PWM_RES); ledcAttachPin(PIN_MQ7_HEAT, HEAT_CH);
#endif
  hardStop();
  HEAT_WRITE(DUTY_HIGH); heatPhaseStart = millis();

  for (int i = 0; i < 4; i++) analogSetPinAttenuation(gas[i].pin, ADC_11db);

  pinMode(PIN_TRIG, OUTPUT); digitalWrite(PIN_TRIG, LOW);
  for (int i = 0; i < 3; i++) pinMode(echoPins[i], INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_ECHO_F), isrF, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ECHO_L), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ECHO_R), isrR, CHANGE);

  pinMode(PIN_ENC_L, INPUT_PULLUP); pinMode(PIN_ENC_R, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L), encISRL, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R), encISRR, RISING);

  Wire.begin(21, 22);
  mpuOk = mpu.begin(0x68, &Wire);
  if (mpuOk) {
    mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
    mpu.setGyroRange(MPU6050_RANGE_250_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    double s = 0; int n = 0; uint32_t t0 = millis();
    while (millis() - t0 < 2000) {           // keep the robot STILL here
      sensors_event_t a, g, t; mpu.getEvent(&a, &g, &t);
      s += g.gyro.z; n++; delayMicroseconds(2000);
    }
    gyroBiasZ = n ? s / n : 0;
  }
  bmeOk = bme.begin(0x76, &Wire);
  lastImuUs = micros();

  prefs.begin("sahayak", false);
  for (int i = 0; i < 4; i++) gas[i].ro = prefs.getFloat(gas[i].key, NAN);

  LoRa.setPins(PIN_LORA_NSS, -1, PIN_LORA_DIO0);
  bool loraOk = LoRa.begin(433E6);
  if (loraOk) {
    LoRa.setSpreadingFactor(9); LoRa.setSignalBandwidth(125E3);
    LoRa.setCodingRate4(5); LoRa.setSyncWord(0x53);
    LoRa.setTxPower(17); LoRa.enableCrc();
  }

  // watchdog: fed ONLY from the main loop. never from an ISR, or a hung
  // task feeds it forever and the watchdog protects nothing.
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t wcfg = { .timeout_ms = WDT_SECONDS * 1000,
                                 .idle_core_mask = 0, .trigger_panic = true };
  esp_task_wdt_init(&wcfg);
#else
  esp_task_wdt_init(WDT_SECONDS, true);
#endif
  esp_task_wdt_add(NULL);

  lastPiMs = millis(); lastLoraRxMs = 0;
  state = ST_SAFE_STOP;
  LOGF("SAHAYAK up mpu=%d bme=%d lora=%d", mpuOk, bmeOk, loraOk);
}

// ===================== LOOP =====================
void loop() {
  esp_task_wdt_reset();          // main loop only

  piRxTask();                    // highest rate: never miss a drive cmd
  loraRxTask();
  sonarTask();
  imuTask();
  failsafeTask();                // must run before motorTask
  motorTask();
  tlmFastTask();

  static uint32_t slow = 0;
  if (millis() - slow >= 200) {  // gas ADC is slow, do not run it at 10Hz
    slow = millis();
    gasTask();
    // battery: 3S through a divider on a spare ADC, if you fit one.
    // until then this is a placeholder and F_LOWBATT never fires.
    // vbat = readBatteryVolts();
  }
  tlmSlowTask();
  loraTxTask();
}

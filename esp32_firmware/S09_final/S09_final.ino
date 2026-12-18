/* ============================================================
 * SAHAYAK - ESP32 FINAL FIRMWARE
 * Smart India Hackathon 2026 ? Disaster Management
 *
 * Everything from S01-S08 combined, plus the framed Pi protocol and
 * the failsafe state machine.
 *
 * ROLE: the ESP32 is the spinal cord. It owns motors, gas, sonar, IMU,
 * encoders and LoRa. It takes drive commands from the Pi but keeps
 * FINAL AUTHORITY over the motors - the obstacle veto and the failsafe
 * run here, so a crashed Pi cannot cause a runaway.
 *
 * NAVIGATION MODE: teleoperated with assisted obstacle stop.
 * There is no autonomous behaviour and no return-to-home. Dead
 * reckoning at ~0.09 m per metre error is not good enough to navigate
 * on, so the robot never steers itself. Perception is advisory only.
 *
 * BEFORE FLASHING:
 *   1. Put your measured Ro values into config.h.
 *   2. Put your measured TICKS_PER_WHEEL_REV into config.h.
 *   3. Confirm the 10k pulldowns on IO25/26/32/33 are fitted.
 *   4. DEBUG_HUMAN must be 0 when the Pi is connected.
 * ============================================================ */

#include <Wire.h>
#include <SPI.h>
#include <LoRa.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_BME280.h>
#include <esp_task_wdt.h>
#include "config.h"

// ============================================================
// STATE
// ============================================================
enum RobotState { ST_BOOT, ST_IDLE, ST_ACTIVE, ST_DEGRADED, ST_SAFE_STOP, ST_ESTOP };
RobotState state = ST_BOOT;

enum DriveSource { SRC_NONE, SRC_PI, SRC_LORA };
DriveSource driveSource = SRC_NONE;

struct {
  float ppm[4];            // MQ5, MQ6, MQ7, MQ135
  bool  mq7Valid;
  uint8_t sonar[3];        // front, left, right (cm, 255 = clear)
  float pitch, roll, heading;
  float tempC, humidity, pressureHpa;
  float distLeftMm, distRightMm;
  float batteryV;
  uint16_t flags;
} tlm;

// Flag bits - the ground station decodes these, keep in sync.
#define FLAG_MQ7_VALID     0x0001
#define FLAG_GAS_ALERT     0x0002
#define FLAG_OBSTACLE      0x0004
#define FLAG_TILT          0x0008
#define FLAG_PI_LINK       0x0010
#define FLAG_LORA_LINK     0x0020
#define FLAG_ESTOP         0x0040
#define FLAG_GAS_WARMUP    0x0080
#define FLAG_BATTERY_LOW   0x0100
#define FLAG_LORA_CONTROL  0x0200

Adafruit_MPU6050 mpu;
Adafruit_BME280  bme;
bool mpuOk = false, bmeOk = false;

int targetL = 0, targetR = 0, actualL = 0, actualR = 0;
int cmdThrottle = 0, cmdSteer = 0;
bool estopLatched = false;
float gyroZbias = 0;

unsigned long lastPiFrame = 0, lastLoraRx = 0;
unsigned long tLastRamp = 0, tLastSonar = 0, tLastImu = 0, tLastGas = 0;
unsigned long tLastFast = 0, tLastSlow = 0, tLastLoraTx = 0;
bool gasWarm = false;

uint8_t txSeqPi = 0, txSeqLora = 0, lastCmdSeqLora = 0;

// ============================================================
// CRC16-CCITT (0x1021, init 0xFFFF)
// ============================================================
uint16_t crc16(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint16_t)data[i] << 8;
    for (uint8_t b = 0; b < 8; b++)
      crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
  }
  return crc;
}

// ============================================================
// PI SERIAL PROTOCOL
// Frame: A5 5A | LEN | TYPE | SEQ | PAYLOAD | CRC_L | CRC_H
// CRC covers TYPE..PAYLOAD.
// ============================================================
void sendFrame(uint8_t type, const uint8_t* payload, uint8_t len) {
#if DEBUG_HUMAN
  return;   // suppress binary while bench testing in text mode
#endif
  uint8_t buf[FRAME_MAX_LEN + 8];
  uint8_t i = 0;
  buf[i++] = FRAME_MAGIC_1;
  buf[i++] = FRAME_MAGIC_2;
  buf[i++] = len;
  uint8_t crcStart = i;
  buf[i++] = type;
  buf[i++] = txSeqPi++;
  for (uint8_t n = 0; n < len; n++) buf[i++] = payload[n];
  uint16_t c = crc16(&buf[crcStart], (size_t)(i - crcStart));
  buf[i++] = c & 0xFF;
  buf[i++] = c >> 8;
  Serial.write(buf, i);
}

// All debug output goes through here. Never call Serial.print() directly
// once the Pi is attached - a stray string desyncs the framer.
void logMsg(const char* s) {
#if DEBUG_HUMAN
  Serial.println(s);
#else
  sendFrame(MSG_LOG, (const uint8_t*)s, (uint8_t)min((size_t)FRAME_MAX_LEN, strlen(s)));
#endif
}

void sendEvent(uint8_t code, uint16_t arg) {
  uint8_t p[3] = { code, (uint8_t)(arg & 0xFF), (uint8_t)(arg >> 8) };
  sendFrame(MSG_EVT, p, 3);
}

// Incremental frame parser. Non-blocking, called every loop.
enum RxState { RX_M1, RX_M2, RX_LEN, RX_BODY };
RxState rxState = RX_M1;
uint8_t rxBuf[FRAME_MAX_LEN + 4];
uint8_t rxLen = 0, rxIdx = 0;

void handleCommand(uint8_t type, uint8_t seq, uint8_t* p, uint8_t len) {
  lastPiFrame = millis();
  switch (type) {
    case MSG_CMD_DRIVE:
      if (len >= 2) {
        cmdThrottle = (int8_t)p[0];
        cmdSteer    = (int8_t)p[1];
        driveSource = SRC_PI;
      }
      break;
    case MSG_CMD_ESTOP:
      estopLatched = true;
      cmdThrottle = cmdSteer = 0;
      sendEvent(EVT_FAILSAFE, 0);
      break;
    case MSG_CMD_CLEAR_ESTOP:
      // Only clears once the Pi has also commanded zero throttle.
      if (cmdThrottle == 0 && cmdSteer == 0) estopLatched = false;
      break;
    case MSG_CMD_PING: {
      uint8_t a[2] = { seq, 0 };
      sendFrame(MSG_ACK, a, 2);
      break;
    }
    case MSG_CMD_LORA_TX:
      if (len > 0 && len <= 16) {
        LoRa.beginPacket();
        LoRa.write(p, len);
        LoRa.endPacket(true);      // async: does not stall the loop
      }
      break;
  }
}

void pollPiSerial() {
  while (Serial.available()) {
    uint8_t b = Serial.read();
    switch (rxState) {
      case RX_M1: if (b == FRAME_MAGIC_1) rxState = RX_M2; break;
      case RX_M2: rxState = (b == FRAME_MAGIC_2) ? RX_LEN : RX_M1; break;
      case RX_LEN:
        if (b > FRAME_MAX_LEN) { rxState = RX_M1; break; }
        rxLen = b; rxIdx = 0; rxState = RX_BODY;
        break;
      case RX_BODY:
        rxBuf[rxIdx++] = b;
        // body = TYPE + SEQ + payload + 2 CRC bytes
        if (rxIdx >= rxLen + 4) {
          uint16_t got = rxBuf[rxLen + 2] | (rxBuf[rxLen + 3] << 8);
          if (crc16(rxBuf, rxLen + 2) == got)
            handleCommand(rxBuf[0], rxBuf[1], &rxBuf[2], rxLen);
          // Bad CRC: silently drop and resync. Do not try to recover the
          // frame - a corrupted drive command is worse than a missed one.
          rxState = RX_M1;
        }
        break;
    }
  }
}

// ============================================================
// GAS
// ============================================================
const uint8_t gasPin[4]  = { PIN_MQ5, PIN_MQ6, PIN_MQ7, PIN_MQ135 };
const float   gasRo[4]   = { RO_MQ5, RO_MQ6, RO_MQ7, RO_MQ135 };
const float   gasA[4]    = { MQ5_A, MQ6_A, MQ7_A, MQ135_A };
const float   gasB[4]    = { MQ5_B, MQ6_B, MQ7_B, MQ135_B };
const float   gasAlert[4]= { ALERT_CH4_PPM, ALERT_LPG_PPM, ALERT_CO_PPM, ALERT_AQ_INDEX };

enum { MQ7_PH_HIGH, MQ7_PH_LOW } mq7Phase = MQ7_PH_HIGH;
unsigned long mq7PhaseStart = 0;

float readGasMv(uint8_t pin) {
  uint32_t s = 0;
  for (int i = 0; i < 8; i++) s += analogReadMilliVolts(pin);
  return (s / 8.0f) * DIVIDER_SCALE;
}

float rsFromMv(float mv) {
  float v = mv / 1000.0f;
  if (v < 0.01f) v = 0.01f;
  if (v > VCC_GAS - 0.01f) v = VCC_GAS - 0.01f;
  return RL_OHM * (VCC_GAS - v) / v;
}

float ppmFrom(int i, float mv) {
  float ratio = rsFromMv(mv) / gasRo[i];
  if (ratio <= 0) return 0;
  return gasA[i] * pow(ratio, gasB[i]);
}

// BME280 temperature/humidity compensation. MQ sensitivity rises with
// heat and humidity; without this a hot day reads as a gas leak.
float compensate(float ppm) {
  if (!bmeOk) return ppm;
  float k = 1.0f + 0.02f * (tlm.tempC - 20.0f) / 10.0f
                 + 0.01f * (tlm.humidity - 50.0f) / 10.0f;
  if (k < 0.5f) k = 0.5f;
  if (k > 2.0f) k = 2.0f;
  return ppm / k;
}

void mq7HeaterWrite(uint8_t duty) {
#if MQ7_DUTY_CYCLE
  #if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(PIN_MQ7_HEATER, duty);
  #else
    ledcWrite(MQ7_PWM_CH, duty);
  #endif
#endif
}

void gasTask() {
  unsigned long now = millis();

  // MQ-7 heater state machine - runs regardless of the sampling period.
#if MQ7_DUTY_CYCLE
  unsigned long el = now - mq7PhaseStart;
  if (mq7Phase == MQ7_PH_HIGH) {
    tlm.mq7Valid = false;
    if (el >= MQ7_HIGH_MS) { mq7Phase = MQ7_PH_LOW; mq7PhaseStart = now; mq7HeaterWrite(MQ7_DUTY_LOW); }
  } else {
    if (el >= MQ7_SETTLE_MS) {
      tlm.ppm[2] = compensate(ppmFrom(2, readGasMv(gasPin[2])));
      tlm.mq7Valid = true;
    }
    if (el >= MQ7_LOW_MS) { mq7Phase = MQ7_PH_HIGH; mq7PhaseStart = now; mq7HeaterWrite(MQ7_DUTY_HIGH); }
  }
#else
  tlm.ppm[2] = compensate(ppmFrom(2, readGasMv(gasPin[2])));
  tlm.mq7Valid = true;
#endif

  if (now - tLastGas < GAS_PERIOD_MS) return;
  tLastGas = now;

  for (int i = 0; i < 4; i++) {
    if (i == 2) continue;                 // MQ-7 handled above
    tlm.ppm[i] = compensate(ppmFrom(i, readGasMv(gasPin[i])));
  }

  if (!gasWarm && now >= GAS_WARMUP_MS) {
    gasWarm = true;
    logMsg("gas warmup complete");
  }

  bool alert = false;
  for (int i = 0; i < 4; i++) {
    if (i == 2 && !tlm.mq7Valid) continue;
    if (tlm.ppm[i] > gasAlert[i]) alert = true;
  }
  if (alert && !(tlm.flags & FLAG_GAS_ALERT))
    sendEvent(EVT_GAS_ALERT, (uint16_t)tlm.ppm[0]);

  // NOTE: a gas alert does NOT stop the robot. Driving into gas is the
  // entire mission. Alert and log only.
  tlm.flags = alert ? (tlm.flags | FLAG_GAS_ALERT) : (tlm.flags & ~FLAG_GAS_ALERT);
}

// ============================================================
// SONAR
// ============================================================
const uint8_t echoPins[3] = { PIN_ECHO_FRONT, PIN_ECHO_LEFT, PIN_ECHO_RIGHT };
volatile uint32_t echoRise[3], echoWidth[3];
volatile bool echoDone[3];
uint8_t sonarHist[3][3], sonarHistIdx = 0, sonarLastGood[3];
bool sonarWaiting = false;

void IRAM_ATTR echoISR(int i) {
  if (digitalRead(echoPins[i])) echoRise[i] = micros();
  else { echoWidth[i] = micros() - echoRise[i]; echoDone[i] = true; }
}
void IRAM_ATTR isrF() { echoISR(0); }
void IRAM_ATTR isrL() { echoISR(1); }
void IRAM_ATTR isrR() { echoISR(2); }

uint8_t med3(uint8_t a, uint8_t b, uint8_t c) {
  if (a > b) { uint8_t t=a; a=b; b=t; }
  if (b > c) { uint8_t t=b; b=c; c=t; }
  if (a > b) { uint8_t t=a; a=b; b=t; }
  return b;
}

void sonarTask() {
  unsigned long now = millis();

  if (!sonarWaiting && now - tLastSonar >= SONAR_PERIOD_MS) {
    tLastSonar = now;
    for (int i = 0; i < 3; i++) echoDone[i] = false;
    digitalWrite(PIN_SONAR_TRIG, LOW);  delayMicroseconds(2);
    digitalWrite(PIN_SONAR_TRIG, HIGH); delayMicroseconds(10);
    digitalWrite(PIN_SONAR_TRIG, LOW);
    sonarWaiting = true;
    return;
  }

  if (sonarWaiting && now - tLastSonar >= 30) {
    sonarWaiting = false;
    for (int i = 0; i < 3; i++) {
      uint8_t cm = 255;
      if (echoDone[i] && echoWidth[i] < 25000UL) {
        uint32_t raw = echoWidth[i] / 58;
        cm = (raw < 2 || raw > 400) ? 255 : (uint8_t)raw;
      }
      // Reject impossible jumps - these are crosstalk ghosts, not walls.
      if (sonarLastGood[i] != 255 && cm != 255) {
        int d = (int)cm - (int)sonarLastGood[i];
        if (d > 50 || d < -50) cm = sonarLastGood[i];
      }
      sonarHist[i][sonarHistIdx] = cm;
      tlm.sonar[i] = med3(sonarHist[i][0], sonarHist[i][1], sonarHist[i][2]);
      if (tlm.sonar[i] != 255) sonarLastGood[i] = tlm.sonar[i];
    }
    sonarHistIdx = (sonarHistIdx + 1) % 3;
  }
}

// ============================================================
// IMU + ENVIRONMENT
// ============================================================
void imuTask() {
  unsigned long now = millis();
  if (!mpuOk || now - tLastImu < IMU_PERIOD_MS) return;
  float dt = (now - tLastImu) / 1000.0f;
  tLastImu = now;

  sensors_event_t a, g, t;
  mpu.getEvent(&a, &g, &t);

  float accPitch = atan2(-a.acceleration.x,
                   sqrt(a.acceleration.y*a.acceleration.y +
                        a.acceleration.z*a.acceleration.z)) * 57.2958f;
  float accRoll = atan2(a.acceleration.y, a.acceleration.z) * 57.2958f;

  tlm.pitch = 0.98f * (tlm.pitch + g.gyro.y * 57.2958f * dt) + 0.02f * accPitch;
  tlm.roll  = 0.98f * (tlm.roll  + g.gyro.x * 57.2958f * dt) + 0.02f * accRoll;

  // Pure gyro heading. It drifts. No magnetometer to correct it. This is
  // the reason SAHAYAK is teleoperated and not autonomous.
  tlm.heading += (g.gyro.z - gyroZbias) * 57.2958f * dt;
  while (tlm.heading >= 360) tlm.heading -= 360;
  while (tlm.heading < 0)    tlm.heading += 360;
}

// ============================================================
// ODOMETRY
// ============================================================
#define MM_PER_TICK (3.14159f * WHEEL_DIAMETER_MM / TICKS_PER_WHEEL_REV)
volatile uint32_t tickL = 0, tickR = 0, lastTickUsL = 0, lastTickUsR = 0;
uint32_t prevTickL = 0, prevTickR = 0;

void IRAM_ATTR isrEncL() {
  uint32_t n = micros();
  if (n - lastTickUsL > 500) { lastTickUsL = n; tickL++; }
}
void IRAM_ATTR isrEncR() {
  uint32_t n = micros();
  if (n - lastTickUsR > 500) { lastTickUsR = n; tickR++; }
}

void odomTask() {
  noInterrupts();
  uint32_t tl = tickL, tr = tickR;
  interrupts();
  // Sign comes from the commanded direction - single-channel encoders
  // cannot tell us direction on their own.
  float sL = (actualL >= 0) ? 1.0f : -1.0f;
  float sR = (actualR >= 0) ? 1.0f : -1.0f;
  tlm.distLeftMm  += sL * (tl - prevTickL) * MM_PER_TICK;
  tlm.distRightMm += sR * (tr - prevTickR) * MM_PER_TICK;
  prevTickL = tl; prevTickR = tr;
}

// ============================================================
// LORA
// ============================================================
#pragma pack(push, 1)
struct TelemetryPacket {
  uint8_t verType, seq, ackSeq;
  int32_t lat, lon;
  uint8_t heading, gas[4], minSonar, battery;
  uint16_t flags;
  uint8_t victims, uptimeMin;
  uint16_t reserved;
};
struct CommandPacket {
  uint8_t verType, seq, cmd;
  uint16_t arg;
  int8_t throttle, steer;
  uint8_t reserved;
};
#pragma pack(pop)

// Compress ppm to a 0-255 index for the radio. Full ppm precision is not
// worth the airtime; the ground station holds the display curve.
uint8_t gasIndex(float ppm, float alertLevel) {
  float f = ppm / (alertLevel * 2.0f) * 255.0f;
  if (f < 0) f = 0;
  if (f > 255) f = 255;
  return (uint8_t)f;
}

void loraTx() {
  TelemetryPacket p = {};
  p.verType = (1 << 4) | 0x1;
  p.seq     = txSeqLora++;
  p.ackSeq  = lastCmdSeqLora;      // this IS the ack - no separate packet
  p.lat = 0; p.lon = 0;            // GPS lives on the Pi; it fills these
                                   // in on the dashboard side
  p.heading  = (uint8_t)(tlm.heading / 2);
  for (int i = 0; i < 4; i++) p.gas[i] = gasIndex(tlm.ppm[i], gasAlert[i]);
  p.minSonar = min(tlm.sonar[0], min(tlm.sonar[1], tlm.sonar[2]));
  p.battery  = (uint8_t)constrain((tlm.batteryV - 9.0f) * 20.0f, 0, 255);
  p.flags    = tlm.flags;
  p.victims  = 0;                  // Pi-side detection count, relayed
  p.uptimeMin = millis() / 60000;

  LoRa.beginPacket();
  LoRa.write((uint8_t*)&p, sizeof(p));
  LoRa.endPacket(true);            // async - must not stall the motor loop
}

void loraRx() {
  int sz = LoRa.parsePacket();
  if (sz != sizeof(CommandPacket)) return;
  CommandPacket c;
  LoRa.readBytes((uint8_t*)&c, sizeof(c));
  lastCmdSeqLora = c.seq;
  lastLoraRx = millis();

  // LoRa drive is only accepted when the Pi link is already gone.
  // Otherwise the two control paths fight each other.
  if (millis() - lastPiFrame > PI_LINK_LOST_MS) {
    cmdThrottle = constrain(c.throttle, -LORA_THROTTLE_CAP, LORA_THROTTLE_CAP);
    cmdSteer    = constrain(c.steer,    -LORA_THROTTLE_CAP, LORA_THROTTLE_CAP);
    driveSource = SRC_LORA;
    sendEvent(EVT_LORA_CMD, c.seq);
  }
  if (c.cmd == MSG_CMD_ESTOP) estopLatched = true;
}

void loraTask() {
  unsigned long now = millis();
  if (now - tLastLoraTx >= LORA_TX_PERIOD_MS) {
    tLastLoraTx = now;
    loraTx();
  } else {
    loraRx();     // listen for the rest of each second
  }
}

// ============================================================
// DRIVE + SAFETY
// ============================================================
void pwmWrite(uint8_t pin, uint8_t ch, uint8_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, duty);
#else
  ledcWrite(ch, duty);
#endif
}

void mix(int throttle, int steer) {
  int t = constrain(throttle, -100, 100);
  int s = constrain(steer, -100, 100);
  int l = t + s, r = t - s;
  int m = max(abs(l), abs(r));
  if (m > 100) { l = l * 100 / m; r = r * 100 / m; }
  targetL = l * 255 / 100;
  targetR = r * 255 / 100;
}

int rampToward(int a, int target) {
  if (a < target) { a += RAMP_STEP; if (a > target) a = target; }
  else if (a > target) { a -= RAMP_STEP; if (a < target) a = target; }
  return a;
}

/* Arbitration order, hardest first. Every stop condition below must be
 * able to override everything above it in the command chain:
 *   ESTOP > tilt/battery > obstacle veto > Pi drive > LoRa drive
 */
void safetyAndDrive() {
  unsigned long now = millis();
  if (now - tLastRamp < RAMP_TICK_MS) return;
  tLastRamp = now;

  bool piLost   = (now - lastPiFrame)  > PI_LINK_LOST_MS;
  bool piDeg    = (now - lastPiFrame)  > PI_LINK_DEGRADED_MS;
  bool loraLost = (now - lastLoraRx)   > LORA_LINK_LOST_MS;
  bool tilted   = fabs(tlm.pitch) > TILT_LIMIT_DEG || fabs(tlm.roll) > TILT_LIMIT_DEG;
  bool battLow  = tlm.batteryV < BATTERY_CUTOFF_V;

  int thr = cmdThrottle, str = cmdSteer;

  // --- obstacle veto: blocks FORWARD only. Reverse and rotate stay
  // available, otherwise the robot can wedge itself against a wall with
  // no way out.
  uint8_t vetoDist = (driveSource == SRC_LORA) ? OBSTACLE_STOP_LORA_CM
                                               : OBSTACLE_STOP_CM;
  bool obstacle = (tlm.sonar[0] < vetoDist);
  if (obstacle && thr > 0) {
    thr = 0;
    if (!(tlm.flags & FLAG_OBSTACLE)) sendEvent(EVT_OBSTACLE_VETO, tlm.sonar[0]);
  }

  // --- hard stops
  if (estopLatched)            { thr = str = 0; state = ST_ESTOP; }
  else if (tilted)             { thr = str = 0; state = ST_SAFE_STOP; }
  else if (battLow)            { thr = str = 0; state = ST_SAFE_STOP; }
  else if (piLost && loraLost) { thr = str = 0; state = ST_SAFE_STOP; }
  else if (piLost)             { thr = str = 0; state = ST_SAFE_STOP; }
  else if (piDeg)              { thr = thr / 2; state = ST_DEGRADED; }
  else                         { state = (thr || str) ? ST_ACTIVE : ST_IDLE; }

  mix(thr, str);
  actualL = rampToward(actualL, targetL);
  actualR = rampToward(actualR, targetR);

  digitalWrite(PIN_DIR_L, actualL >= 0 ? LOW : HIGH);
  digitalWrite(PIN_DIR_R, actualR >= 0 ? LOW : HIGH);
  pwmWrite(PIN_PWM_L, PWM_CH_L, (uint8_t)abs(actualL));
  pwmWrite(PIN_PWM_R, PWM_CH_R, (uint8_t)abs(actualR));

  // flags for telemetry
  tlm.flags = 0;
  if (tlm.mq7Valid)   tlm.flags |= FLAG_MQ7_VALID;
  if (obstacle)       tlm.flags |= FLAG_OBSTACLE;
  if (tilted)         tlm.flags |= FLAG_TILT;
  if (!piLost)        tlm.flags |= FLAG_PI_LINK;
  if (!loraLost)      tlm.flags |= FLAG_LORA_LINK;
  if (estopLatched)   tlm.flags |= FLAG_ESTOP;
  if (!gasWarm)       tlm.flags |= FLAG_GAS_WARMUP;
  if (battLow)        tlm.flags |= FLAG_BATTERY_LOW;
  if (driveSource == SRC_LORA) tlm.flags |= FLAG_LORA_CONTROL;
}

// ============================================================
// TELEMETRY TO PI
// ============================================================
void sendFastTelemetry() {
  uint8_t p[12]; int i = 0;
  p[i++] = tlm.sonar[0]; p[i++] = tlm.sonar[1]; p[i++] = tlm.sonar[2];
  int16_t h = (int16_t)(tlm.heading * 10);
  p[i++] = h & 0xFF; p[i++] = h >> 8;
  p[i++] = (int8_t)tlm.pitch;
  p[i++] = (int8_t)tlm.roll;
  p[i++] = (int8_t)(actualL * 100 / 255);
  p[i++] = (int8_t)(actualR * 100 / 255);
  p[i++] = tlm.flags & 0xFF; p[i++] = tlm.flags >> 8;
  p[i++] = (uint8_t)state;
  sendFrame(MSG_TLM_FAST, p, i);
}

void sendSlowTelemetry() {
  uint8_t p[20]; int i = 0;
  for (int g = 0; g < 4; g++) {
    uint16_t v = (uint16_t)constrain(tlm.ppm[g], 0, 65535);
    p[i++] = v & 0xFF; p[i++] = v >> 8;
  }
  int16_t t = (int16_t)(tlm.tempC * 10);
  p[i++] = t & 0xFF; p[i++] = t >> 8;
  uint16_t hu = (uint16_t)(tlm.humidity * 10);
  p[i++] = hu & 0xFF; p[i++] = hu >> 8;
  uint16_t pr = (uint16_t)tlm.pressureHpa;
  p[i++] = pr & 0xFF; p[i++] = pr >> 8;
  int16_t dl = (int16_t)(tlm.distLeftMm / 10);
  p[i++] = dl & 0xFF; p[i++] = dl >> 8;
  int16_t dr = (int16_t)(tlm.distRightMm / 10);
  p[i++] = dr & 0xFF; p[i++] = dr >> 8;
  uint16_t mv = (uint16_t)(tlm.batteryV * 1000);
  p[i++] = mv & 0xFF; p[i++] = mv >> 8;
  sendFrame(MSG_TLM_SLOW, p, i);
}

// ============================================================
// SETUP
// ============================================================
void calibrateGyro() {
  float sum = 0;
  for (int i = 0; i < 200; i++) {
    sensors_event_t a, g, t;
    mpu.getEvent(&a, &g, &t);
    sum += g.gyro.z;
    delay(5);
  }
  gyroZbias = sum / 200.0f;
}

void setup() {
  Serial.begin(PI_BAUD);
  delay(200);

  // --- motors FIRST, so they are driven to a known-off state as early
  // as possible after the boot float window.
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_PWM_L, PWM_FREQ, PWM_RES);
  ledcAttach(PIN_PWM_R, PWM_FREQ, PWM_RES);
#else
  ledcSetup(PWM_CH_L, PWM_FREQ, PWM_RES); ledcAttachPin(PIN_PWM_L, PWM_CH_L);
  ledcSetup(PWM_CH_R, PWM_FREQ, PWM_RES); ledcAttachPin(PIN_PWM_R, PWM_CH_R);
#endif
  pinMode(PIN_DIR_L, OUTPUT); digitalWrite(PIN_DIR_L, LOW);
  pinMode(PIN_DIR_R, OUTPUT); digitalWrite(PIN_DIR_R, LOW);
  pwmWrite(PIN_PWM_L, PWM_CH_L, 0);
  pwmWrite(PIN_PWM_R, PWM_CH_R, 0);

  analogReadResolution(12);

#if MQ7_DUTY_CYCLE
  #if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(PIN_MQ7_HEATER, MQ7_PWM_FREQ, MQ7_PWM_RES);
  #else
    ledcSetup(MQ7_PWM_CH, MQ7_PWM_FREQ, MQ7_PWM_RES);
    ledcAttachPin(PIN_MQ7_HEATER, MQ7_PWM_CH);
  #endif
  mq7HeaterWrite(MQ7_DUTY_HIGH);
  mq7PhaseStart = millis();
#endif

  // --- sonar
  pinMode(PIN_SONAR_TRIG, OUTPUT); digitalWrite(PIN_SONAR_TRIG, LOW);
  for (int i = 0; i < 3; i++) {
    pinMode(echoPins[i], INPUT);
    tlm.sonar[i] = 255; sonarLastGood[i] = 255;
    for (int j = 0; j < 3; j++) sonarHist[i][j] = 255;
  }
  attachInterrupt(digitalPinToInterrupt(PIN_ECHO_FRONT), isrF, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ECHO_LEFT),  isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ECHO_RIGHT), isrR, CHANGE);

  // --- encoders
  pinMode(PIN_ENC_LEFT,  INPUT_PULLUP);
  pinMode(PIN_ENC_RIGHT, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_LEFT),  isrEncL, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_RIGHT), isrEncR, RISING);

  // --- I2C
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(400000);
  mpuOk = mpu.begin(0x68, &Wire);
  if (mpuOk) {
    mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    calibrateGyro();
  }
  bmeOk = bme.begin(0x76, &Wire);

  // --- LoRa
  LoRa.setPins(PIN_LORA_NSS, -1, PIN_LORA_DIO0);
  if (LoRa.begin(LORA_FREQ)) {
    LoRa.setSpreadingFactor(LORA_SF);
    LoRa.setSignalBandwidth(LORA_BW);
    LoRa.setCodingRate4(LORA_CR);
    LoRa.setSyncWord(LORA_SYNC);
    LoRa.setTxPower(LORA_TXPWR);
    LoRa.enableCrc();
  }

  tlm.batteryV = BATTERY_PLACEHOLDER_V;

  // --- watchdog. Fed ONLY from the main loop. Never feed it from an
  // ISR or a hung task will keep it happy forever and defeat the point.
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t wdtCfg = { .timeout_ms = WDT_TIMEOUT_S * 1000,
                                   .idle_core_mask = 0, .trigger_panic = true };
  esp_task_wdt_init(&wdtCfg);
#else
  esp_task_wdt_init(WDT_TIMEOUT_S, true);
#endif
  esp_task_wdt_add(NULL);

  lastPiFrame = millis();
  lastLoraRx  = millis();
  state = ST_IDLE;
  logMsg("SAHAYAK ESP32 ready");
}

// ============================================================
// LOOP - everything non-blocking. No delay() anywhere below this line.
// ============================================================
void loop() {
  unsigned long now = millis();

  pollPiSerial();
  gasTask();
  sonarTask();
  imuTask();
  odomTask();
  loraTask();
  safetyAndDrive();

  if (bmeOk && now - tLastSlow >= 1000 / TLM_SLOW_HZ) {
    tlm.tempC       = bme.readTemperature();
    tlm.humidity    = bme.readHumidity();
    tlm.pressureHpa = bme.readPressure() / 100.0f;
  }

  if (now - tLastFast >= 1000 / TLM_FAST_HZ) {
    tLastFast = now;
    sendFastTelemetry();
  }
  if (now - tLastSlow >= 1000 / TLM_SLOW_HZ) {
    tLastSlow = now;
    sendSlowTelemetry();
  }

  esp_task_wdt_reset();
}

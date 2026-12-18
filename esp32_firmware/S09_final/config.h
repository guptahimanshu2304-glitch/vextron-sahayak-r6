/* SAHAYAK - ESP32 FIRMWARE CONFIG
 * Every number you might need to change lives in this file.
 * If you find yourself editing a constant inside the .ino, it belongs
 * here instead.
 */
#ifndef SAHAYAK_CONFIG_H
#define SAHAYAK_CONFIG_H

// ===================== PINS (authoritative) =====================
#define PIN_MQ6        34
#define PIN_MQ135      35
#define PIN_MQ5        36
#define PIN_MQ7        39
#define PIN_MQ7_HEATER 15   // MOSFET gate; needs 10k gate-to-GND pulldown

#define PIN_I2C_SDA    21
#define PIN_I2C_SCL    22

#define PIN_SONAR_TRIG  2   // shared by all three
#define PIN_ECHO_FRONT 13
#define PIN_ECHO_LEFT  14
#define PIN_ECHO_RIGHT 27

#define PIN_ENC_LEFT   16   // was GPS RX; GPS now lives on the Pi 5
#define PIN_ENC_RIGHT  17   // was GPS TX

#define PIN_LORA_NSS    5
#define PIN_LORA_SCK   18
#define PIN_LORA_MISO  19
#define PIN_LORA_MOSI  23
#define PIN_LORA_DIO0   4
// LoRa RST is tied to 3.3V via 10k, NOT a GPIO -> setPins(NSS, -1, DIO0)

#define PIN_PWM_L      25
#define PIN_DIR_L      26
#define PIN_PWM_R      32
#define PIN_DIR_R      33
// ALL FOUR MOTOR PINS NEED 10k PULLDOWNS TO GND. They float during the
// ~200ms of boot before setup() runs, and the MDD10A will act on that.

// NEVER USE: IO6-IO11 (internal flash), IO12 (boot strap).
// IO15 is a strap pin but is safe as an output once the gate pulldown
// is fitted, which the MQ-7 heater circuit requires anyway.

// ===================== SERIAL / PROTOCOL =====================
#define PI_BAUD         115200
#define FRAME_MAGIC_1   0xA5
#define FRAME_MAGIC_2   0x5A
#define FRAME_MAX_LEN   64

// Set to 1 while bench testing to get human-readable text instead of
// framed binary. MUST be 0 when the Pi is connected - stray text
// corrupts the byte stream and looks exactly like a bad USB cable.
#define DEBUG_HUMAN     0

// Message types
#define MSG_CMD_DRIVE       0x01
#define MSG_CMD_ESTOP       0x02
#define MSG_CMD_CLEAR_ESTOP 0x03
#define MSG_CMD_PING        0x04
#define MSG_CMD_CONFIG      0x05
#define MSG_CMD_LORA_TX     0x06
#define MSG_TLM_FAST        0x81
#define MSG_TLM_SLOW        0x82
#define MSG_EVT             0x83
#define MSG_ACK             0x84
#define MSG_LOG             0x85

// Event codes for MSG_EVT
#define EVT_GAS_ALERT       0x01
#define EVT_OBSTACLE_VETO   0x02
#define EVT_FAILSAFE        0x03
#define EVT_TILT            0x04
#define EVT_BATTERY_LOW     0x05
#define EVT_LORA_CMD        0x06

// ===================== TIMING =====================
#define TLM_FAST_HZ        10
#define TLM_SLOW_HZ         1
#define RAMP_TICK_MS       20
#define SONAR_PERIOD_MS    60
#define IMU_PERIOD_MS      20
#define GAS_PERIOD_MS     200
#define LORA_TX_PERIOD_MS 1000

#define PI_LINK_DEGRADED_MS  300   // start ramping down
#define PI_LINK_LOST_MS     1000   // motors off
#define LORA_LINK_LOST_MS   3000

// ===================== SAFETY =====================
#define OBSTACLE_STOP_CM      30   // forward veto distance, Pi-driven
#define OBSTACLE_STOP_LORA_CM 50   // wider veto when driving over LoRa
#define LORA_THROTTLE_CAP     40   // percent, LoRa control is high latency
#define TILT_LIMIT_DEG        45
#define BATTERY_CUTOFF_V      9.9f // 3.3V/cell on 3S. Below this the LiPo
                                   // is being damaged, not just drained.
#define RAMP_STEP              8

// ===================== GAS =====================
#define DIVIDER_SCALE  1.6667f     // 10k/15k, NOT 10k/20k
#define VCC_GAS        5.0f
#define RL_OHM         1000.0f     // MEASURE the load resistor on YOUR module
#define GAS_WARMUP_MS  180000UL

// Ro values from the S03 clean-air calibration. REPLACE THESE with the
// numbers your own sensors produced - these are placeholders and will
// give wrong ppm.
#define RO_MQ5    10000.0f
#define RO_MQ6    10000.0f
#define RO_MQ7    10000.0f
#define RO_MQ135  10000.0f

#define MQ5_A    177.65f
#define MQ5_B    -2.560f
#define MQ6_A   1009.2f
#define MQ6_B   -2.350f
#define MQ7_A     99.042f
#define MQ7_B    -1.518f
#define MQ135_A  110.47f
#define MQ135_B  -2.862f

// Alert thresholds. Tune on real readings, not on these guesses.
#define ALERT_CH4_PPM   1000
#define ALERT_LPG_PPM   1000
#define ALERT_CO_PPM      50   // 50 ppm CO is the 8-hour exposure limit
#define ALERT_AQ_INDEX   300

// MQ-7 heater cycle
#define MQ7_DUTY_CYCLE  1      // 0 = constant-on fallback (no MOSFET yet)
#define MQ7_HIGH_MS     60000UL
#define MQ7_LOW_MS      90000UL
#define MQ7_SETTLE_MS   60000UL
#define MQ7_DUTY_HIGH   255
#define MQ7_DUTY_LOW     71    // ~28% -> 1.4V average

// ===================== ODOMETRY =====================
#define TICKS_PER_WHEEL_REV  20.0f    // MEASURE per S06 before trusting
#define WHEEL_DIAMETER_MM   100.0f    // MEASURE with calipers, loaded

// ===================== LORA =====================
#define LORA_FREQ   433E6
#define LORA_SF     9
#define LORA_BW     125E3
#define LORA_CR     5
#define LORA_SYNC   0x53
#define LORA_TXPWR  17

// ===================== PWM =====================
#define PWM_FREQ  10000
#define PWM_RES   8
#define PWM_CH_L  0
#define PWM_CH_R  1
#define MQ7_PWM_CH 4
#define MQ7_PWM_FREQ 1000
#define MQ7_PWM_RES  8

// ===================== BATTERY SENSE =====================
// Optional: 3S pack through a divider into a spare ADC pin. There is no
// spare pin left, so this reads a fixed placeholder until you free one
// or add an INA219 on the I2C bus. Battery telemetry is a nice-to-have,
// not a blocker for the demo.
#define BATTERY_PLACEHOLDER_V 11.4f

// ===================== WATCHDOG =====================
#define WDT_TIMEOUT_S  2

#endif

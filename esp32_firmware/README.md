# SAHAYAK — ESP32 INCREMENTAL BRING-UP

Add one component. Flash. Prove it works. Only then add the next.
Never move to stage N+1 until stage N passes its criteria.

Each folder is a standalone Arduino sketch. Open the `.ino`, select
board **ESP32 Dev Module**, flash, open Serial Monitor at **115200**.

---

## THREE CORRECTIONS TO THE OLD HANDOFF DOC

These sketches use the corrected values. If you see the old numbers in
an older file, the old file is wrong.

| Item | Old doc said | Correct | Why |
|---|---|---|---|
| MQ divider | 10k / 20k | **10k / 15k** | 20k gives 5V→3.33V, which is AT/OVER the ADC ceiling. 15k gives 5V→3.0V with headroom. |
| GPS | ESP32 UART2, IO16/17 | **GPS is on the Pi 5** | GPS is receive-only satellite; it belongs on the Pi with the SSD for logging. IO16/17 are now the wheel encoders. |
| Sonar TRIG | "sequential firing fixes crosstalk" | **Shared TRIG cannot fire sequentially** | One TRIG line = all 3 fire at once, physically. See S05. |

### The sonar TRIG problem — read this before S05

IO2 is a single shared TRIG going to all three HC-SR04. When you pulse
it, **all three transmit simultaneously.** You cannot fire them
sequentially without three separate TRIG pins, and after gas + I2C +
sonar + encoders + LoRa + motors there are no safe GPIOs left on a
30-pin DevKit V1.

What actually saves you: the three sensors point front / left / right,
roughly 90° apart, and an HC-SR04 beam cone is only ~15°. Direct
crosstalk between them is small. The real risk is indirect — a
corridor wall bouncing the left ping into the front receiver.

So S05 does this instead: fire once, capture all three echoes on
interrupts in the same 60 ms window (this is also 3× faster than
sequential), then run a **median-of-3 filter** and reject any reading
that jumps more than 50 cm between consecutive cycles. That kills
crosstalk spikes without needing more pins.

---

## POWER WARNING FOR EVERY GAS STAGE

Each MQ sensor's heater draws roughly **150 mA at 5V**. Four of them is
~600 mA continuous.

**Do NOT power MQ heaters from the ESP32 board's 5V pin while the board
is running off USB.** Your laptop's USB port will current-limit, the
board will brown out, and you will spend an evening thinking the sensor
is dead. It isn't.

For bench stages: feed the MQ modules from a separate 5V supply (bench
PSU or a 5V/2A phone charger), and **tie that supply's GND to the ESP32
GND.** Common ground is mandatory — without it the ADC reads garbage.

## BURN-IN — START THIS TODAY

Every MQ sensor needs **24–48 hours powered on** before its first
calibration. This is the one deadline in the project you cannot
compress. Wire the heaters to 5V and just leave them running on the
bench while you work through the other stages. You do not need the
ESP32 connected for burn-in — only 5V and GND.

Separately, on every power-on there is a **~3 minute warm-up** before
readings settle. All gas sketches enforce this and print `WARMUP`.

---

## STAGE ORDER

Motors are last on purpose. Everything else is read-only and cannot
drive the robot off the bench.

| Stage | Adds | Pins | Pass criteria |
|---|---|---|---|
| S00 | Nothing — toolchain check | — | LED blinks, serial prints, board resets cleanly |
| S01 | MQ-5 (methane) | IO36 | Stable mV in clean air; number rises on butane/lighter gas |
| S02 | + MQ-7 (CO) | IO39 | Both read independently; MQ-7 heater cycle state prints |
| S03 | + MQ-6, MQ-135 | IO34, IO35 | All 4 read; no channel cross-talks when you gas one |
| S04 | + BME280, MPU6050 (I2C) | IO21, IO22 | Scan finds 0x76 and 0x68; tilt reads 0° flat, ±90° on side |
| S05 | + 3× HC-SR04 | IO2, IO13, IO14, IO27 | 3 distances, ±2 cm vs tape measure, 255 for open air |
| S06 | + 2× wheel encoders | IO16, IO17 | Tick count rises when you spin the wheel by hand |
| S07 | + LoRa SX1278 | IO5, 18, 19, 23, 4 | `LoRa.begin()` returns OK; ground station receives packets |
| S08 | + MDD10A motors | IO25, 26, 32, 33 | **WHEELS OFF THE GROUND.** Both sides forward/reverse/stop |
| S09 | Final integrated firmware | all | Framed protocol to Pi, failsafe state machine, LoRa telemetry |

---

## PER-STAGE WIRING

Wiring is cumulative — each stage keeps everything from the stage
before. Only the new rows are listed.

### S01 — MQ-5
| MQ-5 module | Goes to |
|---|---|
| VCC | 5V supply (separate, see power warning) |
| GND | supply GND **and** ESP32 GND |
| AOUT | top of 10k of the divider |
| DOUT | not connected |

Divider on the AOUT line:
```
MQ-5 AOUT ──[ 10k ]──┬──> ESP32 IO36
                     │
                   [ 15k ]
                     │
                    GND
```
This scales 5.0 V down to 3.0 V. Firmware multiplies back by 1.667.

### S02 — MQ-7
Identical divider, AOUT → **IO39**. Physically mount it next to MQ-5.

MQ-7 needs a heater duty cycle (60 s hot / 90 s low) to read CO
properly. Doing that requires a MOSFET on the heater line, which is
hardware you may not have yet. The sketch supports **both** modes via
one `#define` — read the comment block at the top of S02.

### S03 — MQ-6 → IO34, MQ-135 → IO35
Same divider on each. Four dividers total, eight resistors.

### S04 — I2C
| Module | SDA | SCL | VCC | Addr |
|---|---|---|---|---|
| BME280 | IO21 | IO22 | 3.3V | 0x76 |
| MPU6050 | IO21 | IO22 | 3.3V | 0x68 |

Both on the same two wires. Most breakout boards already have pull-ups;
if the bus scan finds nothing, add 4.7k from SDA→3.3V and SCL→3.3V.
**BME280 and MPU6050 are 3.3V parts — do not feed them 5V.**

### S05 — Sonar
| HC-SR04 | TRIG | ECHO |
|---|---|---|
| Front | IO2 (shared) | IO13 |
| Left | IO2 (shared) | IO14 |
| Right | IO2 (shared) | IO27 |

HC-SR04 runs on 5V and its **ECHO output is 5V** — that will damage the
ESP32 pin over time. Put a 10k/15k divider on each of the three ECHO
lines, same as the gas sensors. TRIG is an ESP32 output at 3.3V, which
the HC-SR04 accepts fine, so TRIG needs no divider.

### S06 — Encoders
| Signal | Pin |
|---|---|
| Left middle motor encoder A | IO16 |
| Right middle motor encoder A | IO17 |

Only one channel per motor, so you get **speed but not direction** from
the encoder. Direction comes from the commanded motor DIR bit, which is
fine for a teleoperated robot. If your encoders output 5V, divide them
down like the ECHO lines.

You must measure `TICKS_PER_WHEEL_REV` on the real motor before odometry
means anything — instructions are in the S06 sketch header.

### S07 — LoRa RA-02 SX1278
| LoRa | ESP32 |
|---|---|
| NSS | IO5 |
| SCK | IO18 |
| MISO | IO19 |
| MOSI | IO23 |
| DIO0 | IO4 |
| RST | 3.3V via 10k (not a GPIO) |
| VCC | **3.3V — never 5V, it will kill the module** |
| GND | GND |

**Never power the RA-02 or transmit without an antenna connected.**
Transmitting unterminated reflects power back into the PA and destroys
it. Attach the spring antenna before you plug anything in.

### S08 — MDD10A
| MDD10A | ESP32 |
|---|---|
| PWM1 | IO25 (left) |
| DIR1 | IO26 (left) |
| PWM2 | IO32 (right) |
| DIR2 | IO33 (right) |
| GND | ESP32 GND (common ground, mandatory) |

**Add a 10k pulldown from each of IO25/26/32/33 to GND.** These four
pins float for ~200 ms during ESP32 boot, before `setup()` runs. With
the MDD10A that is an undefined output state on every single reset —
meaning the robot can twitch or run on power-up. Firmware cannot fix
this; the pulldowns are the fix.

Power the MDD10A from the 3S LiPo directly. Motor power and logic power
share only GND, never the positive rail.

---

## FLASHING NOTES

- Board: **ESP32 Dev Module**, Upload Speed 921600, Flash 4MB.
- If upload fails with "Failed to connect": hold **BOOT** while it says
  "Connecting...", release when it starts writing.
- After stage S07, LoRa sits on the same SPI bus as nothing else, so no
  conflicts — but if uploads start failing after wiring LoRa, unplug
  DIO0 during flash.
- Libraries needed, install via Library Manager:
  - `Adafruit MPU6050` + `Adafruit Unified Sensor`
  - `Adafruit BME280 Library`
  - `LoRa` by Sandeep Mistry

## ARDUINO CORE VERSION

The ESP32 core changed its PWM API between 2.x and 3.x. Every sketch
here uses a version guard so it compiles on both:

```cpp
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(pin, freq, res);
#else
  ledcSetup(ch, freq, res); ledcAttachPin(pin, ch);
#endif
```

If you get `ledcSetup was not declared`, you are on core 3.x and the
guard is doing its job — that error means you edited it out.

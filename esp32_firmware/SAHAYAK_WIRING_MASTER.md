# SAHAYAK — MASTER WIRING REFERENCE

Every wire in the robot. Build it in the order this document lists.

Companion to `SAHAYAK_ESP32_BRINGUP/`. Wire the stage, flash the stage,
prove the stage. Never wire ahead of what you have tested.

---

# PART 0 — READ THIS FIRST

## The five ways to kill hardware in this build

| # | Mistake | What dies | Prevention |
|---|---|---|---|
| 1 | LoRa RA-02 on 5V | LoRa module, instantly | Meter the rail before plugging in |
| 2 | LoRa TX with no antenna | LoRa PA | Screw antenna on before power |
| 3 | HC-SR04 ECHO straight to GPIO | ESP32 pin, slowly | 10k/15k divider on all 3 ECHO lines |
| 4 | No pulldowns on motor pins | Nothing — but robot lurches on every reset | 4× 10k to GND |
| 5 | Motor current through breadboard | Breadboard melts, brownouts | Motor power never touches the breadboard |

## Voltage map — which rail feeds what

Mixing these up is the single most common failure. Tape a copy of this
to the chassis.

| Rail | Feeds | Never feeds |
|---|---|---|
| **3S LiPo raw (11.1V)** | MDD10A motor terminals only | Anything else |
| **5.1V / 5A** | Raspberry Pi 5 only | Anything else |
| **5V / 2A** | MQ-5/6/7/135 heaters, HC-SR04 ×3, MG90S servos | LoRa, MPU6050, BME280 |
| **3.3V** | LoRa RA-02, MPU6050, BME280, AMG8833 | MQ sensors, HC-SR04 |

**3.3V parts: LoRa, MPU6050, BME280, AMG8833.**
**5V parts: all four MQ, all three HC-SR04, MG90S servos.**

---

# PART 1 — POWER TREE

```
                    ┌─────────────────┐
                    │  3S LiPo 11.1V  │
                    │   (XT60 plug)   │
                    └────────┬────────┘
                             │ 16 AWG red
                    ┌────────┴────────┐
                    │  MASTER SWITCH  │  (rocker, 20A+)
                    └────────┬────────┘
                             │
                    ┌────────┴────────┐
                    │   20A FUSE      │  ← inline, as close to the
                    └────────┬────────┘     battery as physically possible
                             │
              ┌──────────────┴──────────────┐
              │   + DISTRIBUTION BLOCK      │  (screw terminal strip)
              └─┬────────┬────────┬────────┬┘
                │        │        │        │
     16AWG ─────┘        │        │        └───── 18AWG
        │                │        │                    │
        ▼                ▼        ▼                    ▼
  ┌──────────┐    ┌──────────┐ ┌──────────┐    ┌──────────┐
  │  MDD10A  │    │  XL4016  │ │ LM2596 #1│    │ LM2596 #2│
  │  motor   │    │  5.1V 5A │ │  5V  2A  │    │ 3.3V 1A  │
  │  supply  │    │          │ │          │    │          │
  │  RAW 11V │    │  → Pi 5  │ │ → MQ ×4  │    │ → LoRa   │
  │          │    │          │ │   sonar  │    │   MPU6050│
  │          │    │          │ │   servos │    │   BME280 │
  └────┬─────┘    └────┬─────┘ └────┬─────┘    └────┬─────┘
       │               │            │               │
       └───────────────┴─────┬──────┴───────────────┘
                             │
                    ┌────────┴────────┐
                    │  GND STAR POINT │  ← every ground returns HERE
                    │  (battery neg)  │     not to each other
                    └─────────────────┘
```

## Setting the buck converters — do this BEFORE connecting any load

Each converter is a bare module with a trimpot. They arrive set to
random voltages. Connecting a Pi to an unadjusted XL4016 can put 20V
into it.

1. Connect **only** the battery to the converter input. No output load.
2. Meter across the output terminals.
3. Turn the trimpot until you read the target. XL4016 and LM2596 pots
   are multi-turn — expect 15+ turns before anything moves.
4. Meter it again after 30 seconds. Some modules drift as they warm.
5. **Only then** connect the load.

| Converter | Set to | Tolerance | Why that value |
|---|---|---|---|
| XL4016 | **5.10 V** | 5.05–5.15 | Pi 5 wants 5.1V. At 4.9V it throttles and may refuse to boot. |
| LM2596 #1 | **5.00 V** | 4.95–5.10 | MQ heaters and HC-SR04 are tolerant |
| LM2596 #2 | **3.30 V** | 3.25–3.35 | Above 3.6V destroys the LoRa module |

## Current budget — check this before you trust the 5V/2A rail

| Load | Typical | Peak |
|---|---|---|
| MQ-5 heater | 150 mA | 150 mA |
| MQ-6 heater | 150 mA | 150 mA |
| MQ-7 heater | 150 mA | 150 mA |
| MQ-135 heater | 150 mA | 150 mA |
| HC-SR04 ×3 | 45 mA | 45 mA |
| MG90S servo ×2 | 200 mA | **1400 mA (stall)** |
| **Total** | **845 mA** | **2045 mA** |

Two servos stalling simultaneously puts you over 2A. That browns out
the MQ heaters, gas readings go wild, and it looks like a sensor fault.

**Fix, pick one:**
- Move the servos to their own LM2596 (cheapest, one more module), **or**
- Software-limit the pan-tilt so it never drives against an end stop,
  and add a 1000 µF electrolytic across the 5V rail to ride out
  transients.

For a 15-day timeline, do the capacitor plus a software limit. Give the
servos their own rail only if you see brownouts.

## Grounding — the rule that prevents a week of ghost bugs

**Star ground.** Every ground returns to the battery negative terminal
directly. Do not daisy-chain grounds through modules.

The motor return current is 10–20 A of spiky, noisy current. If that
current shares a wire with your sensor ground, its voltage drop appears
as noise on every analog reading you take. Gas sensors will jitter,
sonar will report ghosts, and you will blame the sensors.

```
BAD  — motor return runs through the breadboard rail:
   Battery(-) ── MDD10A ── breadboard GND rail ── MQ sensors ── ESP32
                             ↑ 15A of motor noise passes through here

GOOD — separate paths meeting at one point:
   Battery(-) ─┬── MDD10A GND        (16 AWG, direct, short)
               ├── buck converter GNDs (18 AWG)
               └── logic GND rail     (22 AWG)
```

The logic ground and the motor ground must still be **connected** —
they meet at the star point. They must not **share a wire**.

## Wire gauge

| Run | Gauge | Reason |
|---|---|---|
| Battery → switch → fuse → distribution | 16 AWG | 20 A |
| Distribution → MDD10A | 16 AWG | 20 A |
| MDD10A → each motor | 18 AWG | ~3 A per motor |
| Distribution → buck converters | 18 AWG | 2–5 A |
| XL4016 → Pi 5 | 18 AWG | 5 A |
| 5V rail → sensors | 22 AWG | <1 A |
| All signal wires | 24–26 AWG jumpers | mA |

---

# PART 2 — RESISTOR SHOPPING LIST

Buy these before you start. Running out mid-build stalls you for a day.

| Value | Qty | Used for |
|---|---|---|
| 10 kΩ | **20** | Dividers (top leg) ×9, motor pulldowns ×4, LoRa RST ×1, MOSFET gate ×1, spares |
| 15 kΩ | **12** | Dividers (bottom leg) ×9, spares |
| 4.7 kΩ | 4 | I2C pull-ups, only if the bus scan fails |
| 220 Ω | 4 | MOSFET gate series, LED series |

All 1/4 W, 5% is fine. Buy 1% if the shop has it — it tightens your
divider accuracy and costs almost nothing.

## The divider — you build this nine times

Same circuit for every 5V signal entering the ESP32.

```
   5V signal in ──────┬──────[ 10k ]──────┬────── to ESP32 pin
   (AOUT or ECHO)     │                   │
                      │                 [ 15k ]
                      │                   │
                      └───────────────────┴────── GND
```

Output = input × 15 / (10 + 15) = **input × 0.6**. So 5.0 V → 3.0 V,
which sits safely under the ESP32's 3.3 V ceiling with headroom.

Firmware multiplies by 1.667 to recover the real value.

**Nine dividers total:** 4 gas (AOUT) + 3 sonar (ECHO) + 2 encoder
(only if your encoders output 5V — measure first).

---

# PART 3 — CONNECTION MATRIX

## 3.1 ESP32 DevKit V1 — every pin

| ESP32 pin | Direction | Connects to | Via |
|---|---|---|---|
| VIN / 5V | in | **nothing** — powered by USB from Pi | — |
| GND | — | logic ground rail | 22 AWG |
| 3V3 | out | LoRa VCC, MPU6050 VCC, BME280 VCC | 22 AWG |
| IO36 | in | MQ-5 AOUT | 10k/15k divider |
| IO34 | in | MQ-6 AOUT | 10k/15k divider |
| IO39 | in | MQ-7 AOUT | 10k/15k divider |
| IO35 | in | MQ-135 AOUT | 10k/15k divider |
| IO15 | out | MQ-7 heater MOSFET gate | 220Ω series + 10k to GND |
| IO21 | bidir | MPU6050 SDA, BME280 SDA | direct |
| IO22 | out | MPU6050 SCL, BME280 SCL | direct |
| IO2 | out | TRIG on all three HC-SR04 | direct (3.3V is enough) |
| IO13 | in | HC-SR04 front ECHO | 10k/15k divider |
| IO14 | in | HC-SR04 left ECHO | 10k/15k divider |
| IO27 | in | HC-SR04 right ECHO | 10k/15k divider |
| IO16 | in | left middle motor encoder OUT | divider if 5V encoder |
| IO17 | in | right middle motor encoder OUT | divider if 5V encoder |
| IO5 | out | LoRa NSS | direct |
| IO18 | out | LoRa SCK | direct |
| IO19 | in | LoRa MISO | direct |
| IO23 | out | LoRa MOSI | direct |
| IO4 | in | LoRa DIO0 | direct |
| IO25 | out | MDD10A PWM1 (left) | direct + **10k pulldown** |
| IO26 | out | MDD10A DIR1 (left) | direct + **10k pulldown** |
| IO32 | out | MDD10A PWM2 (right) | direct + **10k pulldown** |
| IO33 | out | MDD10A DIR2 (right) | direct + **10k pulldown** |
| USB | bidir | Raspberry Pi 5 USB port | USB cable (data + 5V) |

**Never wire:** IO6–IO11 (internal flash — the board will not boot),
IO12 (boot strap — intermittent boot failures that look random).

**IO15 caveat:** also a boot strap pin. Safe as an output *only* with
the 10 kΩ gate pulldown fitted, which the MOSFET circuit needs anyway.
Fit the pulldown or leave IO15 unwired.

**ESP32 power note:** the ESP32 is powered over its USB cable from the
Pi 5. Do not also feed VIN from the 5V rail — two sources fighting over
one regulator. One cable carries data and power both.

## 3.2 Gas sensors — MQ-5, MQ-6, MQ-7, MQ-135

Identical wiring for all four except the pin.

| Module pin | Connects to |
|---|---|
| VCC | 5V rail |
| GND | logic ground rail |
| AOUT | 10k/15k divider → ESP32 (see table above) |
| DOUT | **leave unconnected** |

DOUT is a comparator output against an onboard trimpot. It tells you
"above threshold" where the threshold is whatever the pot happens to be
set to. Useless for anything quantitative. Ignore it.

### MQ-7 heater MOSFET (needed for proper CO readings)

MQ-7 must cycle its heater 5.0 V for 60 s, then 1.4 V for 90 s. The
module has no way to do this on its own.

```
   5V rail ──────────── MQ-7 VCC (heater)

   MQ-7 GND ─────────── IRLZ44N DRAIN
   IRLZ44N SOURCE ───── GND star
   IRLZ44N GATE ──┬──[220Ω]── ESP32 IO15
                  │
                [10k]
                  │
                 GND
```

The 10k gate-to-GND is mandatory: it holds the MOSFET off during boot
and holds the IO15 strap pin low, which is the state the ESP32 needs to
boot normally.

**No MOSFET?** Wire MQ-7 GND straight to ground like the others, set
`MQ7_DUTY_CYCLE 0` in `config.h`, and label CO as a relative indicator
on the dashboard. Honest fallback, acceptable for the demo.

## 3.3 HC-SR04 ×3

| Module pin | Front | Left | Right |
|---|---|---|---|
| VCC | 5V rail | 5V rail | 5V rail |
| GND | GND rail | GND rail | GND rail |
| TRIG | IO2 | IO2 | IO2 (all three on one wire) |
| ECHO | → divider → IO13 | → divider → IO14 | → divider → IO27 |

TRIG is one wire branching to three modules. That is why all three fire
simultaneously and why the crosstalk fix is in software — see the S05
sketch header.

ECHO is a **5 V output**. Divider on all three, no exceptions.

Mounting: front facing forward, left at 90° port, right at 90°
starboard. Keep them at least 5 cm apart and do not let them see each
other's faces.

## 3.4 I2C bus — MPU6050 + BME280

| Module | VCC | GND | SDA | SCL | Address |
|---|---|---|---|---|---|
| MPU6050 | 3.3V | GND | IO21 | IO22 | 0x68 |
| BME280 | 3.3V | GND | IO21 | IO22 | 0x76 (some clones 0x77) |

Two modules, same two signal wires. Add 4.7 kΩ from SDA→3.3V and
SCL→3.3V **only if the S04 bus scan finds nothing** — most breakouts
already carry pull-ups and doubling up can make the bus worse.

**Mount BME280 away from the MQ sensors.** The MQ heaters run hot, and
BME280's temperature reading feeds the gas compensation maths. Sitting
it in the heaters' warm air poisons every gas reading you take.

**MPU6050 mounting matters:** rigid to the chassis, axes aligned to the
robot's axes, as close to the centre of rotation as you can manage. On
foam tape it reads vibration instead of motion.

## 3.5 LoRa RA-02 SX1278

| LoRa pin | Connects to |
|---|---|
| VCC | **3.3V only** |
| GND | GND rail |
| NSS | IO5 |
| SCK | IO18 |
| MISO | IO19 |
| MOSI | IO23 |
| DIO0 | IO4 |
| RST | 3.3V through a 10 kΩ resistor |
| DIO1–DIO5 | leave unconnected |
| ANT | spring antenna, **fitted before power** |

RST is not on a GPIO. Firmware uses `LoRa.setPins(5, -1, 4)` — the `-1`
means "RST is handled in hardware".

The RA-02 has no onboard regulator. 5V kills it the instant you apply
power. Meter the rail first.

## 3.6 MDD10A + motors

| MDD10A | Connects to |
|---|---|
| PWR + | distribution block (raw 11.1 V, after the 20 A fuse) |
| PWR − | GND star point, 16 AWG, direct |
| M1A / M1B | left side motors (3 motors in parallel) |
| M2A / M2B | right side motors (3 motors in parallel) |
| PWM1 | ESP32 IO25 |
| DIR1 | ESP32 IO26 |
| PWM2 | ESP32 IO32 |
| DIR2 | ESP32 IO33 |
| GND (signal) | logic GND rail |

Six motors, three per side, wired in parallel per channel. Each 12 V BO
motor draws roughly 0.3 A free-running and up to 1.5 A stalled, so a
stalled side is ~4.5 A against the MDD10A's 10 A continuous rating.
Comfortable.

**Parallel wiring per side:**
```
   MDD10A M1A ──┬── front-left motor +
                ├── middle-left motor +
                └── rear-left  motor +

   MDD10A M1B ──┬── front-left motor −
                ├── middle-left motor −
                └── rear-left  motor −
```

**If a motor spins backwards, swap that motor's two wires at the
terminal.** Do not correct it in firmware. You will forget, and it will
confuse you badly during the demo when the mixer signs stop matching
reality.

### The four pulldowns — do not skip

```
   ESP32 IO25 ──┬── MDD10A PWM1
                └──[10k]── GND

   (repeat identically for IO26, IO32, IO33)
```

Those four pins float for roughly 200 ms on every boot, brownout and
code upload, before `setup()` runs. The MDD10A acts on whatever it sees
during that window. Firmware cannot fix this because the firmware is
not running yet.

## 3.7 Encoders — middle wheels only

| Encoder wire | Left motor | Right motor |
|---|---|---|
| VCC | 3.3V (or 5V — check the module) | same |
| GND | GND rail | GND rail |
| OUT / A | IO16 | IO17 |
| B channel | unconnected (no free pins) | unconnected |

**Measure the encoder output voltage with a multimeter before wiring.**
Many hall encoders on 12 V gearmotors swing to 5 V. If yours does, add
a 10k/15k divider like everything else.

Only one channel each, so you get speed but not direction. The firmware
applies the sign from the commanded motor direction. Odometry is wrong
if the wheel is back-driven — sliding down a slope with motors off —
which is a known and accepted limitation.

## 3.8 Raspberry Pi 5

| Pi pin | BCM | Connects to |
|---|---|---|
| Pin 2 / 4 | 5V | XL4016 5.1 V rail |
| Pin 6 / 9 / 14 | GND | GND star |
| Pin 3 | GPIO2 SDA | AMG8833 SDA |
| Pin 5 | GPIO3 SCL | AMG8833 SCL |
| Pin 1 | 3.3V | AMG8833 VCC |
| Pin 32 | GPIO12 | pan servo signal (MG90S) |
| Pin 33 | GPIO13 | tilt servo signal (MG90S) |
| Pin 11 | GPIO17 | LED bar MOSFET gate (220Ω + 10k pulldown) |
| Pin 8 | GPIO14 TXD | NEO-6M GPS RX |
| Pin 10 | GPIO15 RXD | NEO-6M GPS TX |
| USB-A | — | ESP32 DevKit (data + 5 V) |
| USB-A | — | USB sound card (MAX9814 mic + PAM8403 out) |
| CSI 0 | — | forward driving camera |
| CSI 1 | — | pan-tilt inspection camera |

**Servo power does not come from the Pi.** MG90S signal wire goes to the
GPIO; its red wire goes to the 5 V rail, its brown to the GND star.
Drawing servo current through Pi header pins browns out the Pi.

**GPS on the Pi, not the ESP32.** GPS is a receive-only satellite
device and belongs with the SSD for track logging. IO16/17 on the ESP32
are encoders now.

**Pi 5 config.txt additions:**
```
usb_max_current_enable=1
dtparam=i2c_arm=on
enable_uart=1
dtoverlay=disable-bt
```
Without `usb_max_current_enable=1` the Pi limits all USB ports to
600 mA combined, and your ESP32 link becomes unreliable in a way that
looks like a bad cable.

**Active cooling is mandatory.** YOLO inference inside a closed chassis
thermally throttles the Pi 5 within minutes.

---

# PART 4 — BREADBOARD LAYOUT

You pivoted to breadboard for the demo. That is the right call at 15
days, but breadboards fail in specific ways. Plan around them.

## What goes on the breadboard

- All nine divider networks
- I2C bus distribution
- Logic-level signal routing
- The four motor pulldowns
- MQ-7 gate network

## What must NEVER touch the breadboard

- Battery raw 11.1 V
- Anything between the MDD10A and the motors
- The Pi's 5 V feed

Breadboard contacts handle about 1 A before they heat and lose contact
pressure permanently. Motor current will destroy the strip and give you
intermittent faults that move around as you poke at them.

## Suggested layout, full-size board

```
 ┌──────────────────────────────────────────────────────────────┐
 │ + 5V rail  ════════════════════════════════════════════      │
 │ − GND rail ════════════════════════════════════════════      │
 │                                                              │
 │  [ MQ-5  ][ MQ-6  ][ MQ-7  ][MQ-135]     ← dividers, 4 cols   │
 │   10k/15k  10k/15k  10k/15k  10k/15k                         │
 │                                                              │
 │  ┌────────────────────────┐                                  │
 │  │      ESP32 DevKit      │  ← straddles the centre channel   │
 │  │  (a 30-pin board fits  │                                  │
 │  │   a full-size board    │                                  │
 │  │   with 1 free column   │                                  │
 │  │   each side — tight)   │                                  │
 │  └────────────────────────┘                                  │
 │                                                              │
 │  [SR04-F][SR04-L][SR04-R]   [MPU][BME]   [ 4× 10k pulldown ] │
 │   dividers ×3                I2C          for motor pins     │
 │                                                              │
 │ + 3.3V rail ═══════════════════════════════════════════      │
 │ − GND rail  ═══════════════════════════════════════════      │
 └──────────────────────────────────────────────────────────────┘
```

The DevKit V1 is wide. On many breadboards it covers every hole on one
side. If yours does, use **two breadboards side by side**: ESP32 alone
on one, everything else on the other, with the power rails bridged.

## Breadboard survival rules

1. **Solid-core 22 AWG for permanent runs.** Stranded jumper wire works
   loose under vibration — and your robot vibrates constantly.
2. **Colour discipline.** Red = 5V, orange = 3.3V, black = GND,
   everything else = signal. When debugging at 2 AM this is what saves
   you.
3. **100 nF ceramic across power and ground next to each module.**
   Cheap, and it kills a whole class of noise problems.
4. **1000 µF electrolytic across the 5V rail.** Absorbs servo and MQ
   heater current steps. Mind the polarity — backwards electrolytics
   vent.
5. **Hot-glue the finished board.** After it works, glue along the wire
   entries. It survives transport to the venue. Do not glue before it
   works.
6. **Photograph the working board.** If a wire pulls out on demo day
   you will not remember where it went.

---

# PART 5 — BUILD ORDER

Wire only what the current stage needs. Each row here matches a sketch
in `SAHAYAK_ESP32_BRINGUP/`.

| Step | Wire this | Flash | Check before power |
|---|---|---|---|
| 1 | Buck converters, no loads | — | Each output metered and set |
| 2 | ESP32 USB to laptop only | S00 | — |
| 3 | MQ-5 + divider | S01 | 5V on MQ VCC, 3.0V max at IO36 |
| 4 | MQ-7 + divider (+ MOSFET) | S02 | Gate pulldown fitted |
| 5 | MQ-6, MQ-135 + dividers | S03 | All four AOUT under 3.0V |
| 6 | MPU6050, BME280 | S04 | **3.3V** on both, not 5V |
| 7 | 3× HC-SR04 + dividers | S05 | All three ECHO divided |
| 8 | 2× encoders | S06 | Encoder output voltage measured |
| 9 | LoRa + 10k RST | S07 | **3.3V** metered, antenna on |
| 10 | MDD10A + pulldowns + motors | S08 | **Robot on blocks** |
| 11 | Pi USB link | S09 | `DEBUG_HUMAN 0` in config.h |

---

# PART 6 — PRE-POWER CHECKLIST

Run this every time before you connect the battery. It takes 90 seconds
and it has saved every team that bothered.

**Multimeter on continuity (beep mode), battery disconnected:**

- [ ] No beep between 5V rail and GND rail
- [ ] No beep between 3.3V rail and GND rail
- [ ] No beep between 3.3V rail and 5V rail
- [ ] No beep between battery + and battery −
- [ ] Beep from every module's GND pin to the star point

**Multimeter on DC volts, battery connected, no modules plugged in:**

- [ ] XL4016 output reads 5.05–5.15 V
- [ ] LM2596 #1 reads 4.95–5.10 V
- [ ] LM2596 #2 reads 3.25–3.35 V
- [ ] Battery reads above 11.1 V (below 9.9 V, stop and charge)

**Visual:**

- [ ] LoRa antenna fitted
- [ ] 20 A fuse in place
- [ ] All four motor pins have their 10 kΩ pulldown
- [ ] Nothing 3.3 V is sitting on a 5 V rail
- [ ] Electrolytic capacitor polarity correct
- [ ] Robot on blocks if motors are wired

**First power-on:** switch on and immediately put a finger near — not
on — each regulator and the MDD10A. Anything hot within 10 seconds
means kill the power and recheck. Nothing in this build should be more
than mildly warm at idle.

---

# PART 7 — FAULT TABLE

| Symptom | Likely cause | Check |
|---|---|---|
| ESP32 will not boot / reboot loops | Something on IO12, or 5V rail sagging | Unplug IO12; meter 5V under load |
| Gas readings jump when motors run | Motor current sharing the sensor ground | Re-route to star ground |
| All four gas channels move together | Shared ground too thin, or 5V sagging | Thicker GND wire; check rail under load |
| Sonar reads 255 always | ECHO divider wrong way round | Divider midpoint goes to ESP32, not the top |
| Sonar random spikes in corridors | Crosstalk (expected) | Software filter handles it; verify S05 median is active |
| I2C scan finds nothing | Pull-ups, or 5V on a 3.3V part | Add 4.7k; verify VCC is 3.3V |
| LoRa `begin()` hangs | RST floating, or MISO/MOSI swapped | 10k RST to 3.3V; recheck SPI |
| LoRa works at 1 m, dead at 20 m | Antenna not fitted, or SF/BW mismatch | Match all radio settings both ends |
| Motors twitch on every reset | Missing pulldowns | Fit 4× 10k |
| One side drives backwards | Motor polarity | Swap that motor's two wires |
| Pi reboots when motors start | Shared rail, or brownout | Pi must be on its own XL4016 |
| Pi USB link drops randomly | `usb_max_current_enable` missing | Add to config.txt, reboot |
| ESP32 serial garbage on the Pi | `DEBUG_HUMAN` set to 1 | Set to 0 and reflash |

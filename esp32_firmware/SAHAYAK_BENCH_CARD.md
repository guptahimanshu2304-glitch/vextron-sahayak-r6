# SAHAYAK — BENCH QUICK CARD

Print this. Tape it to the bench. Tick as you wire.

## VOLTAGE — GET THIS WRONG AND SOMETHING DIES

```
3.3V ONLY :  LoRa RA-02 · MPU6050 · BME280 · AMG8833(Pi)
5V ONLY   :  MQ-5 · MQ-6 · MQ-7 · MQ-135 · HC-SR04 ×3 · MG90S ×2
5.1V ONLY :  Raspberry Pi 5
RAW 11.1V :  MDD10A motor terminals — nothing else, ever
```

## ESP32 PIN CARD

```
        ┌─────────── ESP32 DevKit V1 ───────────┐
  EN    │                                       │  VIN  ── nc (USB powered)
  IO36  │ MQ-5 AOUT      (divider)              │  GND  ── GND rail
  IO39  │ MQ-7 AOUT      (divider)              │  IO13 ── SR04 F ECHO (div)
  IO34  │ MQ-6 AOUT      (divider)              │  IO12 ── ✗ NEVER
  IO35  │ MQ-135 AOUT    (divider)              │  IO14 ── SR04 L ECHO (div)
  IO32  │ MDD10A PWM2 R  (+10k pulldown)        │  IO27 ── SR04 R ECHO (div)
  IO33  │ MDD10A DIR2 R  (+10k pulldown)        │  IO26 ── MDD10A DIR1 L (+10k)
  IO25  │ MDD10A PWM1 L  (+10k pulldown)        │  IO25 ── see left
  IO26  │ see right                             │  IO33 ── see left
  IO27  │ see right                             │  IO32 ── see left
  IO14  │ see right                             │  IO35 ── see left
  IO12  │ ✗ NEVER                               │  IO34 ── see left
  IO13  │ see right                             │  IO39 ── see left
  GND   │ GND rail                              │  IO36 ── see left
  VIN   │ nc                                    │  EN   ── nc
        │                                       │
        │  IO23 MOSI  IO22 SCL  IO21 SDA        │
        │  IO19 MISO  IO18 SCK  IO5  NSS        │
        │  IO17 ENC-R IO16 ENC-L IO4  DIO0      │
        │  IO2  TRIG  IO15 MQ7-GATE             │
        └───────────────────────────────────────┘

  ✗ NEVER WIRE: IO6 IO7 IO8 IO9 IO10 IO11 IO12
```

## NINE DIVIDERS — 10k top, 15k bottom, midpoint to ESP32

```
  signal ──[10k]──┬── ESP32
                [15k]
                  │
                 GND        5.0V in → 3.0V out
```

| # | Divider on | Goes to |
|---|---|---|
| 1 | MQ-5 AOUT | IO36 |
| 2 | MQ-6 AOUT | IO34 |
| 3 | MQ-7 AOUT | IO39 |
| 4 | MQ-135 AOUT | IO35 |
| 5 | SR04 front ECHO | IO13 |
| 6 | SR04 left ECHO | IO14 |
| 7 | SR04 right ECHO | IO27 |
| 8 | Encoder L (if 5V) | IO16 |
| 9 | Encoder R (if 5V) | IO17 |

## FOUR PULLDOWNS — 10k from pin to GND

- [ ] IO25 → 10k → GND
- [ ] IO26 → 10k → GND
- [ ] IO32 → 10k → GND
- [ ] IO33 → 10k → GND

*Motor pins float for 200ms on every boot. Firmware cannot fix it.*

## BEFORE EVERY POWER-ON — 90 SECONDS

Continuity (beep), battery OUT:
- [ ] 5V ↔ GND : no beep
- [ ] 3.3V ↔ GND : no beep
- [ ] 3.3V ↔ 5V : no beep
- [ ] BAT+ ↔ BAT− : no beep

Volts, battery IN, modules OUT:
- [ ] XL4016 = 5.05–5.15 V
- [ ] LM2596 #1 = 4.95–5.10 V
- [ ] LM2596 #2 = 3.25–3.35 V
- [ ] Battery > 11.1 V

Eyes:
- [ ] LoRa antenna fitted
- [ ] 20 A fuse in
- [ ] Nothing 3.3 V on a 5 V rail
- [ ] Robot on blocks

## STAGE ↔ SKETCH

| Wire | Flash |
|---|---|
| nothing | S00_hello |
| MQ-5 | S01_mq5 |
| + MQ-7 | S02_mq5_mq7 |
| + MQ-6, MQ-135 | S03_gas_all |
| + MPU6050, BME280 | S04_i2c |
| + 3× HC-SR04 | S05_sonar |
| + encoders | S06_encoders |
| + LoRa | S07_lora |
| + MDD10A, motors | S08_motors |
| + Pi USB | S09_final |

## FIVE WAYS TO KILL HARDWARE

1. LoRa on 5V → dead module
2. LoRa TX with no antenna → dead PA
3. HC-SR04 ECHO direct to GPIO → dead pin
4. No motor pulldowns → lurch on every reset
5. Motor current through breadboard → melted strip

## MQ BURN-IN

24–48 h powered before first calibration. 3 min warm-up on every
power-on. Both are enforced in firmware — do not shortcut them.

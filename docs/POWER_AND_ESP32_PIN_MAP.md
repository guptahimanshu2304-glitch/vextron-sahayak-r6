# Power system and ESP32 pin map (latest known state)

Written from the project notes of 29 Sept to 3 Oct 2026. **[VERIFY]** = never confirmed on the bench.
This is the final wiring of the ESP32 DevKit sensor node.

## POWER SYSTEM (the thing that kills the Pi)

### 4.1 Rails
```
3S LiPo (11.1 V nominal, 12.6 V full)
 -> XT60 -> 30 A fuse -> rocker switch -> POSITIVE BUS      (negative bus direct)
     |-- BTS7960 #1 (left)  B+ / B-   motors directly on the bus
     |-- BTS7960 #2 (right) B+ / B-
     |-- XL4016  -> set 5.1 V (measure AT THE PI PINS, not at the buck) -> Pi 5V pin 2/4 + GND pin 6
     |-- LM2596 #1 -> 5.0 V / 2 A -> sensor rail (MQ heaters ~600 mA, HC-SR04, servos)
     |-- LM2596 #2 -> 3.3 V / 1 A -> LoRa, I2C devices
ALL GROUNDS JOINED to one rail.
```
- A 2200 uF capacitor sits across the Pi's 5 V and GND.
- **The front LED strip was once wired to the XL4016 INPUT. Remove it from there.** It needs its own switch/fuse (strips pull current spikes onto the battery rail).
- `/boot/firmware/config.txt`: `arm_freq=1500`, `arm_boost=0` (CPU capped at 1.5 GHz). Also needed when feeding the Pi from the GPIO 5 V pins: `usb_max_current_enable=1` (otherwise Pi 5 limits all USB ports to 600 mA).

### 4.2 What was measured
- Charger: stable, no issues. Battery: dies when server.py starts.
- Idle on battery: `EXT5V_V` = 4.918 V at only about 0.3 A load. That is already too low.
- Multimeter across the Pi pins on battery: **4.71 V**.
- Pi 5 flags under-voltage at roughly 4.6 to 4.7 V, so there is almost no margin.
- Conclusion reached: **voltage and current are the same problem**. Pi demand (3 to 4 A peaks with cameras + YOLO) plus motor draw on the same battery bus overloads the XL4016 or the battery/wiring, and the rail collapses.

### 4.3 Diagnosis procedure (do this before anything else)
Multimeter DC 20 V, black probe clipped to battery negative. Three points: **A** battery +, **B** XL4016 IN+, **C** Pi pin 2 (5 V).
1. Battery alone off-load: A. Below 11.1 V = charge or replace it.
2. Pi only, motor-driver power disconnected: boot, note A/B/C, start server.py, note A/B/C again. If it still dies, the buck or battery cannot even feed the Pi.
3. Reconnect motors (wheels in the air). Idle and with W pressed: note A/B/C.
4. Read: A sags = battery weak; A fine but B much lower = wiring/connector resistance; A and B fine but C < 4.8 V = XL4016 at its limit or set wrong.

Software-side checks (only work while the Pi is alive):
```bash
vcgencmd pmic_read_adc EXT5V_V      # want 5.05 V or more
vcgencmd get_throttled              # 0x0 is clean; 0x50005 = under-voltage now
vcgencmd measure_temp
dmesg | grep -iE "voltage|throttl"
```
Logging script (run on battery, read the log after a crash):
```bash
cat > ~/pwrlog.sh <<'X'
#!/bin/bash
while true; do
  echo "$(date +%T) $(vcgencmd pmic_read_adc EXT5V_V) $(vcgencmd get_throttled) $(vcgencmd measure_temp)" >> ~/pwr.log
  sleep 0.5
done
X
chmod +x ~/pwrlog.sh && ~/pwrlog.sh &
```

### 4.4 Fixes, in priority order
1. **Give the Pi its own supply**: a 5 V 3 A+ power bank into the USB-C port, or a dedicated second buck from the battery. Only GND is common with the motor side. This is the permanent fix.
2. Remove the LED strip from the XL4016 input.
3. Raise the XL4016 so the voltage AT THE PI PINS is 5.15 to 5.2 V (never above 5.25 V).
4. Thicker, shorter power wires (16 AWG or better), tighten every screw terminal, no breadboard in the Pi's power path.
5. Keep motors disabled (GPIO16 low) until the Pi has booted and the server is up.
6. Heatsink/thermals were checked and are NOT the cause (charger works fine). Do not go back to this theory.

### 4.5 Battery vs charger modes (no code edits needed)
`SAHARA_MODE=BATTERY` (minimal load) or `SAHARA_MODE=CHARGER` (full load), read once at startup.
- BATTERY: `IMGSZ=192`, `DETECT_EVERY=15`, `TARGET_FPS=5`, `JPEG_Q=45`, `NCNN_THREADS=1`, `SINGLE_CAM=True`.
- CHARGER: full YOLO (up to 640 px), both cameras, higher FPS.
- Demo plan: record two clips, a BATTERY clip without YOLO and a CHARGER clip with YOLO on, and sync them.

---

## ESP32 final pin map (as wired 25 Sept 2026)
Final ESP32 pin map as wired on 25 Sept 2026 (27 Sept: right LPWM moved from G33 to G13 because G33 would not drive it):

| ESP32 pin | Function |
|---|---|
| G36 (VP) | MQ-5 AOUT (via 10k/10k divider) |
| G39 (VN) | MQ-6 AOUT (10k/10k) |
| G34 | MQ-7 AOUT (10k/10k) |
| G35 | MQ-135 AOUT (10k/10k) |
| G15 / G16 | Sonar FRONT: TRIG / ECHO |
| G14 / G17 | Sonar RIGHT: TRIG / ECHO |
| G27 / G18 | Sonar LEFT: TRIG / ECHO |
| G21 / G22 | I2C SDA / SCL, 100 kHz (MPU6050 0x68, BMP280 0x77, AMG8833 0x69) |
| G25 / G26 | Left motor RPWM / LPWM |
| G32 / G13 | Right motor RPWM / LPWM |
| G4 | R_EN and L_EN of both BTS7960 |
| G33 | unused now |
| USB | to Pi, `/dev/ttyUSB0`, data link |

Rules:
- Avoid G0, G2, G12, G15 (strapping; G15 is used for FRONT TRIG and works, G13 is the spare if boot problems appear) and G6 to G11 (flash).
- Each sonar has its own TRIG pin (plain wire, no resistor) and fires sequentially 70 ms apart (fixed the crosstalk of the old shared TRIG). Each ECHO goes through a 10k/10k divider (5 V echo to 3.3 V).
- MQ modules: RL = 10 kohm (NOT 1 kohm), VCC_GAS = 5.08 V, divider 10k/10k so `DIVIDER_SCALE = 2.000`. Provisional Ro: MQ-5 = 6429, MQ-6 = 4210, MQ-7 = 2445, MQ-135 = 14042. Needs 24 to 48 h burn-in before final calibration. MQ-7 is the CO sensor and should run a heater duty cycle **[VERIFY implemented]**. MQ-135 is only a general air-quality index, not a calibrated CO/methane sensor.
- **Reverse VCC/GND kills an HC-SR04 instantly** (one died already).
- Power split: MQ heaters (~600 mA) on their own buck; ESP32 + 3 sonar + BMP280 + MPU6050 (~450 mA) on a separate supply; grounds joined.
- Firmware: `SAHAYAK_FINAL.ino`. Non-blocking `millis()` loops (no `delay()`), CRC16-CCITT framed packets, 250 ms drive watchdog, ultrasonic auto-stop, thermal frame every 500 ms (2 Hz, reduced from 4 Hz after serial overflow). Arduino IDE; libraries: LoRa (sandeepmistry), TinyGPS++, Adafruit MPU6050, Adafruit BMP280. Watch out for copy-pasted em-dash characters that break the Arduino compile.
- Pi to ESP32 serial: USB, `/dev/ttyUSB0`, baud **[VERIFY, probably 115200]**. Pi side read must drain `in_waiting` fully and cap the buffer (`if len(buf) > 8192: buf = buf[-4096:]`), otherwise stale data and NOLINK appear.

**Why the old ESP32 probably died (hypotheses, unverified):** it was powered from the Pi's weak USB rail, and any of these would also kill a new board: 5 V on a GPIO (sonar ECHO without the divider, MQ AOUT without the divider), a 5 V/3.3 V breadboard short, reversed power. Before powering a new board: continuity-test the 3.3 V and 5 V rails for shorts, check every divider, power it from the LM2596 5 V rail (or a powered USB hub) with a 470 to 1000 uF capacitor, and bring it up first ALONE with only the laptop and Serial Monitor.

**PIN CONFLICT TO RESOLVE BEFORE REWIRING:** the LoRa SPI pins in the old firmware (NSS G5, SCK G18, MISO G19, MOSI G23, DIO0 G4, RST G33 or EN) collide with the final map: G18 is the LEFT sonar ECHO and G4 is the motor enable. The final map lists no LoRa pins at all **[VERIFY how this was resolved in SAHAYAK_FINAL.ino]**.

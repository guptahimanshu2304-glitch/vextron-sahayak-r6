# SAHAYAK · VEXTRON R6

A teleoperated 6-wheel rocker-bogie disaster-response robot. An operator drives it from a browser over Wi-Fi, watches live video, and gets on-board person detection and sensor readings. Built as a student prototype for **Smart India Hackathon 2026 (SIH26218, Robotics and Drones, search and rescue)**.

**Demo video:** https://youtu.be/-uO5ucYMja0

## Photos

| Top view | Front view | Side view |
|---|---|---|
| ![top](docs/images/photos-to-add/top-view.jpg) | ![front](docs/images/photos-to-add/front-view.jpg) | ![side](docs/images/photos-to-add/side-view.jpg) |

![dashboard](docs/images/photos-to-add/dashboard.png)

*(Add your own photos to `docs/images/photos-to-add/` with the names above; see the README in that folder.)*

Brain of the robot, a Raspberry Pi 5 with active cooler and official 27 W supply, and its 32 GB microSD:

| Pi 5 + PSU | Pi 5 underside |
|---|---|
| ![pi](docs/images/hardware/raspberry-pi5-with-psu.jpg) | ![pi back](docs/images/hardware/raspberry-pi5-underside-32gb-sd.jpg) |

## What it does

- **Teleoperation:** browser dashboard (WASD or gamepad), commands at 20 Hz over WebSocket.
- **Safety:** motors stop 0.6 s after the last command (dead-man). After 6 s of link silence the robot retraces its recorded path home. This uses dead reckoning without encoders, so it drifts.
- **Video and AI:** MJPEG camera stream; YOLOv8n person detection exported to NCNN, 13.2 FPS at 640×640 on the Pi 5.
- **Sensors (ESP32 node, live readings on the dashboard):** 3× HC-SR04 ultrasonic, MPU6050 IMU, BMP280 pressure/temperature, MQ-5 / MQ-6 / MQ-7 / MQ-135 gas, NEO-6M GPS, AMG8833 thermal array. Gas calibration is provisional.
- **Security:** login with PBKDF2-hashed password before control or video.
- **Measured:** top speed 0.235 m/s.

## Hardware

| Part | Detail |
|---|---|
| Compute | Raspberry Pi 5 8 GB (Debian Trixie), ESP32 DevKit V1 sensor node |
| Drive | 6× Johnson 12 V 60 RPM geared motors (~17 kg·cm), 2× BTS7960 drivers, three motors per side |
| Power | 3S LiPo, 30 A fuse, XL4016 to 5.1 V for the Pi, LM2596 rails for sensors |
| Chassis | 2 mm laser-cut mild steel, 380×240 mm body, rocker-bogie |
| Cameras | 2× OV5647 (front/YOLO and downward path view) |

Mild steel blocks radio, so GPS and antennas sit outside the metal.

## Repository layout

| Folder | What it is |
|---|---|
| `pi_server/` | Raspberry Pi server and dashboard (`server.py`, `dash.html`, `login.html`, `auth.py`), tests. See `pi_server/README.md`. |
| `esp32_firmware/` | ESP32 bring-up sketches, one sensor at a time, up to `NINE_SENSORS` and `S09_final`. |
| `hardware/cad/` | OpenSCAD parametric chassis, Rev C. |
| `docs/` | Power and pin map, wiring master, images. |

## Quick start (Pi)

```bash
cd pi_server
pip install -r requirements.txt
cp .env.example .env            # then set the password hash
python3 make_password_hash.py   # paste its output into .env
./run.sh                        # dashboard at http://sahayak.local:8000
```

`sahayak.service` runs it at boot with systemd.

## Pin maps: check before flashing

The 21 Sept 2026 sketches (`S09_final/config.h`) use an older pin map. The final wiring from 25 Sept is in `docs/POWER_AND_ESP32_PIN_MAP.md` (BTS7960 drivers, one sonar TRIG per sensor, 10 kΩ MQ load resistors). Use the pin map document as the source of truth.

## Notes

- Power the Pi from a 5.1 V rail and measure the voltage at the Pi board under load.
- Return-home uses dead reckoning without encoders, so it drifts; encoders are a planned upgrade.

## Concepts and future work (not built)

These are design studies with estimated numbers, not working hardware.

**R6-T:** tracked version with flippers for rubble.

![R6-T](docs/images/concepts/VEXTRON_R6T_tracked_flipper_concept.png)
![size comparison](docs/images/concepts/VEXTRON_R6_vs_R6T_size_comparison.png)

**Rubble comms:** fibre tether plus dropped wireless relay nodes.

![hybrid link](docs/images/concepts/VEXTRON_R6T_hybrid_link_diagram.png)
![gateway mesh](docs/images/concepts/VEXTRON_R6T_gateway_mesh_diagram.png)
![node](docs/images/concepts/VEXTRON_relay_node_concept.png)
![node block diagram](docs/images/concepts/VEXTRON_R6T_relay_node_block_diagram.png)
![node magazine and range](docs/images/concepts/VEXTRON_R6T_node_magazine_and_range.png)

Other future scope: encoders and IMU fusion with 2D lidar SLAM for return-home, drone mapping, wider disaster response.

## Team

SAHAYAK team, SIH 2026. Mentors: Prof. Jasmine Saini and Shweta Shrivastava.

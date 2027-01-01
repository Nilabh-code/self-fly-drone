# Self Fly Drone

A tiny ESP32-S3 quadcopter that flies itself — camera-based position hold, custom-built motor driver, no flight controller board bought off the shelf.

## The idea

- **Brain:** one ESP32-S3 (the CAM board) does everything — PID + motor control on core 0, WiFi/UDP link on core 1.
- **Self-flying:** the ESP32-S3 CAM streams video over WiFi; a laptop runs OpenCV optical flow (+ ArUco wall markers) and sends velocity setpoints back over UDP. Gentle hover position hold, not waypoint autonomy.
- **Motors:** 4× toy-class brushed DC motors (owned), driven by a **discrete MOSFET driver we build ourselves** — no DRV8833, no breakout boards.
- **Brain hardware:** Raspberry Pi not needed — the laptop is the "vision computer", the ESP32 is the flight controller.

## Status

| Phase | What | State |
|---|---|---|
| 0 | Parts ordered | ✅ done (Dec 30) |
| 1 | Solder custom motor driver on perfboard | ⬜ |
| 2 | Bench-test each motor channel | ⬜ |
| 3 | IMU attitude + PID (props off) | ⬜ |
| 4 | Camera stream + laptop optical flow | ⬜ |
| 5 | First hover test | ⬜ |

## BOM

### Ordered (local vendor, ₹3,330, Dec 30)
| Item | Qty | Notes |
|---|---|---|
| ESP32-S3 CAM board | 1 | flight controller + video, ₹1,860 |
| Si2302 N-MOSFET | 10 | motor driver switches (4 used, spares) |
| 10kΩ resistor | 10 | MOSFET gate pull-downs |
| 1N4148 diode | 10 | motor flyback diodes |
| MPU6050 | 1 | IMU (accel + gyro) |
| 500mAh LiPo (1S) | 1 | main battery |
| Green perfboard | 1 | driver board |
| Solder wire | 1 | — |

### Owned
- 4× toy-class brushed DC motors
- 1S LiPo charger (1S-capable — confirm before first charge)

### Not yet ordered
- VL53L0X ToF altitude sensor (optional — hover will be camera-only without it)

## Design docs

- [docs/motor-driver.md](docs/motor-driver.md) — the custom Si2302 driver: why unidirectional, per-channel wiring, power tree, bring-up procedure.
- [docs/flight-plan.md](docs/flight-plan.md) — camera config (down-facing optical flow), control architecture, flight modes, capability roadmap, flying progression, thrust budget.
- [docs/board-pinout.md](docs/board-pinout.md) — ESP32-S3 CAM board (Freenove FNK0085 clone) camera/microSD/reserved pin map + verified build settings.

## Firmware

- [firmware/cam_stream/](firmware/cam_stream/) — v4 **WiFi video**: joins your home WiFi (STA; credentials in gitignored `config.h` — copy `config.h.example`; falls back to its own AP if the join fails) and serves on-device software JPEG (JPEGENC, grayscale): `/stream` MJPEG (~34 fps QVGA), `/frame`, `/size?name=qqvga|qvga|vga`, `/stats`. Serial control protocol kept (PING/INFO/SIZE/STREAM/STOP/WIFI @ 921600). Build: `arduino-cli compile --fqbn "esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi" firmware/cam_stream`
- [tools/live_view.py](tools/live_view.py) — fallback relay: serial frames → MJPEG at http://localhost:8361 (only for the serial path; owns /dev/ttyACM0, stop before re-flashing).

## Control architecture (target)

```
[laptop]  OpenCV optical flow + ArUco markers  ──UDP──▶  [ESP32-S3 core 1]
                                                              │
                                                     [ESP32 core 0]
                                                  attitude PID (MPU6050)
                                                              │
                                              4× PWM ──▶ Si2302 driver ──▶ motors
```

- Motor mix: standard quad X — each motor fixed direction via CW/CCW prop pairs, throttle by PWM duty only.
- Failsafe: link loss → motors cut after 500 ms.
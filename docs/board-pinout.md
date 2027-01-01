# Board Pinout — ESP32-S3-WROOM-1 N16R8 CAM board

Identified from photo + esptool on 2027-01-01: **ESP32-S3 CAM board, Freenove FNK0085
clone family** (sold as "ESP32-S3 CAM" / "ESP32-S3-WROOM-1 N16R8 CAM Development Board").
Chip verified via esptool: ESP32-S3 QFN56 rev v0.2, 16MB quad flash, 8MB **octal** PSRAM,
MAC 84:c7:bb:58:1b:40 (Espressif OUI).

Pin map cross-verified across 3 independent sources (Freenove pinmap, alexex1993/mcu-skills
board-hardware.md, esckaraca/esp32-s3-camera PINOUT.md).

## Camera DVP (24-pin FPC, white ZIF connector mid-board)

| Signal | GPIO |
|---|---|
| SIOD (SCCB data) | 4 |
| SIOC (SCCB clock) | 5 |
| VSYNC | 6 |
| HREF | 7 |
| XCLK | 15 |
| PCLK | 13 |
| Y2 (d0) | 11 |
| Y3 (d1) | 9 |
| Y4 (d2) | 8 |
| Y5 (d3) | 10 |
| Y6 (d4) | 12 |
| Y7 (d5) | 18 |
| Y8 (d6) | 17 |
| Y9 (d7) | 16 |
| PWDN / RESET | not wired (-1 in firmware) |

Sensor: OV2640-class on most batches (OV3660 / GC2145 / GC0308 on later ones) —
esp32-camera auto-detects via SCCB, no sensor selection needed in firmware.

## microSD slot (back of board, 1-bit SDMMC)

| Signal | GPIO |
|---|---|
| CMD | 38 |
| CLK | 39 |
| D0 | 40 |

## Do-not-use pins

| GPIOs | Why |
|---|---|
| 26-32 | quad flash (N16) internal |
| 33-37 | octal PSRAM (R8) internal — silkscreen shows 35-37 on headers, they CONFLICT |
| 19, 20 | native USB D-/D+ |
| 43, 44 | UART0 (the CH340 we flash through) |
| 0 | BOOT button / strapping |

## Other on-board resources

| Resource | GPIO |
|---|---|
| Onboard LED | 2 |
| WS2812 RGB LED | 48 |
| BOOT button | 0 |
| EN/RST button | — |

## Build settings (verified)

- FQBN: `esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi`
- PSRAM must be **opi** (octal), not qspi — N16R8 has octal PSRAM
- Framebuffers in PSRAM (`CAMERA_FB_IN_PSRAM`), fb_count 2 for streaming
- Flash via the CH340 USB-C port → `/dev/ttyACM0` (uucp group needed)
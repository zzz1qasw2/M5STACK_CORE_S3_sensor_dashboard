# M5Stack CoreS3 Sensor Dashboard 🦞

A 4-page sensor dashboard for the **M5Stack CoreS3** (ESP32-S3, 16 MB Flash, 8 MB PSRAM) written in C++ with PlatformIO + Arduino + M5Unified.

**Author:** StephenX &nbsp;·&nbsp; **Version:** V1.0 &nbsp;·&nbsp; **License:** MIT

---

## Features

| Page | Title | What it shows |
|------|-------|---------------|
| 1 | **Light & Proximity** | LTR-553 ambient light + IR proximity (raw + log-scaled bars) |
| 2 | **Attitude (ADI)** | Roll/pitch with an **artificial-horizon style** ball — sky blue above the horizon, earth goldenrod below, with a yellow aircraft symbol in the center |
| 3 | **IMU Raw** | Live accelerometer / gyroscope / magnetometer values, with `|B|` magnitude |
| 4 | **Compass** | Tilt-compensated electronic compass with 8-figure-dance calibration |

### Highlights

- **Flicker-free rendering** via 320×240 RGB565 sprite in PSRAM (single SPI transaction per frame)
- **Tilt-compensated compass heading** (`atan2(-my_h, mx_h)` after accel-derived pitch/roll projection, Freescale AN4248)
- **8-figure-dance hard-iron / soft-iron calibration** for the BMM150 magnetometer (no NVS persistence yet — calibrate on each boot)
- **Exponential moving average LPF** on the magnetometer (α = 0.15)
- **Logarithmic scale bars** for light/proximity so small changes are visible
- **Touch UI:** flick left/right to switch pages, single-tap on compass center to start 8-figure calibration, long-press to mark current heading as North

---

## Hardware

- **Board:** M5Stack CoreS3 (SKU: K128)
- **SoC:** ESP32-S3 (Xtensa LX7 dual-core, 240 MHz)
- **Memory:** 16 MB Flash, **8 MB Octal PSRAM** (required for sprite buffer)
- **Sensors used:**
  - **LTR-553ALS-WA** — ambient light + IR proximity (over I²C)
  - **BMI270** — 6-axis IMU (accel + gyro)
  - **BMM150** — 3-axis magnetometer, accessed through BMI270's Sensor Hub
  - **AXP2101**, **ES7210**, **AW88298**, **GC0308** — managed transparently by M5Unified
- **Display:** ILI9342C, 320×240, landscape (rotation 1)
- **Touch:** FT6336U capacitive

---

## Build & Flash

```bash
# Prerequisite: PlatformIO Core 6.x in your PATH
cd M5STACK_CORE_S3_sensor_dashboard
platformio run                # build only
platformio run -t upload      # build + flash to /dev/ttyACM0
platformio device monitor     # open serial at 115200 baud
```

### Entering download mode

1. Hold the **RST** button for ~3 seconds until the green LED lights.
2. The USB CDC port re-enumerates as `/dev/ttyACM0`.
3. PlatformIO auto-resets into download mode after upload.

### Configuration (`platformio.ini`)

```ini
[env:cores3]
platform = espressif32@7.0.1
board    = m5stack-cores3
framework = arduino
upload_port  = /dev/ttyACM0
monitor_port = /dev/ttyACM0
monitor_speed = 115200
upload_speed  = 1500000
build_flags   = -DBOARD_HAS_PSRAM
                -DARDUINO_USB_CDC_ON_BOOT=1
                -DARDUINO_USB_MODE=1
                -DCORE_DEBUG_LEVEL=3
lib_deps = m5stack/M5Unified@^0.1.17
           m5stack/M5CoreS3@^1.0.1
           bblanchon/ArduinoJson@^7.4.3
```

---

## How to use

### Page 1 — Light & Proximity
- The cyan bar is proximity (PS, 0–2047).
- The yellow bar is ambient light (ALS, 0–65535, gain = 1×).
- Both bars are **log-scaled** so the low end of the range is visible.

### Page 2 — Attitude
- The colored ball is your **artificial horizon**:
  - **Blue** half = sky
  - **Goldenrod** half = earth
  - The **white line** between them is the horizon
  - The **yellow symbol** in the middle is the aircraft
- Tilt the device — the ball stays fixed, the horizon line and colors move *under* the aircraft symbol, just like a real ADI.
- **Long-press the center of the ball for 1 second** to capture the current pose as the zero point (useful if you want a non-default reference orientation).

### Page 3 — IMU Raw
- Live `X Y Z` readings for accel (g) and gyro (deg/s).

### Page 4 — Compass
- Top: heading in degrees + cardinal (N, NE, E, …).
- The **red pointer** points to magnetic north.
- Bottom: raw mag axes, `|B|` magnitude, tilt error.
- **Tilt compensation** is automatic (uses accel-derived pitch/roll).
- **Calibration workflow:**
  1. Single-tap center → start **8-figure dance** (8 seconds, draw 8s in the air while rotating the device in all 3 axes)
  2. After the 8-second window, hard-iron offsets are computed from the min/max bounds.
  3. Hold the device so the screen points in a known direction (e.g. real north) and **long-press center for 1 second** to mark that direction as "north". Heading offset is stored in RAM only.
- Tilt-warning appears in yellow if the device is more than 15° off horizontal.

---

## Architecture

```
┌─────────────── src/main.cpp ───────────────┐
│  setup()                                   │
│    ├─ M5.begin()  (Display + Touch + IMU)  │
│    ├─ splash on real display               │
│    ├─ sprite.createSprite(320, 240) PSRAM  │
│    └─ WiFi.connect() + NTP                │
│                                            │
│  loop()                                    │
│    ├─ sensors_update() @ 20 Hz            │
│    │    ├─ LTR-553 read                   │
│    │    ├─ BMI270 accel/gyro              │
│    │    ├─ BMM150 mag → LPF → hard-iron   │
│    │    │   → tilt-compensated heading    │
│    │    └─ (optional) auto-cal window     │
│    ├─ handleTouch()                        │
│    │    ├─ flick → page nav               │
│    │    ├─ tap (compass) → start 8-figure │
│    │    └─ long-press → set zero / N     │
│    └─ ui_loop() @ 30 FPS                   │
│         └─ frame.fillScreen + drawXxx     │
│         └─ frame.pushSprite(0, 0)         │
└────────────────────────────────────────────┘
```

### Frame timing

- Sensor read: 50 ms (20 Hz) — the IMU/mag don't need more, and 20 Hz is well above human flicker fusion.
- UI redraw: 33 ms (~30 Hz) — kept above 24 Hz to avoid visible stutter, but below the 60 Hz needed only for animation.
- 8-figure-dance sample collection: runs at sensor rate (20 Hz), needs ≥ 100 samples for a valid calibration.

---

## Known limitations

- **No NVS persistence.** Calibration (mag hard-iron, heading offset, IMU zero-point) is lost on reboot. To re-enable, copy the values from RAM into NVS in `setup()` and read them back at boot.
- **No magnetic declination correction.** Heading is magnetic north, not true north. For a true-north display, look up your local declination (e.g. via WMM) and add a constant.
- **No motion fusion.** Heading is derived from accel + mag only; gyro drift is not used. For high-rate dynamics you would want a complementary or Kalman filter.
- **No display backlight control.** The M5CoreS3 backlight is fixed at full brightness.
- **The sprite in PSRAM costs ~150 KB** (320×240×2 bytes). The CoreS3 has 8 MB, so this is fine, but on smaller boards it would not fit.

---

## License

MIT — see `LICENSE` file.

## Acknowledgements

- M5Unified / M5CoreS3 by M5Stack — the abstraction layer that made this clean.
- Tilt-compensation math from Freescale AN4248 / ST AN3192.
- Built with help from 🦞 小陌 (AI assistant, MiniMax-M3).

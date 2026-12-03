# AGENTS.md

Guidance for AI coding agents working in the **Motorcycle Lean & Telemetry Data Logger (`bike-datalogger`)** repository.

## Project Overview

Three tightly coupled subsystems live in this repository:

1. **ESP32 Firmware (`platformio.ini`, `include/`, `src/`):** C++ (Arduino framework over ESP-IDF / FreeRTOS) targeting `ESP32-WROOM-32` DevKit V1 (30-pin). Reads a **BMI160** IMU (I2C) and **u-blox NEO-M8N** GPS (UART2 binary UBX @ 10 Hz), estimates lean angle at **100 Hz**, writes CSV logs to a **FAT32 microSD** (VSPI), and streams 18-byte binary telemetry at **20 Hz** via **NimBLE** (BLE only — no Wi-Fi, no HTTP server, no LittleFS).
2. **Offline Handlebar PWA (`web_app/`):** Zero-dependency vanilla HTML/CSS/JS Progressive Web App using Web Bluetooth (`DataView`), Wake Lock API, and a Cache-First Service Worker (`sw.js`), designed to be served via GitHub Pages (HTTPS) or `localhost` and run 100% offline on Android Chrome.
3. **Post-Ride Python Analyzer (`tools/analyze_log.py`):** Renders an F1-style telemetry sheet (KPI strip, lean/speed/G-force traces, circuit-style GPS map, G-G Friction Circle) and includes an offline `--recompute` replica of the ESP32 complementary filter for tuning parameters on recorded rides.

---

## Build & Verification Commands

Run these checks after modifying the corresponding subsystem:

```bash
# 1. ESP32 Firmware — BOTH real hardware and desk-simulation targets must build with 0 errors/warnings
pio run
pio run -e esp32dev_sim

# 2. Offline PWA — JS syntax + manifest/UUID contract check
node --check web_app/app.js
node --check web_app/sw.js
python -m http.server 8080 --directory web_app

# 3. Python Analyzer — verify summary, offline filter recompute, and chart export
python tools/analyze_log.py --demo --recompute --save demo_check.png
```

---

## Critical Invariants (Do Not Break)

### 1. PlatformIO & Dependency Pinning
- Keep `platform = espressif32@6.9.0` (Arduino ESP32 Core 2.0.x) pinned with `h2zero/NimBLE-Arduino@1.4.2`. Upgrading to Arduino ESP32 Core 3.x breaks NimBLE 1.4.2 APIs.
- Do **not** switch from `NimBLE-Arduino` to standard Bluedroid `BLEDevice`, and do **not** add Wi-Fi, HTTP servers, or `LittleFS`.
- Use ESP32's native `SD`, `SPI`, `Wire`, and `Preferences` libraries only.

### 2. Binary BLE Contract (Firmware ↔ PWA)
- `TelemetryPacket` in `include/telemetry_packet.h` **must remain exactly 18 bytes** (`__attribute__((packed))`, little-endian, enforced by `static_assert(sizeof(TelemetryPacket) == 18)`).
- Any change to packet layout, scaling, `status_flags` bits, `BleCommand` bytes (`0x01`/`0x02`/`0x03`), or UUIDs in `include/config.h` **must be mirrored identically** in `web_app/app.js` (`decodeTelemetryPacket`, `sendControlCommand`, and BLE UUID constants).
- Session peaks (`peak_left_x10`, `peak_right_x10`) are stored and displayed as **positive magnitudes**. Last-corner Peak Hold (5 s) is computed client-side in `web_app/app.js` so the BLE payload stays 18 bytes.

### 3. Dual-Core FreeRTOS Ownership & Non-Blocking Rules
- **Core 1 (`TaskIMU`, priority 5, exact 100 Hz via `vTaskDelayUntil`):** Owns `ImuManager` and `LeanEstimator`. It must **never** touch SPI/SD, allocate heap memory, or block.
- **Core 0 (`TaskGPS`, `TaskSDLogger`, `TaskBLETelemetry`):**
  - `TaskSDLogger` is the **sole owner** of all `SD` open/write/flush/close operations.
  - `NimBLE` callbacks and the physical button (`loop()`) must only set `volatile bool` request flags (`g_reqToggleRec`, `g_reqResetPeaks`, `g_reqCalibrateZero`) consumed by the owning task — never perform SD I/O inside BLE callbacks.
- Cross-core shared structs (`GpsData`, `TelemetryPacket`, and Ring Buffer indices) must remain protected by `portMUX_TYPE` critical sections (`portENTER_CRITICAL` / `portEXIT_CRITICAL`).
- `LOG_RING_BUFFER_SIZE` in `include/config.h` must remain a **power of 2** (currently `512`) because `sd_logger.cpp` uses bitmask wrap-around (`& (N - 1)`).

### 4. Physics, Coordinate Frame & Safety Interlocks
- Vehicle reference frame after mapping in `imu_manager.cpp`:
  - `+X` forward (`ax > 0` accel, `ax < 0` braking; `brake_g = -ax`), `+Y` right, `+Z` down (`az = +1.0 g` stationary upright).
  - `+gx` roll right, `+gy` pitch nose up, `+gz` yaw right.
- Do **not** remove the MEMS proper-acceleration sign mapping (`IMU_MOUNT_Z_DOWN` vs `IMU_MOUNT_Z_UP`) in `imu_manager.cpp` or the mounting offset inclusion (`phi_sensor = lean + roll_offset`) in `lean_estimator.cpp`'s 3D yaw projection (`gy * sin(phi) + gz * cos(phi)`).
- Preserve all safety interlocks:
  - Startup gyro bias calibration (`2.5 s`) aborts and loads last valid bias from NVS if gyro swing exceeds `GYRO_CAL_MAX_SWING_DPS`.
  - `ZERO 0°` (`0x03` / 3 s button hold) is blocked when `speed_kmh > ZERO_CAL_MAX_SPEED_KMH` (`2.0 km/h`).
  - Dynamic `alpha` increases toward `0.995–0.998` during hard braking, bumps, or temporary tunnel GPS loss.
- Recording is **100% manual** (no auto-start on speed). Keep the LED patterns unchanged:
  - `PIN_LED_GPS` (`GPIO 25`): blinking = searching, solid ON = 3D Fix.
  - `PIN_LED_REC` (`GPIO 26`): OFF = standby, slow blink = recording, fast blink = SD error.

### 5. Offline PWA Rules (`web_app/`)
- **Zero external CDNs, fonts, or third-party scripts** — everything must run 100% offline.
- Keep all paths relative (`./`) so the app works identically on `localhost` and GitHub Pages subpaths (`/bike-datalogger/web_app/`).
- Keep `manifest.json` `icons[]` **PNG-only** (`icon-192.png`, `icon-512.png`, `icon-maskable-512.png`); reserve `icon.svg` for `index.html`.
- Whenever modifying cached files in `web_app/`, **bump `CACHE_NAME`** in `web_app/sw.js` (e.g., `motologger-pwa-v3`) so installed PWAs refresh cleanly.
- Keep `sw.js` restricted to `requestUrl.origin === self.location.origin` and serve `./index.html` fallback **only** when `event.request.mode === 'navigate'`.
- All visible PWA UI text must remain in **English** (`REC / STOP`, `RESET PEAKS`, `ZERO 0°`, `Connect MotoLogger`, `Demo Mode`).

### 6. CSV Schema & Python Analyzer Parity
- Exact 15-column CSV schema in `src/sd_logger.cpp`:
  `timestamp_ms,cet_time,lat,lon,speed_kmh,sats,ax,ay,az,gx,gy,gz,lean_deg,brake_g,lat_g`
- If the sensor fusion formula in `src/lean_estimator.cpp` changes, mirror the change in `recompute_lean_angle()` inside `tools/analyze_log.py` so offline filter tuning remains 1:1 with the ESP32.

---

## Code & Documentation Conventions

- **Comments:** Write all code comments in **English**, clear and pedagogical — explain non-obvious C++ and embedded concepts (pointers, references, packed structs, bitmasks, FreeRTOS tasks, spinlocks, register maps) for readers with beginner-to-intermediate C++ experience.
- **Bilingual READMEs:** Keep `README.md` (English) and `README_ES.md` (Spanish) strictly in sync when changing hardware pinout, BLE protocol, CLI flags, or features. Avoid unexplained platform jargon (e.g., prefer "internal non-volatile memory" over raw "NVS" in high-level README summaries).
- **Hardware-less testing:** When adding or altering sensor logic, keep `#if SIMULATE_SENSORS` working so `pio run -e esp32dev_sim` stays valid for bare-ESP32 desk testing.

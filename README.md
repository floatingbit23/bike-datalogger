# Motorcycle Lean & Telemetry Data Logger (ESP32 + BLE PWA)

![PlatformIO](https://img.shields.io/badge/PlatformIO-ESP32-orange?logo=platformio)
![Framework](https://img.shields.io/badge/Framework-Arduino%20%2F%20FreeRTOS-00979D?logo=arduino)
![Bluetooth](https://img.shields.io/badge/BLE-NimBLE%201.4.2-0082FC?logo=bluetooth)
![PWA](https://img.shields.io/badge/PWA-Offline%20Web%20Bluetooth-5A0FC8?logo=pwa)
![Python](https://img.shields.io/badge/Analyzer-Python%203.10%2B-3776AB?logo=python)

> **[🇪🇸 Leer esta documentación en español](README_ES.md)**

A **motorcycle telemetry data logger** built on an **ESP32-WROOM-32**. It measures real **lean angle in corners** (100 Hz IMU + 10 Hz GPS), logs rides to a **microSD** card (CSV format), and streams live telemetry over **BLE (_Bluetooth Low Energy_)** to an **offline PWA (_Progressive Web App_) on a mobile phone (placed on the handlebars)** — with no Wi-Fi, cloud, or mobile data required.

![logo](web_app/icons/icon-192.png)

---

## Key Features

- **True Lean Angle (100 Hz):** Fuses gyroscope yaw + 10 Hz GPS speed to avoid the `~0°` accelerometer error in corners.

- **Smart Calibration & Safety:** Vibration-safe startup gyro calibration, `ZERO 0°` upright offset saved in internal non-volatile memory (locked above `2 km/h`), and bump/tunnel filtering.

- **Dual-Core FreeRTOS:** Core 1 runs deterministic 100 Hz sensor fusion; Core 0 handles GPS, microSD logging, and BLE without drops.

- **Offline Handlebar PWA (`web_app/`):** Dark landscape dashboard with color-coded lean arc, 5 s last-corner peak hold, session peaks, speed, G-bar, Wake Lock, and Demo Mode.

- **Glove-Friendly Controls:** 1 physical button (`REC / STOP`, long press `ZERO 0°` + reset) and 2 status LEDs (GPS Fix & REC/SD).

- **Python Post-Ride Analyzer (`tools/analyze_log.py`):** Generates an F1-style telemetry sheet (KPI strip with distance & duration, lean angle, speed, braking/accel & lateral G, GPS route map, and G-G Friction Circle), with PNG export (`--save`) and offline filter tuning (`--recompute`).

  ![Telemetry Preview](telemetry_preview.png)

---

## System Architecture

```mermaid
flowchart LR
    BMI["BMI160 IMU (I2C)"] --> ESP["ESP32 Dual-Core\n100 Hz Lean Fusion"]
    GPS["NEO-M8N GPS (10 Hz)"] --> ESP
    ESP --> SD["MicroSD (CSV @ 100 Hz)"]
    ESP <-->|"BLE (20 Hz)"| PWA["Offline Handlebar PWA"]
```

---

## Hardware BOM & Wiring Pinout

### Bill of Materials (~25–55 €)

| Subsystem | Component | Notes |
| :--- | :--- | :--- |
| **MCU** | **ESP32-WROOM-32 DevKit V1 (30-pin)** | Dual-core Xtensa LX6 + BLE (`AMS1117-3.3` powers peripherals). Avoid single-core ESP32-C3. |
| **GPS** | **u-blox NEO-M8N** *(or M10)* + ceramic patch antenna | True **10 Hz** multi-constellation (`GPS + Galileo + GLONASS`). Avoid 1 Hz NEO-6M. |
| **IMU** | **Bosch BMI160** (6-axis accel + gyro) | Native 3.3 V, low thermal drift, auto-detected at `0x68` or `0x69`. |
| **Storage** | **Pure 3.3 V SPI microSD breakout** + card ≤ 32 GB (FAT32) | No onboard 5 V LDO or level shifter — avoids 3.3 V brownout corruption. |
| **Power** | **90° USB cable from bike's 5 V USB port** | Direct into ESP32 USB port (`VIN` and `EN` left unconnected). |
| **Decoupling** | **470–1000 µF electrolytic (6.3–10 V)** + **100 nF ceramic** | Across `3V3` and `GND` to absorb BLE + microSD current spikes & alternator noise. |
| **Physical UI** | **1× tactile push button**, **2× LEDs** (Green GPS, Red REC), **2× 330 Ω** | Full glove control without touching the smartphone. |

### ESP32 DevKit V1 (30-Pin) Connections

| Board Silkscreen | Code Constant (`config.h`) | Connected To |
| :--- | :--- | :--- |
| **`3V3`** | — | `3.3 V` rail: `+` leg of 1000 µF cap, 100 nF cap, `VCC/3V3` of SD, BMI160, NEO-M8N |
| **`GND`** | — | Common ground: `-` leg of 1000 µF cap, 100 nF cap, all modules, LEDs, button |
| **`D23`** | `PIN_SD_MOSI` (`GPIO 23`) | MicroSD `MOSI` (VSPI) |
| **`D19`** | `PIN_SD_MISO` (`GPIO 19`) | MicroSD `MISO` (VSPI) |
| **`D18`** | `PIN_SD_SCK` (`GPIO 18`) | MicroSD `SCK` (VSPI) |
| **`D5`** | `PIN_SD_CS` (`GPIO 5`) | MicroSD `CS` (VSPI) |
| **`D21`** | `PIN_I2C_SDA` (`GPIO 21`) | BMI160 `SDA` (I2C @ 400 kHz) |
| **`D22`** | `PIN_I2C_SCL` (`GPIO 22`) | BMI160 `SCL` (I2C @ 400 kHz) |
| **`RX2`** (`D16`) | `PIN_GPS_RX` (`GPIO 16`) | NEO-M8N **`TX`** *(crossed)* |
| **`TX2`** (`D17`) | `PIN_GPS_TX` (`GPIO 17`) | NEO-M8N **`RX`** *(crossed)* |
| **`D4`** | `PIN_BUTTON` (`GPIO 4`) | Push button (`INPUT_PULLUP`; wire diagonal opposite pin to `GND`) |
| **`D25`** | `PIN_LED_GPS` (`GPIO 25`) | `330 Ω` → Green GPS LED (`+`) → `GND` (`-`) |
| **`D26`** | `PIN_LED_REC` (`GPIO 26`) | `330 Ω` → Red REC LED (`+`) → `GND` (`-`) |

![Wiring Scheme](wiring.png)

> **Mounting Note:** Mount the 3D-printed enclosure rigidly on a **fixed** area of the fuel tank (using 3M Dual Lock + viscoelastic 3M VHB damping, never on the handlebars or hinged fuel cap) with the ceramic GPS antenna facing the sky unobstructed by metal. Always press **STOP** before switching off the ignition to close the `.csv` cleanly.

### Physical Button & LED Patterns

| Input / Indicator | Behavior |
| :--- | :--- |
| **Button Short Press (`GPIO 4`)** | Manual toggle **Start / Stop** microSD CSV recording |
| **Button Long Press (`3 s`)** | Calibrate **`0°` upright offset** (blocked if `v > 2 km/h`) + **Reset session peaks** |
| **Green LED — GPS (`GPIO 25`)** | Blinking (`500 ms`) = Searching satellites · Solid ON = **3D Fix locked** |
| **Red LED — REC (`GPIO 26`)** | OFF = Standby · Slow blink (`600 ms`) = **Recording** · Fast blink (`120 ms`) = **SD error** |

---

## Repository Structure

```text
bike-datalogger/
├── platformio.ini                 # PlatformIO config (esp32dev + esp32dev_sim, NimBLE 1.4.2)
├── include/
│   ├── config.h                   # Pinout, BLE UUIDs, filter tuning, IMU orientation, SIMULATE_SENSORS
│   ├── telemetry_packet.h         # Packed 18-byte BLE struct (static_assert) + 1-byte commands
│   ├── imu_manager.h              # BMI160 I2C driver (auto 0x68/0x69), NVS bias safety, LPF
│   ├── gps_manager.h              # NEO-M8N UBX 10 Hz Automotive init + NAV-PVT parser + CET time
│   ├── lean_estimator.h           # 100 Hz 5-step dynamic complementary filter & NVS 0° offset
│   ├── sd_logger.h                # 512-sample Ring Buffer + VSPI block CSV writer
│   └── ble_telemetry.h            # NimBLE GATT server & auto-advertising manager
├── src/
│   ├── imu_manager.cpp
│   ├── gps_manager.cpp
│   ├── lean_estimator.cpp
│   ├── sd_logger.cpp
│   ├── ble_telemetry.cpp
│   └── main.cpp                   # FreeRTOS dual-core task launch, button debounce, LEDs
├── web_app/
│   ├── index.html                 # Landscape dark cockpit UI (100% English)
│   ├── style.css                  # High-contrast styling + <20° / 20-35° / >35° color zones
│   ├── app.js                     # Web Bluetooth, DataView 18B decoder, 5s Peak Hold, Wake Lock, Demo
│   ├── manifest.json              # Fullscreen landscape PWA manifest for Android 16
│   ├── sw.js                      # Cache-First offline Service Worker (zero external CDNs)
│   └── icons/                     # Vector SVG + 192/512/maskable PNG icons
└── tools/
    ├── analyze_log.py             # F1-style post-ride telemetry plotter (KPIs, map, G-G circle) + filter tuner
    └── requirements.txt
```

---

## Quick Start

### 1. Clone, Build & Flash Firmware (PlatformIO Core)

```bash
git clone https://github.com/floatingbit23/bike-datalogger.git
cd bike-datalogger

# Real hardware build (BMI160 + NEO-M8N + microSD)
pio run -t upload
pio device monitor

# Desk-testing build (bare ESP32 — NO sensors required!)
# Streams synthetic curves, speed, and braking over real BLE to your phone
pio run -e esp32dev_sim -t upload
```

> You can also switch between real hardware and simulation by toggling `#define SIMULATE_SENSORS 1` in `include/config.h`, and choose between `IMU_MOUNT_Z_DOWN` or `IMU_MOUNT_Z_UP` depending on how your BMI160 breakout sits inside the enclosure.

### 2. Run & Install the Offline PWA (`web_app/`)

Web Bluetooth requires **HTTPS** (or `localhost` when testing on a PC):

- **Preview locally on PC:**
  ```bash
  python -m http.server 8080 --directory web_app
  ```
  Open `http://localhost:8080` in Chrome and click **Demo Mode** to test the gauge, 5-second peak hold, G-bar, and controls without hardware.
- **Host your own copy on GitHub Pages (if you fork this repo):**
  Open your fork's **Settings → Pages** and publish the `web_app/` folder via GitHub Pages (HTTPS).
- **Install on Android 16 (once at home on Wi-Fi):**
  1. Open the GitHub Pages HTTPS URL in **Chrome for Android**.
  2. Tap the browser menu (`⋮`) → **Add to Home screen / Install app**.
  3. Launch **MotoLogger** from the home screen — `sw.js` caches all assets locally so the app opens full-screen offline anywhere in the mountains.
  4. Tap **Connect MotoLogger** and select `MotoLogger-BLE`.

### 3. Analyze microSD Ride Logs on PC (Python)

```bash
pip install -r tools/requirements.txt

# Plot a real ride recorded on your microSD card (interactive window)
python tools/analyze_log.py /path/to/ride_20261202_0001.csv

# Export the F1-style telemetry dashboard directly to a high-DPI PNG image
python tools/analyze_log.py /path/to/ride_20261202_0001.csv --save ride_summary.png

# Re-simulate the complementary filter offline with different tuning parameters
python tools/analyze_log.py ride_20261202_0001.csv --recompute --alpha 0.985 --lpf 0.45

# Test the analyzer immediately with a synthetic canyon ride
python tools/analyze_log.py --demo
```

---

## BLE GATT Protocol Reference

- **Advertising Name:** `MotoLogger-BLE`
- **Service UUID:** `4fafc201-1fb5-459e-8fcc-c5c9c331914b`
- **Telemetry Characteristic (`NOTIFY` @ 20 Hz):** `beb5483e-36e1-4688-b7f5-ea07361b26a8`
- **Control Characteristic (`WRITE` / `WRITE_NR`):** `cba1d466-344c-4be3-ab3f-189f80dd7518`

### 18-Byte Little-Endian Telemetry Payload

| Byte Offset | C++ Type | Field | Scaling / Meaning |
| :--- | :--- | :--- | :--- |
| `0..3` | `uint32_t` | `timestamp_ms` | ESP32 uptime in ms |
| `4..5` | `int16_t` | `lean_deg_x10` | Current lean × 10 (`-425` = `42.5°` Left, `+425` = `42.5°` Right) |
| `6..7` | `int16_t` | `peak_left_x10` | Session max Left lean × 10 (positive magnitude) |
| `8..9` | `int16_t` | `peak_right_x10` | Session max Right lean × 10 (positive magnitude) |
| `10..11` | `uint16_t` | `speed_kmh_x10` | GPS ground speed × 10 (`km/h`) |
| `12..13` | `int16_t` | `brake_g_x100` | Longitudinal G × 100 (`+` braking, `-` acceleration) |
| `14..15` | `int16_t` | `lat_g_x100` | Horizontal cornering G × 100 (`+` right, `-` left) |
| `16` | `uint8_t` | `sats` | Active GPS satellites |
| `17` | `uint8_t` | `status_flags` | `bit 0`: recording · `bit 1`: 3D GPS fix · `bit 2`: SD OK · `bit 3`: sim mode |

### Control Commands (1 Byte `PWA → ESP32`)

| Byte | Action |
| :--- | :--- |
| `0x01` | Toggle manual microSD CSV recording (`REC / STOP`) |
| `0x02` | Reset session Left/Right peak records (`RESET PEAKS`) |
| `0x03` | Calibrate upright `0°` mounting offset and save to internal memory (`ZERO 0°`, blocked if `v > 2 km/h`) |

---

## MicroSD CSV Log Schema

Files are created automatically under `/logs/ride_YYYYMMDD_0001.csv` (or `/logs/ride_0001.csv` if started before GPS date lock) at **100 Hz**:

```csv
timestamp_ms,cet_time,lat,lon,speed_kmh,sats,ax,ay,az,gx,gy,gz,lean_deg,brake_g,lat_g
```

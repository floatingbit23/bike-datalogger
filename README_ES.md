# Motorcycle Lean & Telemetry Data Logger (ESP32 + BLE PWA)

![PlatformIO](https://img.shields.io/badge/PlatformIO-ESP32-orange?logo=platformio)
![Framework](https://img.shields.io/badge/Framework-Arduino%20%2F%20FreeRTOS-00979D?logo=arduino)
![Bluetooth](https://img.shields.io/badge/BLE-NimBLE%201.4.2-0082FC?logo=bluetooth)
![PWA](https://img.shields.io/badge/PWA-Offline%20Web%20Bluetooth-5A0FC8?logo=pwa)
![Python](https://img.shields.io/badge/Analyzer-Python%203.10%2B-3776AB?logo=python)

> **[🇬🇧 Read this documentation in English](README.md)**

Un **registrador de telemetría para motocicleta** basado en un **ESP32-WROOM-32**. Mide el **ángulo real de inclinación en curvas** (IMU a 100 Hz + GPS a 10 Hz), guarda cada ruta en una tarjeta **microSD** (formato CSV) y envía telemetría en vivo por **BLE (_Bluetooth Low Energy_)** a una **PWA (_Progressive Web App_) offline en el móvil (colocado en el manillar de la moto)** — sin Wi-Fi, sin nube y sin cobertura móvil requerida.

![logo](web_app/icons/icon-192.png)

---

## Características Principales

- **Ángulo de Tumbada Real (100 Hz):** Fusiona el giroscopio del IMU con la velocidad GPS a 10 Hz para evitar el error `~0°` de un acelerómetro en curva.

- **Calibración y Seguridad:** Calibración automática del giroscopio al arrancar (a prueba de vibraciones), ajuste de vertical `ZERO 0°` guardado en memoria interna no volátil (bloqueado si `v > 2 km/h`) y filtrado de baches/túneles.

- **FreeRTOS en Doble Núcleo:** Core 1 ejecuta la fusión sensorial a 100 Hz; Core 0 gestiona GPS, microSD y BLE sin pérdida de muestras.

- **PWA Offline para Manillar (`web_app/`):** Panel oscuro horizontal con arco de color, *Peak Hold* de última curva (5 s), picos de sesión, velocidad, barra G, *Wake Lock* y *Demo Mode*.

- **Control con Guantes:** 1 botón físico (`REC / STOP`, pulsación larga `ZERO 0°` + reset) y 2 LEDs de estado (GPS Fix y REC/SD).

- **Analizador Post-Ruta en Python (`tools/analyze_log.py`):** Genera una hoja de telemetría estilo F1 (cabecera con distancia y duración, inclinación, velocidad, fuerzas G, mapa GPS y diagrama **G-G Friction Circle**), con exportación a PNG (`--save`) y ajuste offline del filtro (`--recompute`).

  ![Telemetry Preview](telemetry_preview.png)

---

## Arquitectura del Sistema

```mermaid
flowchart LR
    BMI["IMU BMI160 (I2C)"] --> ESP["ESP32 Doble Núcleo\nFusión de Tumbada 100 Hz"]
    GPS["GPS NEO-M8N (10 Hz)"] --> ESP
    ESP --> SD["MicroSD (CSV @ 100 Hz)"]
    ESP <-->|"BLE (20 Hz)"| PWA["PWA Offline Manillar"]
```

---

## Lista de Materiales (BOM) y Mapa de Conexiones

### Lista de Materiales (~25–55 €)

| Subsistema | Componente | Notas |
| :--- | :--- | :--- |
| **MCU** | **ESP32-WROOM-32 DevKit V1 (30 pines)** | Doble núcleo Xtensa LX6 + BLE (`AMS1117-3.3` alimenta los periféricos). Descartar ESP32-C3 (1 núcleo). |
| **GPS** | **u-blox NEO-M8N** *(o M10)* + antena cerámica | **10 Hz reales** multiconstelación (`GPS + Galileo + GLONASS`). Descartar NEO-6M (1 Hz). |
| **IMU** | **Bosch BMI160** (6 ejes: acelerómetro + giroscopio) | Nativo 3,3 V, baja deriva térmica, autodetección en `0x68` o `0x69`. |
| **Almacenamiento** | **Lector microSD SPI puro de 3,3 V** + tarjeta ≤ 32 GB (FAT32) | Sin regulador de 5 V ni conversor de nivel — evita corrupción por caídas de tensión a 3,3 V. |
| **Alimentación** | **Cable USB en ángulo de 90° desde el puerto USB 5 V de la moto** | Directo al puerto USB del ESP32 (`VIN` y `EN` sin conectar). |
| **Desacoplo** | **Condensador electrolítico 470–1000 µF (6,3–10 V)** + **100 nF cerámico** | Entre `3V3` y `GND` para absorber picos de BLE + microSD y filtrar ruido del alternador. |
| **Interfaz física** | **1× pulsador táctil**, **2× LEDs** (Verde GPS, Rojo REC), **2× 330 Ω** | Control completo con guantes sin tocar el teléfono. |

### Conexiones en ESP32 DevKit V1 (30 Pines)

| Serigrafía en Placa | Constante en Código (`config.h`) | Conectado a |
| :--- | :--- | :--- |
| **`3V3`** | — | Rail de `3,3 V`: patilla `+` del condensador 1000 µF, 100 nF, `VCC/3V3` de SD, BMI160 y NEO-M8N |
| **`GND`** | — | Masa común: franja `-` del condensador 1000 µF, 100 nF, todos los módulos, LEDs y pulsador |
| **`D23`** | `PIN_SD_MOSI` (`GPIO 23`) | MicroSD `MOSI` (VSPI) |
| **`D19`** | `PIN_SD_MISO` (`GPIO 19`) | MicroSD `MISO` (VSPI) |
| **`D18`** | `PIN_SD_SCK` (`GPIO 18`) | MicroSD `SCK` (VSPI) |
| **`D5`** | `PIN_SD_CS` (`GPIO 5`) | MicroSD `CS` (VSPI) |
| **`D21`** | `PIN_I2C_SDA` (`GPIO 21`) | BMI160 `SDA` (I2C @ 400 kHz) |
| **`D22`** | `PIN_I2C_SCL` (`GPIO 22`) | BMI160 `SCL` (I2C @ 400 kHz) |
| **`RX2`** (`D16`) | `PIN_GPS_RX` (`GPIO 16`) | NEO-M8N **`TX`** *(cruzado)* |
| **`TX2`** (`D17`) | `PIN_GPS_TX` (`GPIO 17`) | NEO-M8N **`RX`** *(cruzado)* |
| **`D4`** | `PIN_BUTTON` (`GPIO 4`) | Pulsador (`INPUT_PULLUP`; soldar la patilla opuesta en diagonal a `GND`) |
| **`D25`** | `PIN_LED_GPS` (`GPIO 25`) | `330 Ω` → LED Verde GPS (`+`) → `GND` (`-`) |
| **`D26`** | `PIN_LED_REC` (`GPIO 26`) | `330 Ω` → LED Rojo REC (`+`) → `GND` (`-`) |

![Wiring Scheme](wiring.png)

> **Nota de montaje:** Fija la carcasa impresa en 3D de forma rígida sobre una zona **fija** del depósito (usando 3M Dual Lock + amortiguación viscoelástica 3M VHB; nunca en el manillar ni en la tapa abatible de gasolina) con la antena cerámica del GPS mirando libremente al cielo sin metal encima. Pulsa siempre **STOP** antes de quitar el contacto para cerrar el `.csv` sin corromperlo.

### Comportamiento del Botón Físico y los LEDs

| Entrada / Indicador | Comportamiento |
| :--- | :--- |
| **Pulsación corta (`GPIO 4`)** | Alternar manualmente **Iniciar / Detener** grabación CSV en microSD |
| **Pulsación larga (`3 s`)** | Calibrar **cero vertical `0°`** (bloqueado si `v > 2 km/h`) + **Reiniciar picos de sesión** |
| **LED Verde — GPS (`GPIO 25`)** | Parpadeo (`500 ms`) = Buscando satélites · Fijo encendido = **3D Fix conseguido** |
| **LED Rojo — REC (`GPIO 26`)** | Apagado = En espera · Parpadeo lento (`600 ms`) = **Grabando** · Parpadeo rápido (`120 ms`) = **Error de SD** |

---

## Estructura del Repositorio

```text
bike-datalogger/
├── platformio.ini                 # Config PlatformIO (esp32dev + esp32dev_sim, NimBLE 1.4.2)
├── include/
│   ├── config.h                   # Pinout, UUIDs BLE, constantes de filtro, orientación IMU, SIMULATE_SENSORS
│   ├── telemetry_packet.h         # Struct packed BLE de 18 bytes (static_assert) + comandos de 1 byte
│   ├── imu_manager.h              # Driver I2C BMI160 (auto 0x68/0x69), seguridad NVS del bias, LPF
│   ├── gps_manager.h              # Inicialización NEO-M8N UBX 10 Hz Automotive + parser NAV-PVT + hora CET
│   ├── lean_estimator.h           # Filtro complementario dinámico 100 Hz en 5 pasos y offset 0° en NVS
│   ├── sd_logger.h                # Ring Buffer de 512 muestras + escritor CSV por bloques sobre VSPI
│   └── ble_telemetry.h            # Servidor GATT NimBLE y gestor de auto-advertising
├── src/
│   ├── imu_manager.cpp
│   ├── gps_manager.cpp
│   ├── lean_estimator.cpp
│   ├── sd_logger.cpp
│   ├── ble_telemetry.cpp
│   └── main.cpp                   # Lanzamiento de tareas FreeRTOS en doble núcleo, antirrebote botón y LEDs
├── web_app/
│   ├── index.html                 # Interfaz oscura horizontal (100 % en inglés)
│   ├── style.css                  # Alto contraste + umbrales de color <20° / 20-35° / >35°
│   ├── app.js                     # Web Bluetooth, decodificador DataView 18 B, Peak Hold 5 s, Wake Lock, Demo
│   ├── manifest.json              # Manifiesto PWA horizontal a pantalla completa para Android 16
│   ├── sw.js                      # Service Worker Cache-First offline (cero CDNs externas)
│   └── icons/                     # Icono vectorial SVG + PNGs 192/512/maskable
└── tools/
    ├── analyze_log.py             # Graficador post-ruta estilo F1 (KPIs, mapa GPS, círculo G-G) + afinador offline
    └── requirements.txt
```

---

## Inicio Rápido

### 1. Clonar, Compilar y Flashear el Firmware (PlatformIO Core)

```bash
git clone https://github.com/floatingbit23/bike-datalogger.git
cd bike-datalogger

# Compilación para hardware real (BMI160 + NEO-M8N + microSD)
pio run -t upload
pio device monitor

# Compilación de prueba en escritorio (ESP32 suelto — ¡SIN sensores soldados!)
# Emite curvas, velocidad y frenadas sintéticas por BLE real hacia tu móvil
pio run -e esp32dev_sim -t upload
```

> También puedes alternar entre hardware real y simulación cambiando `#define SIMULATE_SENSORS 1` en `include/config.h`, y elegir entre `IMU_MOUNT_Z_DOWN` o `IMU_MOUNT_Z_UP` según cómo quede orientado tu módulo BMI160 dentro de la carcasa.

### 2. Probar e Instalar la PWA Offline (`web_app/`)

Web Bluetooth exige **HTTPS** (o `localhost` al probar en PC):

- **Vista previa local en PC:**
  ```bash
  python -m http.server 8080 --directory web_app
  ```
  Abre `http://localhost:8080` en Chrome y pulsa **Demo Mode** para probar el indicador, el *Peak Hold* de 5 segundos, la barra G y los botones sin necesidad de hardware.
- **Alojar tu propia copia en GitHub Pages (si haces *fork* del repositorio):**
  Abre **Settings → Pages** en tu *fork* y publica la carpeta `web_app/` por HTTPS.
- **Instalar en Android 16 (una sola vez en casa con Wi-Fi):**
  1. Abre la URL HTTPS de GitHub Pages en **Chrome para Android**.
  2. Pulsa el menú (`⋮`) → **Añadir a pantalla de inicio / Instalar aplicación**.
  3. Abre **MotoLogger** desde el icono de inicio: `sw.js` cachea todos los archivos localmente para que funcione a pantalla completa y sin cobertura en carretera.
  4. Pulsa **Connect MotoLogger** y selecciona `MotoLogger-BLE`.

### 3. Analizar los Logs de la microSD en PC (Python)

```bash
pip install -r tools/requirements.txt

# Graficar una ruta real grabada en tu tarjeta microSD (ventana interactiva)
python tools/analyze_log.py /ruta/a/ride_20261202_0001.csv

# Exportar la hoja de telemetría estilo F1 directamente a una imagen PNG en alta resolución
python tools/analyze_log.py /ruta/a/ride_20261202_0001.csv --save resumen_ruta.png

# Re-simular el filtro complementario offline variando los parámetros de ajuste
python tools/analyze_log.py ride_20261202_0001.csv --recompute --alpha 0.985 --lpf 0.45

# Probar el analizador al instante con una ruta sintética de curvas
python tools/analyze_log.py --demo
```

---

## Referencia del Protocolo BLE GATT

- **Nombre de anuncio (*Advertising*):** `MotoLogger-BLE`
- **Service UUID:** `4fafc201-1fb5-459e-8fcc-c5c9c331914b`
- **Característica de Telemetría (`NOTIFY` @ 20 Hz):** `beb5483e-36e1-4688-b7f5-ea07361b26a8`
- **Característica de Control (`WRITE` / `WRITE_NR`):** `cba1d466-344c-4be3-ab3f-189f80dd7518`

### Paquete Binario de Telemetría de 18 Bytes (*Little-Endian*)

| Offset de Byte | Tipo C++ | Campo | Escalado / Significado |
| :--- | :--- | :--- | :--- |
| `0..3` | `uint32_t` | `timestamp_ms` | Tiempo encendido del ESP32 en ms |
| `4..5` | `int16_t` | `lean_deg_x10` | Tumbada actual × 10 (`-425` = `42,5°` Izq., `+425` = `42,5°` Der.) |
| `6..7` | `int16_t` | `peak_left_x10` | Máximo de sesión a Izquierda × 10 (magnitud positiva) |
| `8..9` | `int16_t` | `peak_right_x10` | Máximo de sesión a Derecha × 10 (magnitud positiva) |
| `10..11` | `uint16_t` | `speed_kmh_x10` | Velocidad GPS × 10 (`km/h`) |
| `12..13` | `int16_t` | `brake_g_x100` | Fuerza G longitudinal × 100 (`+` frenada, `-` aceleración) |
| `14..15` | `int16_t` | `lat_g_x100` | Fuerza G lateral en curva × 100 (`+` derecha, `-` izquierda) |
| `16` | `uint8_t` | `sats` | Número de satélites GPS activos |
| `17` | `uint8_t` | `status_flags` | `bit 0`: grabando · `bit 1`: 3D GPS fix · `bit 2`: SD OK · `bit 3`: modo simulación |

### Comandos de Control (1 Byte `PWA → ESP32`)

| Byte | Acción |
| :--- | :--- |
| `0x01` | Iniciar / detener grabación CSV manual en microSD (`REC / STOP`) |
| `0x02` | Reiniciar récords de picos Izquierda/Derecha de la sesión (`RESET PEAKS`) |
| `0x03` | Calibrar el cero vertical `0°` y guardarlo en memoria interna (`ZERO 0°`, bloqueado si `v > 2 km/h`) |

---

## Formato de Archivos CSV en la MicroSD

Los archivos se generan automáticamente en `/logs/ride_YYYYMMDD_0001.csv` (o `/logs/ride_0001.csv` si se inicia antes de fijar la fecha GPS) a **100 Hz**:

```csv
timestamp_ms,cet_time,lat,lon,speed_kmh,sats,ax,ay,az,gx,gy,gz,lean_deg,brake_g,lat_g
```

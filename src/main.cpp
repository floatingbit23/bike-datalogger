/**
 * @file main.cpp
 * @brief Top-level FreeRTOS Dual-Core orchestration, physical button handler, and LED indicators.
 *
 * DUAL-CORE ARCHITECTURE (ESP32-WROOM-32 Xtensa LX6 @ 240 MHz):
 *   CORE 1 (APP_CPU — Deterministic Real-Time):
 *     - `TaskIMU` (Priority 5, exact 100 Hz via `vTaskDelayUntil`):
 *       Reads BMI160 -> LPF -> 5-step LeanEstimator -> pushes to RAM Ring Buffer -> updates 18B BLE packet.
 *     - `loop()` (Priority 1, 50 Hz lightweight polling):
 *       Handles debounced glove button (GPIO 4) and non-blocking LED patterns (GPIO 25 & 26).
 *
 *   CORE 0 (PRO_CPU — Communications & Slow Flash I/O):
 *     - `TaskGPS`          (Priority 3): Parses 10 Hz UBX-NAV-PVT binary packets from UART2.
 *     - `TaskBLETelemetry` (Priority 3): Pushes 18-byte binary packets via NimBLE NOTIFY @ 20 Hz.
 *     - `TaskSDLogger`     (Priority 2): Owns all VSPI microSD open/write/flush/close operations.
 *
 * RECORDING POLICY & LED PATTERNS:
 *   - 100% Manual Recording (short press on GPIO 4 or `REC / STOP` in PWA).
 *   - Long press (3 seconds) on GPIO 4: Calibrate 0 deg vertical (blocked if v > 2 km/h) + Reset Peaks.
 *   - LED GPS (GPIO 25): Blinking = searching satellites | Solid ON = 3D Fix.
 *   - LED REC (GPIO 26): OFF = standby | Slow blink = recording | Fast blink = SD error.
 */
#include <Arduino.h>
#include <math.h>

#include "config.h"
#include "telemetry_packet.h"
#include "imu_manager.h"
#include "gps_manager.h"
#include "lean_estimator.h"
#include "sd_logger.h"
#include "ble_telemetry.h"

// =============================================================================
// GLOBAL SUBSYSTEM INSTANCES & INTER-TASK SHARED STATE
// =============================================================================
// C++ BEGINNER NOTE — `static` AT FILE SCOPE:
// Marking global variables `static` limits their visibility to `main.cpp` only,
// keeping the architecture clean and preventing unintended cross-file globals.
static ImuManager    g_imu;
static GpsManager    g_gps;
static LeanEstimator g_lean;
static SdLogger      g_sd;
static BleTelemetry  g_ble;

// Latest 18-byte BLE telemetry packet shared between Core 1 (writer) and Core 0 (reader)
static TelemetryPacket g_latestPacket{};
static portMUX_TYPE    g_packetMux = portMUX_INITIALIZER_UNLOCKED;

// Thread-safe command request flags.
// WHY FLAGS INSTEAD OF CALLING FUNCTIONS DIRECTLY FROM BLE CALLBACKS?
// Because NimBLE callbacks run inside the Bluetooth radio task with a small stack.
// By simply flipping a `volatile bool` flag here, each subsystem executes the real
// work safely inside its own dedicated FreeRTOS task on the right CPU core!
static volatile bool g_reqToggleRec     = false;  // Consumed by TaskSDLogger (Core 0)
static volatile bool g_reqResetPeaks    = false;  // Consumed by TaskIMU      (Core 1)
static volatile bool g_reqCalibrateZero = false;  // Consumed by TaskIMU      (Core 1)

// =============================================================================
// HELPER: FLOAT -> FIXED-POINT SCALING WITH SAFE CLAMPING
// =============================================================================
static int16_t scaleToInt16(float value, float scale) {
    const float scaled = roundf(value * scale);
    if (scaled >  32767.0f) return  32767;
    if (scaled < -32768.0f) return -32768;
    return static_cast<int16_t>(scaled);
}

static uint16_t scaleToUint16(float value, float scale) {
    if (value <= 0.0f) return 0;
    const float scaled = roundf(value * scale);
    if (scaled > 65535.0f) return 65535;
    return static_cast<uint16_t>(scaled);
}

// =============================================================================
// BLE COMMAND CALLBACK (CALLED BY NIMBLE WHEN PWA WRITES 0x01 / 0x02 / 0x03)
// =============================================================================
static void onBleCommand(BleCommand cmd) {
    switch (cmd) {
        case BleCommand::TOGGLE_RECORDING:
            g_reqToggleRec = true;
            break;
        case BleCommand::RESET_PEAKS:
            g_reqResetPeaks = true;
            break;
        case BleCommand::CALIBRATE_ZERO:
            g_reqCalibrateZero = true;
            break;
    }
}

// =============================================================================
// CORE 1 — TASK IMU (PRIORITY 5, EXACT 100 Hz VIA `vTaskDelayUntil`)
// =============================================================================
static void taskImu(void* pvParameters) {
    (void)pvParameters;

    // `vTaskDelayUntil` wakes this task on an exact 10 ms metronome regardless of how
    // many microseconds the math took — eliminating cumulative timing drift!
    TickType_t lastWakeTime = xTaskGetTickCount();
    const TickType_t periodTicks = pdMS_TO_TICKS(IMU_PERIOD_MS);

    uint32_t prevMicros = micros();
    ImuData   imu{};
    GpsData   gps{};
    LeanState lean{};

    for (;;) {
        // Measure actual elapsed time in seconds (normally 0.01000 s)
        const uint32_t nowMicros = micros();
        const float dtSeconds = static_cast<float>(nowMicros - prevMicros) * 1e-6f;
        prevMicros = nowMicros;

        // 1. Read 6-axis BMI160 (bias-corrected & LPF-filtered) and latest GPS snapshot
        const bool imuOk = g_imu.readFiltered(imu);
        g_gps.getSnapshot(gps);

        // 2. Service any pending peak-reset or 0-degree calibration requests safely here
        if (g_reqResetPeaks) {
            g_reqResetPeaks = false;
            g_lean.resetPeaks();
        }
        if (g_reqCalibrateZero) {
            g_reqCalibrateZero = false;
            if (imuOk) {
                g_lean.calibrateZeroMounting(imu, gps);
            }
        }

        // 3. Run 5-step Dynamic Complementary Filter @ 100 Hz
        if (imuOk) {
            g_lean.update(imu, gps, dtSeconds, lean);
        }

        const uint32_t nowMs = millis();

        // 4. If recording is active, drop full sample into the RAM Ring Buffer (< 2 us!)
        if (g_sd.isRecording()) {
            LogSample row{};
            row.timestamp_ms = nowMs;
            row.cet_hour     = gps.cet_hour;
            row.cet_min      = gps.cet_min;
            row.cet_sec      = gps.cet_sec;
            row.cet_centisec = gps.cet_centisec;
            row.time_valid   = gps.time_valid;
            row.lat          = gps.lat;
            row.lon          = gps.lon;
            row.speed_kmh    = gps.speed_kmh;
            row.sats         = gps.sats;
            row.ax           = imu.ax;
            row.ay           = imu.ay;
            row.az           = imu.az;
            row.gx           = imu.gx;
            row.gy           = imu.gy;
            row.gz           = imu.gz;
            row.lean_deg     = lean.lean_deg;
            row.brake_g      = lean.brake_g;
            row.lat_g        = lean.lat_g;
            g_sd.pushSample(row);
        }

        // 5. Pack the 18-byte binary BLE TelemetryPacket atomically for Core 0
        uint8_t flags = 0;
        if (g_sd.isRecording()) flags |= STATUS_FLAG_RECORDING;
        if (gps.has_3d_fix)     flags |= STATUS_FLAG_GPS_FIX;
        if (g_sd.isSdOk())      flags |= STATUS_FLAG_SD_OK;
#if SIMULATE_SENSORS
        flags |= STATUS_FLAG_SIM_MODE;
#endif

        TelemetryPacket pkt{};
        pkt.timestamp_ms   = nowMs;
        pkt.lean_deg_x10   = scaleToInt16(lean.lean_deg, 10.0f);
        pkt.peak_left_x10  = scaleToInt16(lean.peak_left_deg, 10.0f);
        pkt.peak_right_x10 = scaleToInt16(lean.peak_right_deg, 10.0f);
        pkt.speed_kmh_x10  = scaleToUint16(gps.speed_kmh, 10.0f);
        pkt.brake_g_x100   = scaleToInt16(lean.brake_g, 100.0f);
        pkt.lat_g_x100     = scaleToInt16(lean.lat_g, 100.0f);
        pkt.sats           = gps.sats;
        pkt.status_flags   = flags;

        portENTER_CRITICAL(&g_packetMux);
        g_latestPacket = pkt;
        portEXIT_CRITICAL(&g_packetMux);

        // Sleep until the exact next 10 ms boundary
        vTaskDelayUntil(&lastWakeTime, periodTicks);
    }
}

// =============================================================================
// CORE 0 — TASK GPS (PRIORITY 3, UART2 BINARY UBX PARSER)
// =============================================================================
static void taskGps(void* pvParameters) {
    (void)pvParameters;

    for (;;) {
        g_gps.poll();
        // Yield 5 ms between UART buffer drains (~200 polls/sec easily handles 10 Hz UBX)
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

// =============================================================================
// CORE 0 — TASK SD LOGGER (PRIORITY 2, BLOCK CSV WRITER)
// =============================================================================
static void taskSdLogger(void* pvParameters) {
    (void)pvParameters;
    GpsData gps{};

    for (;;) {
        // Handle manual REC / STOP toggle requests safely on Core 0
        if (g_reqToggleRec) {
            g_reqToggleRec = false;
            if (g_sd.isRecording()) {
                g_sd.stopRecording();
            } else {
                g_gps.getSnapshot(gps);
                g_sd.startRecording(gps);
            }
        }

        // Flush accumulated Ring Buffer rows to microSD every 500 ms
        g_sd.processFlush();

        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

// =============================================================================
// CORE 0 — TASK BLE TELEMETRY (PRIORITY 3, 20 Hz NOTIFY STREAM)
// =============================================================================
static void taskBleTelemetry(void* pvParameters) {
    (void)pvParameters;

    TickType_t lastWakeTime = xTaskGetTickCount();
    const TickType_t periodTicks = pdMS_TO_TICKS(BLE_PERIOD_MS);  // 50 ms = 20 Hz
    TelemetryPacket pkt{};

    for (;;) {
        if (g_ble.isSubscribed()) {
            portENTER_CRITICAL(&g_packetMux);
            pkt = g_latestPacket;
            portEXIT_CRITICAL(&g_packetMux);

            g_ble.sendTelemetry(pkt);
        }

        vTaskDelayUntil(&lastWakeTime, periodTicks);
    }
}

// =============================================================================
// PHYSICAL BUTTON HANDLER (SHORT PRESS = REC/STOP | 3s HOLD = ZERO 0° + RESET)
// =============================================================================
static void updatePhysicalButton() {
    // Remember button state across calls using `static` local variables
    static bool     lastRawState    = HIGH;  // Pull-up: HIGH = released, LOW = pressed
    static bool     debouncedState  = HIGH;
    static uint32_t lastBounceMs    = 0;
    static uint32_t pressStartMs    = 0;
    static bool     longPressFired  = false;

    const bool raw = digitalRead(PIN_BUTTON);
    const uint32_t now = millis();

    if (raw != lastRawState) {
        lastBounceMs = now;
        lastRawState = raw;
    }

    if ((now - lastBounceMs) >= BUTTON_DEBOUNCE_MS) {
        if (raw != debouncedState) {
            debouncedState = raw;

            if (debouncedState == LOW) {
                // Button just pressed down
                pressStartMs   = now;
                longPressFired = false;
            } else {
                // Button just released: if it wasn't a 3-second hold, treat as short press!
                if (!longPressFired) {
                    Serial.println("[BTN] Short press -> toggling manual SD recording.");
                    g_reqToggleRec = true;
                }
            }
        }

        // While held down, check if we crossed the 3-second long-press threshold
        if (debouncedState == LOW && !longPressFired &&
            (now - pressStartMs) >= BUTTON_LONG_PRESS_MS) {
            longPressFired = true;
            Serial.println("[BTN] Long press (3 s) -> Calibrate 0 deg + Reset Peaks.");
            g_reqCalibrateZero = true;
            g_reqResetPeaks    = true;
        }
    }
}

// =============================================================================
// PHYSICAL LED STATUS INDICATORS (NON-BLOCKING `millis()` STATE MACHINE)
// =============================================================================
static void updateStatusLeds() {
    static uint32_t lastGpsBlinkMs = 0;
    static bool     gpsLedState    = false;
    static uint32_t lastRecBlinkMs = 0;
    static bool     recLedState    = false;

    const uint32_t now = millis();
    GpsData gps{};
    g_gps.getSnapshot(gps);

    // --- LED GPS (GPIO 25): Solid ON = 3D Fix | Blinking = Searching satellites ---
    if (gps.has_3d_fix) {
        digitalWrite(PIN_LED_GPS, HIGH);
    } else {
        if ((now - lastGpsBlinkMs) >= LED_GPS_SEARCH_MS) {
            lastGpsBlinkMs = now;
            gpsLedState = !gpsLedState;
            digitalWrite(PIN_LED_GPS, gpsLedState ? HIGH : LOW);
        }
    }

    // --- LED REC (GPIO 26): OFF = standby | Slow blink = recording | Fast blink = SD error ---
    if (!g_sd.isSdOk()) {
        if ((now - lastRecBlinkMs) >= LED_REC_ERROR_MS) {
            lastRecBlinkMs = now;
            recLedState = !recLedState;
            digitalWrite(PIN_LED_REC, recLedState ? HIGH : LOW);
        }
    } else if (g_sd.isRecording()) {
        if ((now - lastRecBlinkMs) >= LED_REC_ACTIVE_MS) {
            lastRecBlinkMs = now;
            recLedState = !recLedState;
            digitalWrite(PIN_LED_REC, recLedState ? HIGH : LOW);
        }
    } else {
        recLedState = false;
        digitalWrite(PIN_LED_REC, LOW);
    }
}

// =============================================================================
// ARDUINO `setup()` — HARDWARE BOOT SEQUENCE & FREERTOS TASK LAUNCH
// =============================================================================
void setup() {
    Serial.begin(115200);
    delay(200);

    Serial.println("\n========================================================");
    Serial.println("  Motorcycle Lean & Telemetry Data Logger (ESP32 BLE)");
#if SIMULATE_SENSORS
    Serial.println("  *** MODE: SIMULATE_SENSORS=1 (DESK BLE TEST MODE) ***");
#else
    Serial.println("  *** MODE: REAL HARDWARE (BMI160 + NEO-M8N + SD) ***");
#endif
    Serial.println("========================================================");

    // 1. Configure physical button and status LEDs
    pinMode(PIN_BUTTON, INPUT_PULLUP);
    pinMode(PIN_LED_GPS, OUTPUT);
    pinMode(PIN_LED_REC, OUTPUT);
    // Brief LED power-on self-test flash (both ON during boot/calibration)
    digitalWrite(PIN_LED_GPS, HIGH);
    digitalWrite(PIN_LED_REC, HIGH);

    // 2. Initialize BMI160 IMU and perform vibration-safe gyro bias calibration (~2.5 s)
    if (g_imu.begin()) {
        g_imu.calibrateGyroBiasOnStartup();
    }

    // 3. Load 0-degree mounting offset from NVS (`Preferences`)
    g_lean.begin();

    // 4. Configure u-blox NEO-M8N to 115200 baud, 10 Hz, Automotive, UBX-NAV-PVT
    g_gps.begin();

    // 5. Mount FAT32 microSD on VSPI (recording stays OFF until manual REC trigger)
    g_sd.begin();

    // 6. Start NimBLE GATT Server ("MotoLogger-BLE")
    g_ble.begin(onBleCommand);

    // End boot self-test flash
    digitalWrite(PIN_LED_GPS, LOW);
    digitalWrite(PIN_LED_REC, LOW);

    // 7. Launch FreeRTOS Tasks pinned to their optimal CPU cores!
    // Core 1 (APP_CPU): Deterministic 100 Hz IMU + Lean Estimator
    xTaskCreatePinnedToCore(
        taskImu, "TaskIMU", STACK_TASK_IMU, nullptr, PRIO_TASK_IMU, nullptr, 1);

    // Core 0 (PRO_CPU): GPS UART2, microSD FAT32 Writer, and NimBLE 20 Hz Notify
    xTaskCreatePinnedToCore(
        taskGps, "TaskGPS", STACK_TASK_GPS, nullptr, PRIO_TASK_GPS, nullptr, 0);

    xTaskCreatePinnedToCore(
        taskSdLogger, "TaskSDLogger", STACK_TASK_SD, nullptr, PRIO_TASK_SD, nullptr, 0);

    xTaskCreatePinnedToCore(
        taskBleTelemetry, "TaskBLE", STACK_TASK_BLE, nullptr, PRIO_TASK_BLE, nullptr, 0);

    Serial.println("[SYS] All FreeRTOS tasks running. Waiting for BLE or button input.");
}

// =============================================================================
// ARDUINO `loop()` — LIGHTWEIGHT BUTTON & LED HOUSEKEEPING
// =============================================================================
void loop() {
    updatePhysicalButton();
    updateStatusLeds();

    // Sleep 20 ms (~50 Hz UI polling) so Core 1 stays 99% free for TaskIMU
    vTaskDelay(pdMS_TO_TICKS(20));
}

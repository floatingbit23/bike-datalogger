/**
 * @file config.h
 * @brief Central hardware pinout, BLE UUIDs, physics constants, and firmware settings.
 *
 * C++ BEGINNER NOTE:
 * `#pragma once` is an "include guard". It tells the C++ compiler:
 * "Even if multiple .cpp files write `#include "config.h"`, only read this file once."
 * Without it, the compiler would complain about duplicate definitions.
 */
#pragma once

#include <stdint.h>  // Gives us fixed-size integer types like uint8_t, int16_t, uint32_t

// =============================================================================
// 1. DESK SIMULATION MODE (TEST BLE WITHOUT SOLDERING SENSORS)
// =============================================================================
// Set SIMULATE_SENSORS to 1 to generate realistic synthetic motorcycle curves,
// speed, braking G-forces, and GPS coordinates right inside the ESP32.
// You can either change the `0` below to `1`, OR build the `esp32dev_sim`
// environment in PlatformIO (`pio run -e esp32dev_sim -t upload`).
//
// C++ BEGINNER NOTE:
// `#ifndef` means "if NOT already defined (e.g., via platformio.ini build_flags)".
#ifndef SIMULATE_SENSORS
#define SIMULATE_SENSORS 0
#endif

// =============================================================================
// 2. HARDWARE PINOUT (ESP32-WROOM-32 DevKit V1 — 30-Pin Board)
// =============================================================================
// C++ BEGINNER NOTE:
// `constexpr` declares a true compile-time constant. Unlike `#define`, it has
// a real data type (here `uint8_t`, an unsigned 8-bit integer from 0 to 255)
// and consumes zero RAM because the compiler substitutes the literal number.

// --- MicroSD Reader (VSPI hardware bus, pure 3.3V module) ---
constexpr uint8_t PIN_SD_MOSI = 23;  // Board silkscreen: D23 / G23 -> SD MOSI
constexpr uint8_t PIN_SD_MISO = 19;  // Board silkscreen: D19 / G19 -> SD MISO
constexpr uint8_t PIN_SD_SCK  = 18;  // Board silkscreen: D18 / G18 -> SD SCK
constexpr uint8_t PIN_SD_CS   = 5;   // Board silkscreen: D5  / G5  -> SD CS (Chip Select)
constexpr uint32_t SD_SPI_FREQ_HZ = 20000000;  // 20 MHz SPI clock (reliable on short wires)

// --- IMU BMI160 (I2C bus, native 3.3V) ---
constexpr uint8_t  PIN_I2C_SDA = 21;       // Board silkscreen: D21 / G21 -> BMI160 SDA
constexpr uint8_t  PIN_I2C_SCL = 22;       // Board silkscreen: D22 / G22 -> BMI160 SCL
constexpr uint32_t I2C_FREQ_HZ = 400000;   // 400 kHz Fast Mode I2C (< 0.5 ms per 12-byte read)

// The BMI160 breakout responds at 0x68 (SAO tied to GND) or 0x69 (SAO tied to 3.3V).
// Our driver automatically probes both addresses at boot so either board works!
constexpr uint8_t BMI160_ADDR_PRIMARY   = 0x68;
constexpr uint8_t BMI160_ADDR_SECONDARY = 0x69;

// --- GPS u-blox NEO-M8N (UART2 hardware serial, crossed TX/RX) ---
constexpr uint8_t  PIN_GPS_RX = 16;          // Board silkscreen: RX2 / D16 -> GPS TX
constexpr uint8_t  PIN_GPS_TX = 17;          // Board silkscreen: TX2 / D17 -> GPS RX
constexpr uint32_t GPS_BAUD_DEFAULT = 9600;   // Factory default baud rate of u-blox NEO-M8N
constexpr uint32_t GPS_BAUD_TARGET  = 115200; // Target baud rate for 10 Hz UBX binary packets

// --- Physical Glove-Friendly User Interface ---
// Button is wired between GPIO 4 and GND using the ESP32's internal pull-up resistor:
//   - Released (open)    -> reads HIGH (1)
//   - Pressed  (to GND)  -> reads LOW  (0)
constexpr uint8_t PIN_BUTTON  = 4;   // Board silkscreen: D4  / G4  -> Push button (diagonal legs)
constexpr uint8_t PIN_LED_GPS = 25;  // Board silkscreen: D25 / G25 -> 330 ohm -> Green LED -> GND
constexpr uint8_t PIN_LED_REC = 26;  // Board silkscreen: D26 / G26 -> 330 ohm -> Red LED   -> GND

// =============================================================================
// 3. IMU MOUNTING ORIENTATION PRESET
// =============================================================================
// Vehicle reference frame (SAE / Aerospace NED body convention):
//   +X : Forward  (acceleration > 0, braking < 0)
//   +Y : Right
//   +Z : Down     (stationary upright gravity = +1.0 g)
//   +gx (Roll)  : Positive when leaning RIGHT
//   +gy (Pitch) : Positive when pitching nose UP
//   +gz (Yaw)   : Positive when turning RIGHT
//
// Choose how your BMI160 breakout PCB is physically mounted inside the 3D-printed case:
//   0 = IMU_MOUNT_Z_DOWN : Printed arrows match +X forward, +Y right, +Z pointing DOWN
//                          (chip mounted upside-down; driver corrects MEMS proper-accel sign).
//   1 = IMU_MOUNT_Z_UP   : Breakout sits flat face-UP (+X forward, +Y left, +Z pointing UP
//                          toward the sky — common when gluing the PCB flat on the case floor).
#define IMU_MOUNT_Z_DOWN 0
#define IMU_MOUNT_Z_UP   1

#ifndef IMU_MOUNT_ORIENTATION
#define IMU_MOUNT_ORIENTATION IMU_MOUNT_Z_DOWN
#endif

// =============================================================================
// 4. BLUETOOTH LOW ENERGY (BLE) GATT PROFILE
// =============================================================================
// These UUIDs MUST match the constants inside `web_app/app.js` character for character!
// `constexpr const char*` means a constant pointer to a constant text string in Flash.
constexpr const char* BLE_DEVICE_NAME         = "MotoLogger-BLE";
constexpr const char* BLE_SERVICE_UUID        = "4fafc201-1fb5-459e-8fcc-c5c9c331914b";
constexpr const char* BLE_CHAR_TELEMETRY_UUID = "beb5483e-36e1-4688-b7f5-ea07361b26a8";
constexpr const char* BLE_CHAR_CONTROL_UUID   = "cba1d466-344c-4be3-ab3f-189f80dd7518";

// =============================================================================
// 5. FREERTOS TASK FREQUENCIES, CORES, AND STACK SIZES
// =============================================================================
// Core 1 (APP_CPU) is dedicated exclusively to deterministic 100 Hz IMU sampling
// so microSD flash erase pauses (20-150 ms) on Core 0 never drop gyroscope samples.
constexpr uint32_t IMU_SAMPLE_HZ       = 100;  // 100 Hz = exact 10 ms period
constexpr uint32_t IMU_PERIOD_MS       = 1000 / IMU_SAMPLE_HZ;
constexpr float    IMU_DT_NOMINAL_S    = 1.0f / static_cast<float>(IMU_SAMPLE_HZ);

constexpr uint32_t BLE_NOTIFY_HZ       = 20;   // 20 Hz = 50 ms between BLE packets
constexpr uint32_t BLE_PERIOD_MS       = 1000 / BLE_NOTIFY_HZ;

constexpr uint32_t SD_FLUSH_PERIOD_MS  = 500;  // Drain RAM Ring Buffer to microSD every 0.5 s

// Stack sizes in bytes for each FreeRTOS task (ESP32 Arduino uses bytes in xTaskCreatePinnedToCore)
constexpr uint32_t STACK_TASK_IMU      = 4096;
constexpr uint32_t STACK_TASK_GPS      = 4096;
constexpr uint32_t STACK_TASK_SD       = 8192; // SD + FAT32 + sprintf formatting needs extra stack
constexpr uint32_t STACK_TASK_BLE      = 4096;

// FreeRTOS priorities (higher number = higher priority; Arduino loop() runs at priority 1)
constexpr uint8_t PRIO_TASK_IMU        = 5;    // Highest: deterministic 100 Hz math on Core 1
constexpr uint8_t PRIO_TASK_GPS        = 3;    // UART2 binary parser on Core 0
constexpr uint8_t PRIO_TASK_BLE        = 3;    // 20 Hz NimBLE notify on Core 0
constexpr uint8_t PRIO_TASK_SD         = 2;    // Bulk FAT32 writer on Core 0

// Ring Buffer capacity: 512 samples @ 100 Hz = 5.12 seconds of buffering in RAM.
// Must be a power of 2 (e.g., 512) so circular wrap-around uses fast bitmasking `(idx + 1) & 511`.
constexpr uint16_t LOG_RING_BUFFER_SIZE = 512;

// =============================================================================
// 6. PHYSICS, FILTERING, AND SAFETY CALIBRATION CONSTANTS
// =============================================================================
constexpr float GRAVITY_MSS = 9.80665f;  // Standard gravitational acceleration (m/s^2)
constexpr float DEG_TO_RAD_F = 0.01745329252f;
constexpr float RAD_TO_DEG_F = 57.2957795131f;

// Software Exponential Low-Pass Filter (LPF) applied at 100 Hz (~20 Hz cutoff):
//   filtered = LPF_ALPHA * new_sample + (1 - LPF_ALPHA) * previous_filtered
constexpr float IMU_LPF_ALPHA = 0.55f;

// Startup gyroscope bias calibration (stationary 2.5 s = 250 samples @ 100 Hz):
constexpr uint16_t GYRO_CAL_SAMPLES = 250;
// If gyroscope peak-to-peak swing during startup exceeds this (deg/s), the engine is
// cranking or the bike is moving -> abort calibration and load last good bias from NVS!
constexpr float GYRO_CAL_MAX_SWING_DPS = 6.0f;

// Speed threshold separating static accelerometer mode from kinematic GPS+Gyro mode:
//   v > 4.2 m/s (~15.1 km/h) -> use kinematic reference `atan2(v * yaw_earth, g)`
//   v <= 4.2 m/s             -> use filtered accelerometer `atan2(ay, az)`
constexpr float KINEMATIC_MIN_SPEED_MS = 4.2f;

// Dynamic Complementary Filter blending factor `alpha`:
//   lean = alpha * (lean + gx * dt) + (1 - alpha) * theta_ref
constexpr float COMP_ALPHA_KINEMATIC_NORMAL = 0.980f;  // 98% gyro, 2% GPS+yaw kinematic ref
constexpr float COMP_ALPHA_STATIC_NORMAL    = 0.985f;  // Low speed / stopped: gentler accel pull
constexpr float COMP_ALPHA_DISTURBED        = 0.995f;  // Hard braking, bumps, or lost GPS fix
constexpr float COMP_ALPHA_NO_GPS_MOVING    = 0.998f;  // Tunnel while riding: trust gyro almost 100%

// Thresholds to detect braking/acceleration or bumps that disturb the reference angle:
constexpr float DISTURB_LONG_G_THRESHOLD  = 0.35f;  // |ax| > 0.35 g (hard braking / acceleration)
constexpr float DISTURB_ACC_NORM_LOW_G    = 0.75f;  // Total acceleration < 0.75 g (crest/unloading)
constexpr float DISTURB_ACC_NORM_HIGH_G   = 1.35f;  // Total acceleration > 1.35 g (pothole bump at low speed)

// Safety lock for mounting zero calibration (`ZERO 0°` / 3s button hold):
// Prevents accidentally recalibrating 0° while riding!
constexpr float ZERO_CAL_MAX_SPEED_KMH = 2.0f;

// Physical lean clamp to prevent impossible outliers (MotoGP max is ~64°)
constexpr float MAX_VALID_LEAN_DEG = 80.0f;

// =============================================================================
// 7. TIMEZONE, BUTTON TIMINGS, AND LED BLINK PATTERNS
// =============================================================================
// UTC+1 (CET — Central European Time) for the CSV `cet_time` column
constexpr int8_t GPS_TZ_OFFSET_HOURS = 1;

// Push button debounce and gesture timings (milliseconds)
constexpr uint32_t BUTTON_DEBOUNCE_MS   = 50;    // Ignore mechanical switch bounce < 50 ms
constexpr uint32_t BUTTON_LONG_PRESS_MS = 3000;  // Hold 3 seconds to calibrate 0° + reset peaks

// LED blink intervals (milliseconds per half-cycle)
constexpr uint32_t LED_GPS_SEARCH_MS    = 500;   // Blinking every 0.5 s = searching satellites
constexpr uint32_t LED_REC_ACTIVE_MS    = 600;   // Slow blink = recording normally to microSD
constexpr uint32_t LED_REC_ERROR_MS     = 120;   // Fast blink = microSD missing or write error

// NVS (Non-Volatile Storage) namespace used by ESP32 `Preferences` library
constexpr const char* NVS_NAMESPACE = "motologger";

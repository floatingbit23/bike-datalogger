/**
 * @file telemetry_packet.h
 * @brief Shared 18-byte binary BLE telemetry contract and 1-byte control commands.
 *
 * WHY BINARY INSTEAD OF JSON?
 * Sending JSON text like `{"lean":-42.5,"speed":88.4,...}` takes ~90 bytes and forces
 * both the ESP32 and your smartphone to format and parse strings 20 times per second.
 * Instead, we pack all telemetry values into a fixed 18-byte binary structure that fits
 * inside a SINGLE BLE packet (default BLE ATT MTU allows 20 bytes of payload) with zero
 * fragmentation and minimal latency.
 *
 * C++ BEGINNER NOTE — WHAT IS `__attribute__((packed))`?
 * Normally, a 32-bit CPU inserts invisible empty "padding" bytes inside a `struct` to
 * align 16-bit and 32-bit variables on memory addresses divisible by 2 or 4.
 * Adding `__attribute__((packed))` forces the compiler to store every field tightly
 * back-to-back with ZERO padding, guaranteeing an exact 18-byte layout matching
 * JavaScript's `DataView` byte offsets in `web_app/app.js`.
 *
 * BYTE ORDER (ENDIANNESS):
 * The ESP32 Xtensa LX6 processor is natively little-endian (least-significant byte
 * first). In JavaScript `DataView`, we pass `true` as the second argument
 * (e.g., `view.getInt16(4, true)`) to decode little-endian values identically.
 */
#pragma once

#include <stdint.h>

// =============================================================================
// 1. STATUS BITMASK FLAGS (Byte 17: `status_flags`)
// =============================================================================
// C++ BEGINNER NOTE — BITMASKS:
// Instead of wasting 4 separate boolean bytes (4 bytes total), we pack up to 8
// true/false flags inside a single 8-bit `uint8_t` using bit shifts (`1U << bit`):
//   Bit 0 (0x01 = 0b00000001): microSD recording is active
//   Bit 1 (0x02 = 0b00000010): GPS has a valid 3D Fix
//   Bit 2 (0x04 = 0b00000100): microSD card initialized and healthy
//   Bit 3 (0x08 = 0b00001000): Firmware compiled with SIMULATE_SENSORS=1 (informational)
//
// To SET a bit:   flags |=  STATUS_FLAG_RECORDING;
// To CLEAR a bit: flags &= ~STATUS_FLAG_RECORDING;
// To CHECK a bit: bool isRec = (flags & STATUS_FLAG_RECORDING) != 0;
constexpr uint8_t STATUS_FLAG_RECORDING = (1U << 0);  // 0x01
constexpr uint8_t STATUS_FLAG_GPS_FIX   = (1U << 1);  // 0x02
constexpr uint8_t STATUS_FLAG_SD_OK     = (1U << 2);  // 0x04
constexpr uint8_t STATUS_FLAG_SIM_MODE  = (1U << 3);  // 0x08

// =============================================================================
// 2. BLE CONTROL COMMANDS (1-Byte WRITE / WRITE_NR from PWA -> ESP32)
// =============================================================================
// `enum class` is a type-safe enumeration introduced in modern C++ (C++11).
// Specifying `: uint8_t` forces each command constant to be stored as exactly 1 byte.
enum class BleCommand : uint8_t {
    TOGGLE_RECORDING = 0x01,  // Start or safely stop microSD CSV logging
    RESET_PEAKS      = 0x02,  // Reset session peak_left and peak_right back to 0.0 deg
    CALIBRATE_ZERO   = 0x03   // Save current upright bike roll as 0.0 deg in NVS (blocked if v > 2 km/h)
};

// =============================================================================
// 3. 18-BYTE PACKED TELEMETRY PACKET (ESP32 -> PWA via BLE NOTIFY @ 20 Hz)
// =============================================================================
// Fixed-point scaling avoids sending 4-byte floats (which would double packet size):
//   - Angles   (`x10`)  : int16_t / 10.0  -> resolution 0.1 deg  (range -3276.8 to +3276.7)
//   - Speed    (`x10`)  : uint16_t / 10.0 -> resolution 0.1 km/h (range 0.0 to 6553.5)
//   - G-forces (`x100`) : int16_t / 100.0 -> resolution 0.01 G   (range -327.68 to +327.67)
struct __attribute__((packed)) TelemetryPacket {
    uint32_t timestamp_ms;    // Bytes  0..3  (4 B) — Milliseconds since ESP32 boot (`millis()`)
    int16_t  lean_deg_x10;    // Bytes  4..5  (2 B) — Current lean angle * 10 (-left, +right; e.g., -425 = -42.5 deg)
    int16_t  peak_left_x10;   // Bytes  6..7  (2 B) — Session max LEFT lean * 10 as positive magnitude (e.g., 425 = 42.5 deg)
    int16_t  peak_right_x10;  // Bytes  8..9  (2 B) — Session max RIGHT lean * 10 as positive magnitude (e.g., 440 = 44.0 deg)
    uint16_t speed_kmh_x10;   // Bytes 10..11 (2 B) — GPS ground speed * 10 (e.g., 853 = 85.3 km/h)
    int16_t  brake_g_x100;    // Bytes 12..13 (2 B) — Longitudinal braking G * 100 (+braking, -acceleration)
    int16_t  lat_g_x100;      // Bytes 14..15 (2 B) — Horizontal cornering G * 100 (+right turn, -left turn)
    uint8_t  sats;            // Byte  16     (1 B) — Number of satellites used in navigation solution
    uint8_t  status_flags;    // Byte  17     (1 B) — Bitmask: bit0=recording, bit1=gps_fix, bit2=sd_ok, bit3=sim_mode
};

// C++ BEGINNER NOTE — `static_assert`:
// This check runs AT COMPILE TIME (zero runtime cost). If anyone accidentally adds a
// field or forgets `__attribute__((packed))`, the build immediately stops with a clear error.
static_assert(sizeof(TelemetryPacket) == 18,
              "TelemetryPacket MUST be exactly 18 bytes to fit in one unfragmented BLE packet!");

// =============================================================================
// 4. FULL 100 Hz LOG SAMPLE (Passed from Core 1 TaskIMU -> Ring Buffer -> Core 0 SD)
// =============================================================================
// Unlike the compact 18-byte BLE packet, the microSD CSV stores full-precision floats
// and all 6 raw/filtered IMU axes so `tools/analyze_log.py` can plot rides AND
// offline-recompute the sensor fusion filter with different alpha values.
struct LogSample {
    uint32_t timestamp_ms;   // ESP32 uptime in milliseconds
    uint8_t  cet_hour;       // Local CET (UTC+1) hour (0..23)
    uint8_t  cet_min;        // Minute (0..59)
    uint8_t  cet_sec;        // Second (0..59)
    uint8_t  cet_centisec;   // Centisecond (0..99)
    bool     time_valid;     // True once GPS has locked valid UTC time/date

    double   lat;            // Latitude in decimal degrees (double keeps ~1 cm precision!)
    double   lon;            // Longitude in decimal degrees
    float    speed_kmh;      // Ground speed in km/h
    uint8_t  sats;           // Satellites in use

    float    ax;             // Filtered accelerometer X (g, +forward / -braking)
    float    ay;             // Filtered accelerometer Y (g, +right)
    float    az;             // Filtered accelerometer Z (g, +down, +1.0 g upright at rest)
    float    gx;             // Bias-corrected & filtered gyro roll rate  (deg/s, +leaning right)
    float    gy;             // Bias-corrected & filtered gyro pitch rate (deg/s, +nose up)
    float    gz;             // Bias-corrected & filtered gyro yaw rate   (deg/s, +turning right)

    float    lean_deg;       // Fused motorcycle lean angle (deg, -left / +right)
    float    brake_g;        // Longitudinal braking force (g, +braking / -acceleration)
    float    lat_g;          // Horizontal lateral cornering force (g, +right / -left)
};

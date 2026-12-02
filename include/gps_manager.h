/**
 * @file gps_manager.h
 * @brief u-blox NEO-M8N binary UBX driver over UART2 (115200 baud, 10 Hz, Automotive).
 *
 * WHY BINARY UBX INSTEAD OF NMEA TEXT?
 * Standard GPS NMEA sentences (`$GPRMC,...`) waste UART bandwidth, require slow text
 * splitting/parsing on the CPU, and scatter date, speed, and satellite count across
 * different lines. The proprietary u-blox binary packet `UBX-NAV-PVT` delivers ALL of
 * them synchronized to the exact same satellite millisecond in one compact 92-byte frame
 * with a Fletcher-8 checksum (`CK_A`, `CK_B`).
 */
#pragma once

#include <stdint.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>

/**
 * @brief Thread-safe snapshot of the latest GPS navigation solution.
 */
struct GpsData {
    double   lat;           // Latitude  in decimal degrees (e.g., 40.5567890)
    double   lon;           // Longitude in decimal degrees (e.g., -4.1654321)
    float    speed_ms;      // Ground speed in m/s  (used directly by LeanEstimator!)
    float    speed_kmh;     // Ground speed in km/h (used by BLE packet & CSV)
    float    course_deg;    // Heading of motion in degrees (0..360)
    uint8_t  sats;          // Number of satellites used in navigation solution
    uint8_t  fix_type;      // 0=None, 2=2D Fix, 3=3D Fix, 4=GNSS+DR
    bool     has_3d_fix;    // True when fix_type >= 3 AND gnssFixOK bit is set

    // Local CET (UTC+1) calendar date and clock time for CSV filename & `cet_time` column
    uint16_t cet_year;
    uint8_t  cet_month;
    uint8_t  cet_day;
    uint8_t  cet_hour;
    uint8_t  cet_min;
    uint8_t  cet_sec;
    uint8_t  cet_centisec;
    bool     date_valid;    // True once GPS date lock is valid
    bool     time_valid;    // True once GPS time lock is valid

    uint32_t last_update_ms; // `millis()` timestamp when last valid PVT packet arrived
};

/**
 * @brief Configures NEO-M8N via UBX-CFG messages and parses incoming UBX-NAV-PVT frames.
 */
class GpsManager {
public:
    GpsManager();

    /**
     * @brief Opens UART2, reconfigures NEO-M8N from 9600 -> 115200 baud,
     *        disables NMEA, sets 10 Hz rate, sets Automotive dynamic model,
     *        and enables UBX-NAV-PVT output.
     */
    void begin();

    /**
     * @brief Non-blocking byte pump called frequently from `TaskGPS` (Core 0).
     *        Reads all available UART2 bytes through the UBX state machine.
     */
    void poll();

    /**
     * @brief Safely copies the latest GPS state for another FreeRTOS task (e.g. Core 1).
     *
     * C++ BEGINNER NOTE — WHY A SPINLOCK (`portMUX_TYPE`)?
     * `TaskGPS` writes 8-byte `double` coordinates on Core 0 while `TaskIMU` reads them
     * on Core 1. Without locking, Core 1 could read half of an old latitude and half of
     * a new latitude ("torn read"). A short spinlock makes the copy 100% atomic.
     */
    void getSnapshot(GpsData& out) const;

private:
    // UBX packet builder & UART2 transmitter
    void sendUbxMessage(uint8_t msgClass, uint8_t msgId,
                        const uint8_t* payload, uint16_t length);
    void sendConfigurationSequence();

    // Byte-by-byte UBX binary state machine
    void processByte(uint8_t b);
    void handleNavPvtPayload();

    // UTC -> UTC+1 (CET) calendar helper (handles midnight & month/leap-year rollovers)
    static void convertUtcToCet(uint16_t& year, uint8_t& month, uint8_t& day,
                                uint8_t& hour, int8_t offsetHours);
    static uint8_t daysInMonth(uint16_t year, uint8_t month);

    // Simulation generator matching ImuManager's canyon road speed profile
    void updateSimulatedGps();

    // Parser states matching `UBX Packet Structure`:
    //   [0xB5] [0x62] [CLASS] [ID] [LEN_L] [LEN_H] [PAYLOAD...] [CK_A] [CK_B]
    enum class ParseState : uint8_t {
        WAIT_SYNC1,
        WAIT_SYNC2,
        READ_CLASS,
        READ_ID,
        READ_LEN_LO,
        READ_LEN_HI,
        READ_PAYLOAD,
        READ_CK_A,
        READ_CK_B
    };

    ParseState _state;
    uint8_t    _rxClass;
    uint8_t    _rxId;
    uint16_t   _rxLen;
    uint16_t   _rxIndex;
    uint8_t    _ckA;
    uint8_t    _ckB;
    uint8_t    _rxCkA;
    uint8_t    _payloadBuf[100];  // UBX-NAV-PVT is exactly 92 bytes

    GpsData _data;
    // `mutable` allows locking the mutex even inside `const` getter methods like getSnapshot()
    mutable portMUX_TYPE _mux;
};

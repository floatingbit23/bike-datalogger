/**
 * @file gps_manager.cpp
 * @brief Implementation of u-blox NEO-M8N UBX binary configuration and 10 Hz NAV-PVT parser.
 */
#include "gps_manager.h"
#include "config.h"

#include <Arduino.h>
#include <string.h>
#include <math.h>

namespace {

// UBX framing constants (see UBX Packet Structure diagram)
constexpr uint8_t UBX_SYNC1 = 0xB5;  // ISO 8859-1 'µ'
constexpr uint8_t UBX_SYNC2 = 0x62;  // ASCII 'b'

// UBX Message Classes and IDs
constexpr uint8_t UBX_CLASS_NAV = 0x01;
constexpr uint8_t UBX_ID_NAV_PVT = 0x07;

constexpr uint8_t UBX_CLASS_CFG  = 0x06;
constexpr uint8_t UBX_ID_CFG_PRT = 0x00;  // Port baud rate & protocol masks
constexpr uint8_t UBX_ID_CFG_MSG = 0x01;  // Enable/disable specific message rates
constexpr uint8_t UBX_ID_CFG_RATE = 0x08; // Navigation measurement rate (100 ms = 10 Hz)
constexpr uint8_t UBX_ID_CFG_NAV5 = 0x24; // Dynamic navigation engine model (Automotive)

// Exact 92-byte binary layout of u-blox M8 `UBX-NAV-PVT` payload (little-endian).
// Using `__attribute__((packed))` lets us copy the received byte array directly
// into this struct with `memcpy` instead of manual error-prone bit shifts!
struct __attribute__((packed)) UbxNavPvtPayload {
    uint32_t iTOW;       // Offset  0: GPS time of week (ms)
    uint16_t year;       // Offset  4: UTC Year (1999..2099)
    uint8_t  month;      // Offset  6: UTC Month (1..12)
    uint8_t  day;        // Offset  7: UTC Day (1..31)
    uint8_t  hour;       // Offset  8: UTC Hour (0..23)
    uint8_t  min;        // Offset  9: UTC Minute (0..59)
    uint8_t  sec;        // Offset 10: UTC Second (0..60)
    uint8_t  valid;      // Offset 11: bit0=validDate, bit1=validTime
    uint32_t tAcc;       // Offset 12: Time accuracy estimate (ns)
    int32_t  nano;       // Offset 16: Fraction of second (-500ms..+500ms, ns)
    uint8_t  fixType;    // Offset 20: 0=No fix, 2=2D, 3=3D, 4=GNSS+DR
    uint8_t  flags;      // Offset 21: bit0=gnssFixOK
    uint8_t  flags2;     // Offset 22
    uint8_t  numSV;      // Offset 23: Number of satellites used in Nav Solution
    int32_t  lon;        // Offset 24: Longitude (deg * 1e-7)
    int32_t  lat;        // Offset 28: Latitude  (deg * 1e-7)
    int32_t  height;     // Offset 32: Height above ellipsoid (mm)
    int32_t  hMSL;       // Offset 36: Height above mean sea level (mm)
    uint32_t hAcc;       // Offset 40: Horizontal accuracy estimate (mm)
    uint32_t vAcc;       // Offset 44: Vertical accuracy estimate (mm)
    int32_t  velN;       // Offset 48: NED north velocity (mm/s)
    int32_t  velE;       // Offset 52: NED east velocity  (mm/s)
    int32_t  velD;       // Offset 56: NED down velocity  (mm/s)
    int32_t  gSpeed;     // Offset 60: Ground Speed 2D (mm/s)
    int32_t  headMot;    // Offset 64: Heading of motion 2D (deg * 1e-5)
    uint32_t sAcc;       // Offset 68: Speed accuracy estimate (mm/s)
    uint32_t headAcc;    // Offset 72: Heading accuracy estimate (deg * 1e-5)
    uint16_t pDOP;       // Offset 76: Position DOP (0.01)
    uint8_t  reserved1[6]; // Offset 78..83
    int32_t  headVeh;    // Offset 84: Heading of vehicle (deg * 1e-5)
    int16_t  magDec;     // Offset 88: Magnetic declination
    uint16_t magAcc;     // Offset 90: Magnetic declination accuracy
};

static_assert(sizeof(UbxNavPvtPayload) == 92,
              "UBX-NAV-PVT payload must be exactly 92 bytes!");

// If no valid packet arrives for > 1.5 seconds, consider GPS fix stale
constexpr uint32_t GPS_STALE_TIMEOUT_MS = 1500;

}  // namespace

// =============================================================================
// CONSTRUCTOR
// =============================================================================
GpsManager::GpsManager()
    : _state(ParseState::WAIT_SYNC1),
      _rxClass(0),
      _rxId(0),
      _rxLen(0),
      _rxIndex(0),
      _ckA(0),
      _ckB(0),
      _rxCkA(0),
      _payloadBuf{},
      _data{},
      _mux(portMUX_INITIALIZER_UNLOCKED) {}

// =============================================================================
// INITIALIZATION & UBX CONFIGURATION AT BOOT
// =============================================================================
void GpsManager::begin() {
#if SIMULATE_SENSORS
    Serial.println("[GPS] SIMULATE_SENSORS=1 active -> bypassing physical UART2 NEO-M8N init.");
    updateSimulatedGps();
    return;
#else
    // Enlarge UART2 hardware RX ring buffer BEFORE calling begin() so 10 Hz
    // bursts never drop bytes while FreeRTOS switches tasks on Core 0.
    Serial2.setRxBufferSize(1024);

    // Step 1: Open UART2 at the NEO-M8N factory default baud rate (9600)
    Serial2.begin(GPS_BAUD_DEFAULT, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
    delay(250);  // Give NEO-M8N power-on boot time if powered simultaneously with ESP32

    // Send CFG-PRT at 9600 baud to switch NEO-M8N to 115200 baud & UBX-only output
    // Payload (20 bytes): UART1, 8N1 (0x08D0), 115200 baud (0x0001C200), in=UBX+NMEA, out=UBX
    const uint8_t cfgPrt[20] = {
        0x01,                   // portID = 1 (UART1)
        0x00,                   // reserved1
        0x00, 0x00,             // txReady (disabled)
        0xD0, 0x08, 0x00, 0x00, // mode: 8 bits, no parity, 1 stop bit
        0x00, 0xC2, 0x01, 0x00, // baudRate: 115200 (0x0001C200 little-endian)
        0x03, 0x00,             // inProtoMask:  UBX (0x01) + NMEA (0x02)
        0x01, 0x00,             // outProtoMask: UBX only (0x01) -> silences NMEA text!
        0x00, 0x00,             // flags
        0x00, 0x00              // reserved2
    };
    sendUbxMessage(UBX_CLASS_CFG, UBX_ID_CFG_PRT, cfgPrt, sizeof(cfgPrt));
    Serial2.flush();  // Wait until every byte physically leaves TX2
    delay(100);

    // Step 2: Re-open UART2 at 115200 baud
    Serial2.updateBaudRate(GPS_BAUD_TARGET);
    delay(50);

    // Resend CFG-PRT at 115200 in case the ESP32 reset without power-cycling the GPS
    sendUbxMessage(UBX_CLASS_CFG, UBX_ID_CFG_PRT, cfgPrt, sizeof(cfgPrt));
    delay(50);

    // Step 3: Send 10 Hz rate, Automotive dynamic model, and NAV-PVT enable
    sendConfigurationSequence();

    // Flush any stale NMEA bytes sitting in the RX buffer from before the switch
    while (Serial2.available() > 0) {
        Serial2.read();
    }

    Serial.println("[GPS] NEO-M8N configured: 115200 baud, 10 Hz, Automotive, UBX-NAV-PVT.");
#endif
}

void GpsManager::sendConfigurationSequence() {
    // 1. CFG-RATE: 100 ms measurement period (10 Hz), 1 cycle/nav, GPS time ref
    const uint8_t cfgRate[6] = {
        0x64, 0x00,  // measRate = 100 ms (0x0064 little-endian) -> 10 Hz
        0x01, 0x00,  // navRate  = 1
        0x01, 0x00   // timeRef  = 1 (GPS time)
    };
    sendUbxMessage(UBX_CLASS_CFG, UBX_ID_CFG_RATE, cfgRate, sizeof(cfgRate));
    delay(40);

    // 2. CFG-NAV5: Dynamic Platform Model = 4 (Automotive)
    // Mask 0x0001 tells u-blox to update ONLY dynModel and keep all other defaults.
    uint8_t cfgNav5[36] = {0};
    cfgNav5[0] = 0x01;  // mask low byte: bit 0 = apply dynModel
    cfgNav5[1] = 0x00;  // mask high byte
    cfgNav5[2] = 0x04;  // dynModel = 4 (Automotive: optimized for vehicle accel/turns)
    sendUbxMessage(UBX_CLASS_CFG, UBX_ID_CFG_NAV5, cfgNav5, sizeof(cfgNav5));
    delay(40);

    // 3. CFG-MSG: Enable UBX-NAV-PVT (Class 0x01, ID 0x07) at rate = 1 (every 100 ms)
    const uint8_t cfgMsgNavPvt[3] = {
        UBX_CLASS_NAV,
        UBX_ID_NAV_PVT,
        0x01
    };
    sendUbxMessage(UBX_CLASS_CFG, UBX_ID_CFG_MSG, cfgMsgNavPvt, sizeof(cfgMsgNavPvt));
    delay(40);
}

// =============================================================================
// UBX TRANSMITTER WITH FLETCHER-8 CHECKSUM
// =============================================================================
void GpsManager::sendUbxMessage(uint8_t msgClass, uint8_t msgId,
                                const uint8_t* payload, uint16_t length) {
    // Compute u-blox 8-bit Fletcher checksum over [Class, ID, LenLo, LenHi, Payload...]
    uint8_t ckA = 0;
    uint8_t ckB = 0;

    auto feedCk = [&](uint8_t byte) {
        ckA = static_cast<uint8_t>(ckA + byte);
        ckB = static_cast<uint8_t>(ckB + ckA);
    };

    const uint8_t lenLo = static_cast<uint8_t>(length & 0xFF);
    const uint8_t lenHi = static_cast<uint8_t>((length >> 8) & 0xFF);

    feedCk(msgClass);
    feedCk(msgId);
    feedCk(lenLo);
    feedCk(lenHi);
    for (uint16_t i = 0; i < length; ++i) {
        feedCk(payload[i]);
    }

    // Write complete UBX binary packet to UART2
    Serial2.write(UBX_SYNC1);
    Serial2.write(UBX_SYNC2);
    Serial2.write(msgClass);
    Serial2.write(msgId);
    Serial2.write(lenLo);
    Serial2.write(lenHi);
    if (length > 0 && payload != nullptr) {
        Serial2.write(payload, length);
    }
    Serial2.write(ckA);
    Serial2.write(ckB);
}

// =============================================================================
// NON-BLOCKING POLL & UBX BYTE-BY-BYTE STATE MACHINE
// =============================================================================
void GpsManager::poll() {
#if SIMULATE_SENSORS
    updateSimulatedGps();
    return;
#else
    while (Serial2.available() > 0) {
        const uint8_t b = static_cast<uint8_t>(Serial2.read());
        processByte(b);
    }

    // Detect if the GPS stopped answering (e.g., tunnel or unplugged cable)
    const uint32_t now = millis();
    portENTER_CRITICAL(&_mux);
    if (_data.has_3d_fix && (now - _data.last_update_ms > GPS_STALE_TIMEOUT_MS)) {
        _data.has_3d_fix = false;
    }
    portEXIT_CRITICAL(&_mux);
#endif
}

void GpsManager::processByte(uint8_t b) {
    switch (_state) {
        case ParseState::WAIT_SYNC1:
            if (b == UBX_SYNC1) {
                _state = ParseState::WAIT_SYNC2;
            }
            break;

        case ParseState::WAIT_SYNC2:
            if (b == UBX_SYNC2) {
                _ckA = 0;
                _ckB = 0;
                _state = ParseState::READ_CLASS;
            } else if (b != UBX_SYNC1) {
                _state = ParseState::WAIT_SYNC1;
            }
            break;

        case ParseState::READ_CLASS:
            _rxClass = b;
            _ckA = static_cast<uint8_t>(_ckA + b);
            _ckB = static_cast<uint8_t>(_ckB + _ckA);
            _state = ParseState::READ_ID;
            break;

        case ParseState::READ_ID:
            _rxId = b;
            _ckA = static_cast<uint8_t>(_ckA + b);
            _ckB = static_cast<uint8_t>(_ckB + _ckA);
            _state = ParseState::READ_LEN_LO;
            break;

        case ParseState::READ_LEN_LO:
            _rxLen = b;
            _ckA = static_cast<uint8_t>(_ckA + b);
            _ckB = static_cast<uint8_t>(_ckB + _ckA);
            _state = ParseState::READ_LEN_HI;
            break;

        case ParseState::READ_LEN_HI:
            _rxLen |= static_cast<uint16_t>(b) << 8;
            _ckA = static_cast<uint8_t>(_ckA + b);
            _ckB = static_cast<uint8_t>(_ckB + _ckA);
            _rxIndex = 0;

            if (_rxLen == 0) {
                _state = ParseState::READ_CK_A;
            } else if (_rxLen > sizeof(_payloadBuf)) {
                // Ignore packets larger than our buffer (we only care about 92-byte NAV-PVT)
                _state = ParseState::WAIT_SYNC1;
            } else {
                _state = ParseState::READ_PAYLOAD;
            }
            break;

        case ParseState::READ_PAYLOAD:
            _payloadBuf[_rxIndex++] = b;
            _ckA = static_cast<uint8_t>(_ckA + b);
            _ckB = static_cast<uint8_t>(_ckB + _ckA);

            if (_rxIndex >= _rxLen) {
                _state = ParseState::READ_CK_A;
            }
            break;

        case ParseState::READ_CK_A:
            _rxCkA = b;
            _state = ParseState::READ_CK_B;
            break;

        case ParseState::READ_CK_B:
            // Verify both checksum bytes before trusting ANY data!
            if (_rxCkA == _ckA && b == _ckB) {
                if (_rxClass == UBX_CLASS_NAV &&
                    _rxId == UBX_ID_NAV_PVT &&
                    _rxLen == sizeof(UbxNavPvtPayload)) {
                    handleNavPvtPayload();
                }
            }
            _state = ParseState::WAIT_SYNC1;
            break;
    }
}

void GpsManager::handleNavPvtPayload() {
    UbxNavPvtPayload pvt{};
    memcpy(&pvt, _payloadBuf, sizeof(UbxNavPvtPayload));

    // Convert UTC date & time into local CET (UTC+1)
    uint16_t year  = pvt.year;
    uint8_t  month = pvt.month;
    uint8_t  day   = pvt.day;
    uint8_t  hour  = pvt.hour;
    const bool dateOk = (pvt.valid & 0x01) != 0 && year >= 2024;
    const bool timeOk = (pvt.valid & 0x02) != 0;

    if (dateOk && timeOk) {
        convertUtcToCet(year, month, day, hour, GPS_TZ_OFFSET_HOURS);
    }

    // Round nanoseconds to centiseconds (0..99), clamping negative nano fractions safely
    int32_t cs = (pvt.nano >= 0) ? (pvt.nano / 10000000) : 0;
    if (cs > 99) cs = 99;

    const bool gnssFixOk = (pvt.flags & 0x01) != 0;
    const bool has3dFix  = (pvt.fixType >= 3) && gnssFixOk;

    // Ground speed arrives in mm/s; clamp negative noise to 0
    const float speedMs  = (pvt.gSpeed > 0) ? (static_cast<float>(pvt.gSpeed) * 0.001f) : 0.0f;
    const float speedKmh = speedMs * 3.6f;

    // Update the shared GpsData struct atomically so Core 1 never sees a partial update
    portENTER_CRITICAL(&_mux);
    _data.lat          = static_cast<double>(pvt.lat) * 1e-7;
    _data.lon          = static_cast<double>(pvt.lon) * 1e-7;
    _data.speed_ms     = speedMs;
    _data.speed_kmh    = speedKmh;
    _data.course_deg   = static_cast<float>(pvt.headMot) * 1e-5f;
    _data.sats         = pvt.numSV;
    _data.fix_type     = pvt.fixType;
    _data.has_3d_fix   = has3dFix;

    _data.cet_year     = year;
    _data.cet_month    = month;
    _data.cet_day      = day;
    _data.cet_hour     = hour;
    _data.cet_min      = pvt.min;
    _data.cet_sec      = pvt.sec;
    _data.cet_centisec = static_cast<uint8_t>(cs);
    _data.date_valid   = dateOk;
    _data.time_valid   = timeOk;
    _data.last_update_ms = millis();
    portEXIT_CRITICAL(&_mux);
}

// =============================================================================
// THREAD-SAFE SNAPSHOT GETTER (CALLED FROM CORE 1 @ 100 Hz)
// =============================================================================
void GpsManager::getSnapshot(GpsData& out) const {
    portENTER_CRITICAL(&_mux);
    out = _data;
    portEXIT_CRITICAL(&_mux);
}

// =============================================================================
// UTC -> CET (UTC+1) CALENDAR HELPER
// =============================================================================
uint8_t GpsManager::daysInMonth(uint16_t year, uint8_t month) {
    static constexpr uint8_t kDays[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    if (month < 1 || month > 12) return 31;
    if (month == 2) {
        const bool isLeap = ((year % 4 == 0) && (year % 100 != 0)) || (year % 400 == 0);
        return isLeap ? 29 : 28;
    }
    return kDays[month - 1];
}

void GpsManager::convertUtcToCet(uint16_t& year, uint8_t& month, uint8_t& day,
                                 uint8_t& hour, int8_t offsetHours) {
    int16_t h = static_cast<int16_t>(hour) + offsetHours;
    if (h >= 24) {
        h -= 24;
        day++;
        if (day > daysInMonth(year, month)) {
            day = 1;
            month++;
            if (month > 12) {
                month = 1;
                year++;
            }
        }
    } else if (h < 0) {
        h += 24;
        if (day > 1) {
            day--;
        } else {
            if (month > 1) {
                month--;
            } else {
                month = 12;
                year--;
            }
            day = daysInMonth(year, month);
        }
    }
    hour = static_cast<uint8_t>(h);
}

// =============================================================================
// SYNTHETIC GPS GENERATOR (SIMULATE_SENSORS == 1)
// =============================================================================
void GpsManager::updateSimulatedGps() {
    const uint32_t nowMs = millis();
    const float t = static_cast<float>(nowMs) * 0.001f;

    // Exact same speed equation as ImuManager::generateSimulatedSample()
    // so kinematic lean `atan2(v * yaw_earth, g)` matches the gyro perfectly!
    constexpr float wSpeed = 0.35f;
    const float speedMs  = 22.0f + 6.0f * cosf(wSpeed * t);
    const float speedKmh = speedMs * 3.6f;

    // Synthetic winding track near Puerto de la Cruz Verde (Madrid, Spain)
    const double lat = 40.5567 + 0.0025 * sin(0.06 * t);
    const double lon = -4.1654 + 0.0032 * cos(0.04 * t);

    const uint32_t totalSec = (11 * 3600) + (30 * 60) + (nowMs / 1000);
    const uint8_t hour = static_cast<uint8_t>((totalSec / 3600) % 24);
    const uint8_t min  = static_cast<uint8_t>((totalSec / 60) % 60);
    const uint8_t sec  = static_cast<uint8_t>(totalSec % 60);
    const uint8_t cs   = static_cast<uint8_t>((nowMs % 1000) / 10);

    portENTER_CRITICAL(&_mux);
    _data.lat            = lat;
    _data.lon            = lon;
    _data.speed_ms       = speedMs;
    _data.speed_kmh      = speedKmh;
    _data.course_deg     = fmodf(t * 15.0f, 360.0f);
    _data.sats           = 11;
    _data.fix_type       = 3;
    _data.has_3d_fix     = true;
    _data.cet_year       = 2026;
    _data.cet_month      = 12;
    _data.cet_day        = 2;
    _data.cet_hour       = hour;
    _data.cet_min        = min;
    _data.cet_sec        = sec;
    _data.cet_centisec   = cs;
    _data.date_valid     = true;
    _data.time_valid     = true;
    _data.last_update_ms = nowMs;
    portEXIT_CRITICAL(&_mux);
}

/**
 * @file sd_logger.cpp
 * @brief Implementation of the VSPI microSD block CSV logger and 512-sample Ring Buffer.
 */
#include "sd_logger.h"

#include <Arduino.h>
#include <SPI.h>
#include <SD.h>
#include <stdio.h>

namespace {

constexpr const char* LOG_DIR = "/logs";

// Exact CSV column header matching the project spec + approved CET time column:
constexpr const char* CSV_HEADER =
    "timestamp_ms,cet_time,lat,lon,speed_kmh,sats,"
    "ax,ay,az,gx,gy,gz,lean_deg,brake_g,lat_g\n";

// Mask for fast power-of-2 modulo wrap-around: `(idx + 1) & 511` == `(idx + 1) % 512`
static_assert((LOG_RING_BUFFER_SIZE & (LOG_RING_BUFFER_SIZE - 1)) == 0,
              "LOG_RING_BUFFER_SIZE must be a power of 2!");
constexpr uint16_t RING_MASK = LOG_RING_BUFFER_SIZE - 1;

}  // namespace

// =============================================================================
// CONSTRUCTOR
// =============================================================================
SdLogger::SdLogger()
    : _ring{},
      _head(0),
      _tail(0),
      _count(0),
      _droppedSamples(0),
      _mux(portMUX_INITIALIZER_UNLOCKED),
      _file(),
      _sdOk(false),
      _recording(false),
      _lastFlushMs(0),
      _samplesWritten(0),
      _currentPath{0},
      _chunkBuf{0} {}

// =============================================================================
// HARDWARE INITIALIZATION (VSPI + NATIVE ESP32 SD LIBRARY)
// =============================================================================
bool SdLogger::begin() {
#if SIMULATE_SENSORS
    Serial.println("[SD] SIMULATE_SENSORS=1 active -> virtual SD logger ready (no card required).");
    _sdOk = true;
    return true;
#else
    // Initialize the default VSPI controller on our exact schematic pins
    SPI.begin(PIN_SD_SCK, PIN_SD_MISO, PIN_SD_MOSI, PIN_SD_CS);

    if (!SD.begin(PIN_SD_CS, SPI, SD_SPI_FREQ_HZ)) {
        Serial.println("[SD] ERROR: microSD mount failed! Check 3.3V wiring, FAT32 format, or card.");
        _sdOk = false;
        return false;
    }

    const uint8_t cardType = SD.cardType();
    if (cardType == CARD_NONE) {
        Serial.println("[SD] ERROR: No microSD card inserted.");
        _sdOk = false;
        return false;
    }

    // Ensure `/logs` folder exists on the FAT32 filesystem
    if (!SD.exists(LOG_DIR)) {
        if (!SD.mkdir(LOG_DIR)) {
            Serial.println("[SD] ERROR: Could not create /logs directory on microSD.");
            _sdOk = false;
            return false;
        }
    }

    const uint64_t cardSizeMB = SD.cardSize() / (1024ULL * 1024ULL);
    Serial.printf("[SD] microSD mounted OK (%llu MB). Logging directory: %s\n",
                  cardSizeMB, LOG_DIR);
    _sdOk = true;
    return true;
#endif
}

// =============================================================================
// RING BUFFER PRODUCER (CALLED FROM CORE 1 @ 100 Hz — NEVER BLOCKS!)
// =============================================================================
bool SdLogger::pushSample(const LogSample& sample) {
    if (!_recording) {
        return false;
    }

    bool stored = false;
    portENTER_CRITICAL(&_mux);
    if (_count < LOG_RING_BUFFER_SIZE) {
        _ring[_head] = sample;
        _head = (_head + 1) & RING_MASK;
        _count++;
        stored = true;
    } else {
        // Buffer is completely full (e.g., SD stalled > 5 s). Drop sample rather than
        // blocking Core 1's 100 Hz lean estimator!
        _droppedSamples++;
    }
    portEXIT_CRITICAL(&_mux);

    return stored;
}

bool SdLogger::popSample(LogSample& out) {
    bool hasData = false;
    portENTER_CRITICAL(&_mux);
    if (_count > 0) {
        out = _ring[_tail];
        _tail = (_tail + 1) & RING_MASK;
        _count--;
        hasData = true;
    }
    portEXIT_CRITICAL(&_mux);
    return hasData;
}

uint16_t SdLogger::getPendingCount() const {
    portENTER_CRITICAL(&_mux);
    const uint16_t c = _count;
    portEXIT_CRITICAL(&_mux);
    return c;
}

// =============================================================================
// START / STOP MANUAL RECORDING (CALLED ONLY FROM CORE 0 `TaskSDLogger`)
// =============================================================================
bool SdLogger::startRecording(const GpsData& gpsSnapshot) {
    if (_recording) {
        return true;  // Already recording
    }
    if (!_sdOk) {
        Serial.println("[SD] Cannot start recording: microSD is not ready!");
        return false;
    }

    // Clear any stale samples from a previous run
    portENTER_CRITICAL(&_mux);
    _head = 0;
    _tail = 0;
    _count = 0;
    portEXIT_CRITICAL(&_mux);
    _droppedSamples = 0;
    _samplesWritten = 0;

#if SIMULATE_SENSORS
    snprintf(_currentPath, sizeof(_currentPath), "%s/ride_%04u%02u%02u_sim.csv",
             LOG_DIR, gpsSnapshot.cet_year, gpsSnapshot.cet_month, gpsSnapshot.cet_day);
    _recording = true;
    _lastFlushMs = millis();
    Serial.printf("[SD-SIM] Virtual recording STARTED -> %s\n", _currentPath);
    return true;
#else
    if (!buildNextFilename(gpsSnapshot, _currentPath, sizeof(_currentPath))) {
        Serial.println("[SD] ERROR: Could not allocate a free CSV filename.");
        _sdOk = false;
        return false;
    }

    _file = SD.open(_currentPath, FILE_WRITE);
    if (!_file) {
        Serial.printf("[SD] ERROR: Failed to open %s for writing.\n", _currentPath);
        _sdOk = false;
        return false;
    }

    // Write the CSV column header immediately and flush so the file is valid right away
    const size_t headerLen = strlen(CSV_HEADER);
    if (_file.write(reinterpret_cast<const uint8_t*>(CSV_HEADER), headerLen) != headerLen) {
        Serial.println("[SD] ERROR: Failed writing CSV header.");
        _file.close();
        _sdOk = false;
        return false;
    }
    _file.flush();

    _lastFlushMs = millis();
    _recording = true;
    Serial.printf("[SD] Recording STARTED -> %s\n", _currentPath);
    return true;
#endif
}

void SdLogger::stopRecording() {
    if (!_recording) {
        return;
    }

    // Stop Core 1 from pushing new samples first
    _recording = false;

#if SIMULATE_SENSORS
    // Drain virtual ring buffer cleanly
    LogSample discard{};
    while (popSample(discard)) {
        _samplesWritten++;
    }
    Serial.printf("[SD-SIM] Virtual recording STOPPED (%lu samples, %lu dropped).\n",
                  static_cast<unsigned long>(_samplesWritten),
                  static_cast<unsigned long>(_droppedSamples));
#else
    // Flush every remaining sample in the Ring Buffer before closing the file!
    drainRingToFile(true);
    if (_file) {
        _file.flush();
        _file.close();
    }
    Serial.printf("[SD] Recording STOPPED cleanly -> %s (%lu rows, %lu dropped).\n",
                  _currentPath,
                  static_cast<unsigned long>(_samplesWritten),
                  static_cast<unsigned long>(_droppedSamples));
#endif
}

// =============================================================================
// PERIODIC BLOCK FLUSH (CALLED FROM CORE 0 `TaskSDLogger`)
// =============================================================================
void SdLogger::processFlush() {
    if (!_recording) {
        return;
    }

    const uint32_t nowMs = millis();
    const uint16_t pending = getPendingCount();

    // Write whenever at least 500 ms passed OR more than 50 samples (~0.5 s) accumulated
    const bool timeDue = (nowMs - _lastFlushMs) >= SD_FLUSH_PERIOD_MS;
    if (!timeDue && pending < 50) {
        return;
    }

#if SIMULATE_SENSORS
    LogSample s{};
    while (popSample(s)) {
        _samplesWritten++;
    }
    _lastFlushMs = nowMs;
#else
    drainRingToFile(timeDue);
#endif
}

void SdLogger::drainRingToFile(bool forceFlush) {
    if (!_file) {
        _recording = false;
        _sdOk = false;
        return;
    }

    size_t bufUsed = 0;
    LogSample s{};

    // Pull samples from the Ring Buffer and pack them into `_chunkBuf` as CSV text lines
    while (popSample(s)) {
        char cetStr[16];
        if (s.time_valid) {
            snprintf(cetStr, sizeof(cetStr), "%02u:%02u:%02u.%02u",
                     s.cet_hour, s.cet_min, s.cet_sec, s.cet_centisec);
        } else {
            cetStr[0] = '\0';  // Leave empty until GPS acquires UTC time lock
        }

        // Format one CSV row (typical line length ~105 bytes)
        char line[160];
        const int len = snprintf(
            line, sizeof(line),
            "%lu,%s,%.7f,%.7f,%.2f,%u,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.2f,%.3f,%.3f\n",
            static_cast<unsigned long>(s.timestamp_ms),
            cetStr,
            s.lat,
            s.lon,
            s.speed_kmh,
            static_cast<unsigned int>(s.sats),
            s.ax, s.ay, s.az,
            s.gx, s.gy, s.gz,
            s.lean_deg,
            s.brake_g,
            s.lat_g);

        if (len <= 0 || static_cast<size_t>(len) >= sizeof(line)) {
            continue;
        }

        // If this line wouldn't fit in `_chunkBuf`, write the current chunk to SD first
        if (bufUsed + static_cast<size_t>(len) >= CHUNK_BUF_SIZE) {
            const size_t written =
                _file.write(reinterpret_cast<const uint8_t*>(_chunkBuf), bufUsed);
            if (written != bufUsed) {
                Serial.println("[SD] ERROR: Block write failed! Stopping recording.");
                _file.close();
                _recording = false;
                _sdOk = false;
                return;
            }
            bufUsed = 0;
        }

        memcpy(_chunkBuf + bufUsed, line, static_cast<size_t>(len));
        bufUsed += static_cast<size_t>(len);
        _samplesWritten++;
    }

    // Write any remaining formatted rows in `_chunkBuf`
    if (bufUsed > 0) {
        const size_t written =
            _file.write(reinterpret_cast<const uint8_t*>(_chunkBuf), bufUsed);
        if (written != bufUsed) {
            Serial.println("[SD] ERROR: Final chunk write failed! Stopping recording.");
            _file.close();
            _recording = false;
            _sdOk = false;
            return;
        }
    }

    // Periodically commit FAT32 metadata so even an unexpected power cut keeps prior data
    if (forceFlush) {
        _file.flush();
        _lastFlushMs = millis();
    }
}

// =============================================================================
// AUTO-INCREMENTING FILENAME GENERATOR (WITH OPTIONAL GPS DATE)
// =============================================================================
bool SdLogger::buildNextFilename(const GpsData& gpsSnapshot, char* outPath, size_t maxLen) {
    for (uint16_t idx = 1; idx <= 9999; ++idx) {
        if (gpsSnapshot.date_valid && gpsSnapshot.cet_year >= 2024) {
            snprintf(outPath, maxLen, "%s/ride_%04u%02u%02u_%04u.csv",
                     LOG_DIR,
                     static_cast<unsigned int>(gpsSnapshot.cet_year),
                     static_cast<unsigned int>(gpsSnapshot.cet_month),
                     static_cast<unsigned int>(gpsSnapshot.cet_day),
                     static_cast<unsigned int>(idx));
        } else {
            snprintf(outPath, maxLen, "%s/ride_%04u.csv",
                     LOG_DIR, static_cast<unsigned int>(idx));
        }

        if (!SD.exists(outPath)) {
            return true;
        }
    }
    return false;
}

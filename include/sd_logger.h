/**
 * @file sd_logger.h
 * @brief Lock-safe RAM Ring Buffer and block-flushing CSV logger over VSPI microSD.
 *
 * WHY DO WE NEED A RING BUFFER IN RAM?
 * Writing directly to a microSD card inside `TaskIMU` (Core 1 @ 100 Hz) would be
 * disastrous: FAT32 flash cards occasionally stall for 20-150 ms while erasing blocks,
 * causing us to drop 10-15 consecutive gyroscope readings mid-corner!
 *
 * Instead, we decouple the two cores using a circular array ("Ring Buffer") of 512
 * `LogSample` slots (~5.12 seconds of margin):
 *   - PRODUCER (Core 1 `TaskIMU`)      : Drops 1 sample into `_ring[_head]` every 10 ms (takes < 2 us!).
 *   - CONSUMER (Core 0 `TaskSDLogger`) : Drains accumulated samples into a text chunk and writes
 *                                        them to the microSD every 500 ms with `flush()`.
 *
 * FILE NAMING:
 *   - With GPS date lock : `/logs/ride_YYYYMMDD_0001.csv`
 *   - Without GPS date   : `/logs/ride_0001.csv`
 */
#pragma once

#include "config.h"
#include "telemetry_packet.h"
#include "gps_manager.h"

#include <FS.h>
#include <stdint.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>

class SdLogger {
public:
    SdLogger();

    /**
     * @brief Initializes VSPI (SCK=18, MISO=19, MOSI=23, CS=5), mounts the FAT32
     *        microSD card using ESP32's native `SD` library, and creates `/logs`.
     * @return true if microSD mounted cleanly (or if SIMULATE_SENSORS == 1).
     */
    bool begin();

    /**
     * @brief Called from Core 1 (`TaskIMU` @ 100 Hz) to enqueue a new telemetry sample.
     *        NEVER touches the SPI bus and NEVER blocks!
     * @return true if stored in the Ring Buffer; false if not recording or buffer full.
     */
    bool pushSample(const LogSample& sample);

    /**
     * @brief Opens a new auto-incremented CSV file and starts recording.
     *        MUST ONLY be called from `TaskSDLogger` on Core 0!
     */
    bool startRecording(const GpsData& gpsSnapshot);

    /**
     * @brief Drains any remaining Ring Buffer samples, flushes, and safely closes the CSV.
     *        MUST ONLY be called from `TaskSDLogger` on Core 0!
     */
    void stopRecording();

    /**
     * @brief Drains queued samples from the Ring Buffer into a RAM text chunk and writes
     *        them to the open CSV file in a single block transfer.
     *        MUST ONLY be called from `TaskSDLogger` on Core 0!
     */
    void processFlush();

    /**
     * @brief Returns true if the microSD hardware is mounted and healthy.
     */
    bool isSdOk() const { return _sdOk; }

    /**
     * @brief Returns true if a ride CSV file is currently open and recording.
     */
    bool isRecording() const { return _recording; }

    /**
     * @brief Returns the number of samples currently waiting in the Ring Buffer.
     */
    uint16_t getPendingCount() const;

    /**
     * @brief Returns how many samples were dropped due to buffer overflow (ideally 0).
     */
    uint32_t getDroppedCount() const { return _droppedSamples; }

private:
    bool popSample(LogSample& out);
    bool buildNextFilename(const GpsData& gpsSnapshot, char* outPath, size_t maxLen);
    void drainRingToFile(bool forceFlush);

    // Circular buffer in RAM (512 samples * ~64 bytes ~= 32 KB of ESP32's 320 KB DRAM)
    LogSample _ring[LOG_RING_BUFFER_SIZE];
    uint16_t  _head;            // Next write slot (updated by Core 1 producer)
    uint16_t  _tail;            // Next read  slot (updated by Core 0 consumer)
    uint16_t  _count;           // Current number of unread samples in _ring
    uint32_t  _droppedSamples;  // Overflow counter for diagnostics

    mutable portMUX_TYPE _mux;  // Spinlock protecting _head, _tail, and _count across cores

    File     _file;             // Native ESP32 SD file handle (owned exclusively by Core 0)
    bool     _sdOk;             // True if microSD is present and healthy
    volatile bool _recording;   // `volatile` ensures Core 1 sees changes made on Core 0
    uint32_t _lastFlushMs;      // Timestamp of last FAT32 `file.flush()`
    uint32_t _samplesWritten;   // Total CSV rows written to the current ride file
    char     _currentPath[48];  // Active file path (e.g., "/logs/ride_20261202_0001.csv")

    // Reusable 8 KB chunk buffer so we format multiple CSV rows and write in ONE SPI burst
    static constexpr size_t CHUNK_BUF_SIZE = 8192;
    char _chunkBuf[CHUNK_BUF_SIZE];
};

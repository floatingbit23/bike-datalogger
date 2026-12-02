/**
 * @file imu_manager.h
 * @brief Bosch BMI160 6-axis IMU driver over I2C with auto-address detection,
 *        vibration-safe NVS gyro bias calibration, and software low-pass filter.
 *
 * VEHICLE AXIS CONVENTION (after orientation mapping inside this module):
 *   +X : Forward       (ax > 0 accelerating, ax < 0 braking)
 *   +Y : Right         (ay > 0 when leaning right at rest)
 *   +Z : Down          (az = +1.0 g upright at rest)
 *   +gx (Roll rate)  : deg/s, positive when leaning RIGHT
 *   +gy (Pitch rate) : deg/s, positive when pitching nose UP
 *   +gz (Yaw rate)   : deg/s, positive when turning RIGHT
 *
 * C++ BEGINNER NOTE — HEADER (.h) vs SOURCE (.cpp):
 * This `.h` file is the "public menu" (interface): it declares what data types
 * (`ImuData`) and class methods (`ImuManager::begin`, `readFiltered`, etc.) exist.
 * The actual implementation lives in `src/imu_manager.cpp`. Keeping them separate
 * makes large embedded projects clean, modular, and fast to compile.
 */
#pragma once

#include <stdint.h>

/**
 * @brief One processed 6-axis measurement from the BMI160 in vehicle coordinates.
 */
struct ImuData {
    float ax;   // Accelerometer X in g (+forward, -braking)
    float ay;   // Accelerometer Y in g (+right)
    float az;   // Accelerometer Z in g (+down; +1.0 g when stationary & upright)

    float gx;   // Bias-corrected & filtered gyro roll  rate in deg/s (+right lean)
    float gy;   // Bias-corrected & filtered gyro pitch rate in deg/s (+nose up)
    float gz;   // Bias-corrected & filtered gyro yaw   rate in deg/s (+right turn)

    bool valid; // True if the I2C read succeeded (or simulation mode is active)
};

/**
 * @brief Manages communication, calibration, and filtering for the BMI160 sensor.
 */
class ImuManager {
public:
    ImuManager();

    /**
     * @brief Initializes I2C @ 400 kHz, auto-detects BMI160 at 0x68 or 0x69,
     *        verifies CHIP_ID (0xD1), and configures 200 Hz ODR, +/-8g, +/-500 dps.
     * @return true if BMI160 initialized properly (or if SIMULATE_SENSORS == 1).
     */
    bool begin();

    /**
     * @brief Performs stationary gyroscope bias calibration (~2.5 seconds).
     *
     * SAFETY FEATURE (NVS FALLBACK):
     * If the motorcycle engine is cranking or the bike is moving during boot,
     * the gyro readings will swing wildly. Instead of saving a corrupted zero-bias,
     * this function detects the excessive swing, aborts the fresh calibration,
     * and loads the last known-good bias saved in ESP32 NVS (`Preferences`).
     *
     * @return true if a clean fresh calibration succeeded; false if fell back to NVS/zeros.
     */
    bool calibrateGyroBiasOnStartup();

    /**
     * @brief Reads all 6 axes in a single 12-byte I2C burst, applies axis mapping,
     *        subtracts gyro bias, and passes everything through the software LPF.
     *
     * C++ BEGINNER NOTE:
     * `ImuData& out` is a "reference". Instead of returning a bulky copy of the struct,
     * the caller passes an existing `ImuData` variable and we fill it directly in place.
     *
     * @param out Reference to the ImuData struct to populate.
     * @return true on successful read.
     */
    bool readFiltered(ImuData& out);

    /**
     * @brief Reads raw mapped 6-axis values WITHOUT software LPF (used during calibration).
     */
    bool readRawMapped(ImuData& out);

    /**
     * @brief Returns the detected I2C 7-bit address (0x68 or 0x69), or 0 if not found.
     */
    uint8_t getI2cAddress() const { return _i2cAddr; }

    /**
     * @brief Returns true if the BMI160 hardware (or simulator) is ready.
     */
    bool isReady() const { return _ready; }

private:
    // Low-level I2C register helpers (private because external modules don't need them)
    bool writeRegister(uint8_t reg, uint8_t value);
    bool readRegisters(uint8_t startReg, uint8_t* buffer, uint8_t length);
    bool probeAddress(uint8_t addr);

    // NVS (Flash non-volatile storage) persistence for gyro bias
    void loadBiasFromNvs();
    void saveBiasToNvs();

    // Physically consistent motorcycle simulator used when SIMULATE_SENSORS == 1
    void generateSimulatedSample(ImuData& out);

    uint8_t _i2cAddr;         // Detected I2C address (0x68 or 0x69)
    bool    _ready;           // True once begin() succeeds
    bool    _lpfInitialized;  // First sample seeds the LPF so it doesn't ramp up from 0

    // Gyroscope zero-rate offsets (deg/s) subtracted from every reading
    float _gxBias;
    float _gyBias;
    float _gzBias;

    // Previous software Low-Pass Filter outputs (stored between 100 Hz ticks)
    float _axFilt, _ayFilt, _azFilt;
    float _gxFilt, _gyFilt, _gzFilt;
};

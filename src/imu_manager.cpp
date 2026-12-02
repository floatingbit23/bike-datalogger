/**
 * @file imu_manager.cpp
 * @brief Implementation of the Bosch BMI160 register-level I2C driver,
 *        vibration-safe startup bias calibration, and software low-pass filter.
 */
#include "imu_manager.h"
#include "config.h"

#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <math.h>

// =============================================================================
// BOSCH BMI160 REGISTER MAP (From Official BMI160 Datasheet)
// =============================================================================
// C++ BEGINNER NOTE:
// `namespace { ... }` (an "anonymous namespace") makes these constants private
// to this single .cpp file so they can never collide with names in other files.
namespace {

constexpr uint8_t BMI160_REG_CHIP_ID   = 0x00;  // Must read back 0xD1
constexpr uint8_t BMI160_CHIP_ID_VALUE = 0xD1;

// Gyro (0x0C..0x11) and Accel (0x12..0x17) sit side-by-side in memory!
// Reading 12 consecutive bytes starting at 0x0C grabs all 6 axes atomically.
constexpr uint8_t BMI160_REG_DATA_START = 0x0C;

constexpr uint8_t BMI160_REG_ACC_CONF  = 0x40;  // Accel ODR + internal DLPF bandwidth
constexpr uint8_t BMI160_REG_ACC_RANGE = 0x41;  // Accel full-scale range (+/-8g)
constexpr uint8_t BMI160_REG_GYR_CONF  = 0x42;  // Gyro ODR + internal DLPF bandwidth
constexpr uint8_t BMI160_REG_GYR_RANGE = 0x43;  // Gyro full-scale range (+/-500 dps)
constexpr uint8_t BMI160_REG_CMD       = 0x7E;  // Command register (reset & power modes)
constexpr uint8_t BMI160_REG_I2C_WAKE  = 0x7F;  // Dummy read after reset ensures I2C mode

// Configuration byte values:
constexpr uint8_t BMI160_CMD_SOFT_RESET   = 0xB6;
constexpr uint8_t BMI160_CMD_ACC_NORMAL   = 0x11;
constexpr uint8_t BMI160_CMD_GYR_NORMAL   = 0x15;

// ODR = 0x09 (200 Hz) | BWP = 0x01 (OSR2 internal digital low-pass filter) = 0x19
constexpr uint8_t BMI160_ACC_CONF_200HZ_OSR2 = 0x19;
constexpr uint8_t BMI160_GYR_CONF_200HZ_OSR2 = 0x19;

constexpr uint8_t BMI160_ACC_RANGE_8G     = 0x08;  // +/- 8 g   -> 4096.0 LSB/g
constexpr uint8_t BMI160_GYR_RANGE_500DPS = 0x02;  // +/- 500/s -> 65.536 LSB/(deg/s)

// Scale factors converting signed 16-bit ADC counts (-32768..+32767) to physical units:
constexpr float ACC_LSB_PER_G   = 4096.0f;         // 32768 / 8.0 g
constexpr float GYR_LSB_PER_DPS = 65.536f;         // 32768 / 500.0 deg/s

// NVS keys (max 15 characters each in ESP32 Preferences!)
constexpr const char* KEY_GX_BIAS = "gx_bias";
constexpr const char* KEY_GY_BIAS = "gy_bias";
constexpr const char* KEY_GZ_BIAS = "gz_bias";

}  // namespace

// =============================================================================
// CONSTRUCTOR
// =============================================================================
// C++ BEGINNER NOTE:
// The `: _i2cAddr(0), ...` syntax after the constructor is called a "member
// initializer list". It initializes every member variable directly before the
// constructor body `{}` runs, which is faster and cleaner than assigning inside `{}`.
ImuManager::ImuManager()
    : _i2cAddr(0),
      _ready(false),
      _lpfInitialized(false),
      _gxBias(0.0f),
      _gyBias(0.0f),
      _gzBias(0.0f),
      _axFilt(0.0f),
      _ayFilt(0.0f),
      _azFilt(1.0f),
      _gxFilt(0.0f),
      _gyFilt(0.0f),
      _gzFilt(0.0f) {}

// =============================================================================
// HARDWARE INITIALIZATION
// =============================================================================
bool ImuManager::begin() {
#if SIMULATE_SENSORS
    Serial.println("[IMU] SIMULATE_SENSORS=1 active -> bypassing physical BMI160 I2C init.");
    _i2cAddr = BMI160_ADDR_PRIMARY;
    _ready = true;
    return true;
#else
    // Start ESP32 I2C peripheral on SDA=GPIO21, SCL=GPIO22 at 400 kHz
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_FREQ_HZ);
    Wire.setTimeOut(20);  // 20 ms I2C timeout prevents freezing Core 1 if a wire comes loose
    delay(20);

    // Auto-detect whether the BMI160 breakout's SAO pin selects 0x68 or 0x69
    if (probeAddress(BMI160_ADDR_PRIMARY)) {
        _i2cAddr = BMI160_ADDR_PRIMARY;
    } else if (probeAddress(BMI160_ADDR_SECONDARY)) {
        _i2cAddr = BMI160_ADDR_SECONDARY;
    } else {
        Serial.println("[IMU] ERROR: BMI160 not found at 0x68 or 0x69! Check SDA/SCL/3V3.");
        _ready = false;
        return false;
    }

    Serial.printf("[IMU] BMI160 detected at I2C address 0x%02X (CHIP_ID=0xD1).\n", _i2cAddr);

    // 1. Perform a clean soft reset so all registers start from a known factory state
    if (!writeRegister(BMI160_REG_CMD, BMI160_CMD_SOFT_RESET)) {
        Serial.println("[IMU] ERROR: Failed to send BMI160 soft reset.");
        return false;
    }
    delay(100);  // Datasheet requires waiting after soft reset

    // Dummy read of 0x7F ensures BMI160 locks into I2C mode cleanly
    uint8_t dummy = 0;
    readRegisters(BMI160_REG_I2C_WAKE, &dummy, 1);
    delay(5);

    // 2. Wake up Accelerometer into Normal Power Mode
    if (!writeRegister(BMI160_REG_CMD, BMI160_CMD_ACC_NORMAL)) {
        return false;
    }
    delay(10);  // Accel startup time (~3.8 ms)

    // 3. Wake up Gyroscope into Normal Power Mode
    if (!writeRegister(BMI160_REG_CMD, BMI160_CMD_GYR_NORMAL)) {
        return false;
    }
    delay(80);  // Gyro startup takes ~55-80 ms per Bosch datasheet

    // 4. Configure sample rate (200 Hz), internal hardware DLPF (OSR2), and ranges
    if (!writeRegister(BMI160_REG_ACC_CONF, BMI160_ACC_CONF_200HZ_OSR2) ||
        !writeRegister(BMI160_REG_ACC_RANGE, BMI160_ACC_RANGE_8G) ||
        !writeRegister(BMI160_REG_GYR_CONF, BMI160_GYR_CONF_200HZ_OSR2) ||
        !writeRegister(BMI160_REG_GYR_RANGE, BMI160_GYR_RANGE_500DPS)) {
        Serial.println("[IMU] ERROR: Failed writing BMI160 config registers.");
        return false;
    }

    // Load previously stored NVS gyro bias as an immediate safe baseline
    loadBiasFromNvs();

    _ready = true;
    Serial.println("[IMU] BMI160 configured: 200 Hz ODR, OSR2 DLPF, +/-8g, +/-500 dps.");
    return true;
#endif
}

// =============================================================================
// VIBRATION-SAFE STARTUP GYRO BIAS CALIBRATION
// =============================================================================
bool ImuManager::calibrateGyroBiasOnStartup() {
    if (!_ready) {
        return false;
    }

#if SIMULATE_SENSORS
    _gxBias = 0.0f;
    _gyBias = 0.0f;
    _gzBias = 0.0f;
    Serial.println("[IMU] Simulation mode: gyro bias set to 0.0 dps.");
    return true;
#else
    Serial.println("[IMU] Calibrating gyro bias (keep motorcycle still for 2.5 s)...");

    // Temporarily zero active bias so readRawMapped() returns pure uncompensated gyro
    const float prevGxBias = _gxBias;
    const float prevGyBias = _gyBias;
    const float prevGzBias = _gzBias;
    _gxBias = 0.0f;
    _gyBias = 0.0f;
    _gzBias = 0.0f;

    float sumX = 0.0f, sumY = 0.0f, sumZ = 0.0f;
    float minX =  1e6f, maxX = -1e6f;
    float minY =  1e6f, maxY = -1e6f;
    float minZ =  1e6f, maxZ = -1e6f;
    uint16_t validCount = 0;

    ImuData sample{};
    for (uint16_t i = 0; i < GYRO_CAL_SAMPLES; ++i) {
        if (readRawMapped(sample)) {
            sumX += sample.gx;
            sumY += sample.gy;
            sumZ += sample.gz;

            if (sample.gx < minX) minX = sample.gx;
            if (sample.gx > maxX) maxX = sample.gx;
            if (sample.gy < minY) minY = sample.gy;
            if (sample.gy > maxY) maxY = sample.gy;
            if (sample.gz < minZ) minZ = sample.gz;
            if (sample.gz > maxZ) maxZ = sample.gz;

            validCount++;
        }
        delay(IMU_PERIOD_MS);  // 10 ms between samples (250 * 10 ms = 2.5 seconds)
    }

    if (validCount < (GYRO_CAL_SAMPLES / 2)) {
        Serial.println("[IMU] WARNING: Too few valid samples during calibration; restoring NVS bias.");
        _gxBias = prevGxBias;
        _gyBias = prevGyBias;
        _gzBias = prevGzBias;
        return false;
    }

    const float swingX = maxX - minX;
    const float swingY = maxY - minY;
    const float swingZ = maxZ - minZ;

    // SAFETY CHECK: If the engine cranked or the rider moved the bike, the peak-to-peak
    // swing will exceed GYRO_CAL_MAX_SWING_DPS. Never save a noisy bias!
    if (swingX > GYRO_CAL_MAX_SWING_DPS ||
        swingY > GYRO_CAL_MAX_SWING_DPS ||
        swingZ > GYRO_CAL_MAX_SWING_DPS) {
        Serial.printf("[IMU] Vibration/motion detected (swing X=%.2f Y=%.2f Z=%.2f dps). "
                      "Aborting calibration and loading last good bias from NVS!\n",
                      swingX, swingY, swingZ);
        loadBiasFromNvs();
        return false;
    }

    // Motorcycle was steady -> compute clean averages and persist to Flash (NVS)
    _gxBias = sumX / static_cast<float>(validCount);
    _gyBias = sumY / static_cast<float>(validCount);
    _gzBias = sumZ / static_cast<float>(validCount);
    saveBiasToNvs();

    Serial.printf("[IMU] Clean gyro bias calibrated & saved to NVS: "
                  "gx=%.3f, gy=%.3f, gz=%.3f dps\n",
                  _gxBias, _gyBias, _gzBias);
    return true;
#endif
}

// =============================================================================
// RAW MAPPED READING (12-BYTE I2C BURST + AXIS ORIENTATION + BIAS SUBTRACTION)
// =============================================================================
bool ImuManager::readRawMapped(ImuData& out) {
    if (!_ready) {
        out.valid = false;
        return false;
    }

#if SIMULATE_SENSORS
    generateSimulatedSample(out);
    return true;
#else
    uint8_t raw[12];  // 6 bytes Gyro (0x0C..0x11) + 6 bytes Accel (0x12..0x17)
    if (!readRegisters(BMI160_REG_DATA_START, raw, sizeof(raw))) {
        out.valid = false;
        return false;
    }

    // C++ BEGINNER NOTE — RECONSTRUCTING 16-BIT SIGNED INTEGERS FROM TWO BYTES:
    // Each axis comes as two 8-bit bytes in little-endian order: Low byte first, High byte second.
    // Shifting the High byte left by 8 bits (`<< 8`) and combining with bitwise OR (`|`)
    // rebuilds the exact signed 16-bit integer (-32768 to +32767).
    auto toInt16 = [](uint8_t lo, uint8_t hi) -> int16_t {
        return static_cast<int16_t>((static_cast<uint16_t>(hi) << 8) | lo);
    };

    const float rawGx = static_cast<float>(toInt16(raw[0],  raw[1]))  / GYR_LSB_PER_DPS;
    const float rawGy = static_cast<float>(toInt16(raw[2],  raw[3]))  / GYR_LSB_PER_DPS;
    const float rawGz = static_cast<float>(toInt16(raw[4],  raw[5]))  / GYR_LSB_PER_DPS;

    const float rawAx = static_cast<float>(toInt16(raw[6],  raw[7]))  / ACC_LSB_PER_G;
    const float rawAy = static_cast<float>(toInt16(raw[8],  raw[9]))  / ACC_LSB_PER_G;
    const float rawAz = static_cast<float>(toInt16(raw[10], raw[11])) / ACC_LSB_PER_G;

    // Map raw MEMS axes into our motorcycle reference frame:
    //   +X forward, +Y right, +Z down (with az = +1.0 g upright at rest)
    //   +gx right lean, +gy nose up, +gz right turn
    //
    // PHYSICS NOTE:
    // A physical MEMS accelerometer measures upward normal reaction (f = a_kin - g).
    // When BMI160's printed +Z arrow points DOWN toward the asphalt (IMU_MOUNT_Z_DOWN),
    // raw ACC_Z reads -1.0 g at rest and leaning right gives negative raw ACC_Y.
    // Flipping the signs of rawAy and rawAz converts them into our convention where
    // stationary upright reads az = +1.0 g and leaning right gives ay > 0 -> atan2(ay, az) > 0!
#if IMU_MOUNT_ORIENTATION == IMU_MOUNT_Z_DOWN
    out.ax =  rawAx;
    out.ay = -rawAy;
    out.az = -rawAz;
    out.gx =  rawGx - _gxBias;
    out.gy =  rawGy - _gyBias;
    out.gz =  rawGz - _gzBias;
#elif IMU_MOUNT_ORIENTATION == IMU_MOUNT_Z_UP
    // PCB glued flat face-UP: +X_chip forward, +Y_chip left, +Z_chip up toward sky
    out.ax =  rawAx;
    out.ay =  rawAy;   // Leaning right tilts +Y_chip skyward -> positive ay
    out.az =  rawAz;   // Upright at rest points +Z_chip skyward -> +1.0 g
    out.gx =  rawGx - _gxBias;
    out.gy = -rawGy - _gyBias;
    out.gz = -rawGz - _gzBias;
#else
    #error "Invalid IMU_MOUNT_ORIENTATION in config.h"
#endif

    out.valid = true;
    return true;
#endif
}

// =============================================================================
// SOFTWARE LOW-PASS FILTERED READING (STEP 2 OF THE 5-STEP PIPELINE)
// =============================================================================
bool ImuManager::readFiltered(ImuData& out) {
    ImuData raw{};
    if (!readRawMapped(raw)) {
        out.valid = false;
        return false;
    }

    // Exponential Moving Average (1st-order IIR Low-Pass Filter, ~20 Hz cutoff @ 100 Hz):
    //   y[k] = 0.55 * x[k] + 0.45 * y[k - 1]
    // Removes high-frequency engine combustion vibration (~80-150 Hz) with minimal phase lag.
    if (!_lpfInitialized) {
        _axFilt = raw.ax;
        _ayFilt = raw.ay;
        _azFilt = raw.az;
        _gxFilt = raw.gx;
        _gyFilt = raw.gy;
        _gzFilt = raw.gz;
        _lpfInitialized = true;
    } else {
        constexpr float a = IMU_LPF_ALPHA;        // 0.55
        constexpr float b = 1.0f - IMU_LPF_ALPHA; // 0.45

        _axFilt = a * raw.ax + b * _axFilt;
        _ayFilt = a * raw.ay + b * _ayFilt;
        _azFilt = a * raw.az + b * _azFilt;

        _gxFilt = a * raw.gx + b * _gxFilt;
        _gyFilt = a * raw.gy + b * _gyFilt;
        _gzFilt = a * raw.gz + b * _gzFilt;
    }

    out.ax = _axFilt;
    out.ay = _ayFilt;
    out.az = _azFilt;
    out.gx = _gxFilt;
    out.gy = _gyFilt;
    out.gz = _gzFilt;
    out.valid = true;
    return true;
}

// =============================================================================
// LOW-LEVEL I2C REGISTER HELPERS
// =============================================================================
bool ImuManager::probeAddress(uint8_t addr) {
    _i2cAddr = addr;
    uint8_t chipId = 0;
    if (!readRegisters(BMI160_REG_CHIP_ID, &chipId, 1)) {
        return false;
    }
    return (chipId == BMI160_CHIP_ID_VALUE);
}

bool ImuManager::writeRegister(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(_i2cAddr);
    Wire.write(reg);
    Wire.write(value);
    // endTransmission() returns 0 on I2C ACK success
    return (Wire.endTransmission(true) == 0);
}

bool ImuManager::readRegisters(uint8_t startReg, uint8_t* buffer, uint8_t length) {
    Wire.beginTransmission(_i2cAddr);
    Wire.write(startReg);
    // Pass `false` to send an I2C Repeated-START without releasing the bus
    if (Wire.endTransmission(false) != 0) {
        return false;
    }

    const uint8_t received = Wire.requestFrom(_i2cAddr, length, static_cast<uint8_t>(true));
    if (received != length) {
        return false;
    }

    for (uint8_t i = 0; i < length; ++i) {
        buffer[i] = static_cast<uint8_t>(Wire.read());
    }
    return true;
}

// =============================================================================
// NVS PERSISTENCE FOR GYRO BIAS (ESP32 FLASH)
// =============================================================================
void ImuManager::loadBiasFromNvs() {
    Preferences prefs;
    // Second argument `true` opens NVS in read-only mode (safer, no flash wear)
    if (prefs.begin(NVS_NAMESPACE, true)) {
        _gxBias = prefs.getFloat(KEY_GX_BIAS, 0.0f);
        _gyBias = prefs.getFloat(KEY_GY_BIAS, 0.0f);
        _gzBias = prefs.getFloat(KEY_GZ_BIAS, 0.0f);
        prefs.end();
        Serial.printf("[IMU] Loaded gyro bias from NVS: gx=%.3f, gy=%.3f, gz=%.3f dps\n",
                      _gxBias, _gyBias, _gzBias);
    }
}

void ImuManager::saveBiasToNvs() {
    Preferences prefs;
    // Second argument `false` opens NVS in read-write mode
    if (prefs.begin(NVS_NAMESPACE, false)) {
        prefs.putFloat(KEY_GX_BIAS, _gxBias);
        prefs.putFloat(KEY_GY_BIAS, _gyBias);
        prefs.putFloat(KEY_GZ_BIAS, _gzBias);
        prefs.end();
    }
}

// =============================================================================
// PHYSICALLY CONSISTENT MOTORCYCLE SIMULATOR (SIMULATE_SENSORS == 1)
// =============================================================================
void ImuManager::generateSimulatedSample(ImuData& out) {
    // Smooth 24-second repeating canyon road profile:
    //   - Sweeping right-hander (~42 deg), brief straight + hard braking,
    //   - Sweeping left-hander  (~38 deg), S-chicane, acceleration out.
    // Because we derive roll rate (gx), yaw rate (gy, gz), and coordinated load (az)
    // analytically from the exact same math as a real bike, our real 5-step LeanEstimator
    // runs end-to-end on physically valid inputs during desk testing!
    const float t = static_cast<float>(millis()) * 0.001f;

    // Synthetic lean profile (deg) and its exact time derivative d(lean)/dt (deg/s)
    constexpr float w1 = 0.35f;  // Primary cornering cadence (rad/s)
    constexpr float w2 = 0.70f;  // Secondary harmonic for realistic corner transitions
    const float leanDeg = 34.0f * sinf(w1 * t) + 11.0f * sinf(w2 * t);
    const float rollRateDps = 34.0f * w1 * cosf(w1 * t) + 11.0f * w2 * cosf(w2 * t);

    // Matching ground speed profile (m/s): 16 to 28 m/s (~58 to 101 km/h)
    constexpr float wSpeed = 0.35f;
    const float speedMs = 22.0f + 6.0f * cosf(wSpeed * t);
    const float longAccelMss = -6.0f * wSpeed * sinf(wSpeed * t);  // Exact dv/dt!

    // Exact equilibrium horizontal yaw rate required to hold `leanDeg` at `speedMs`:
    //   tan(phi) = (v * yaw_earth) / g   =>   yaw_earth = (g * tan(phi)) / v
    const float phiRad = leanDeg * DEG_TO_RAD_F;
    const float yawEarthRadS = (GRAVITY_MSS * tanf(phiRad)) / fmaxf(speedMs, 1.0f);
    const float yawEarthDps  = yawEarthRadS * RAD_TO_DEG_F;

    // Project Earth yaw rate onto the leaned motorcycle's +Y and +Z body axes
    // (the exact inverse of Step 3: gy = yaw * sin(phi), gz = yaw * cos(phi))
    out.gx = rollRateDps;
    out.gy = yawEarthDps * sinf(phiRad);
    out.gz = yawEarthDps * cosf(phiRad);

    // Coordinated motorcycle turn: resultant force aligns with chassis +Z axis!
    //   ay ~ 0 g (water stays flat!), az = 1 / cos(phi) g (~1.41 g at 45 deg)
    out.ax = longAccelMss / GRAVITY_MSS;
    out.ay = 0.0f;
    out.az = 1.0f / fmaxf(cosf(phiRad), 0.25f);
    out.valid = true;
}

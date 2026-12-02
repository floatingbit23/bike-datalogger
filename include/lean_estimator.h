/**
 * @file lean_estimator.h
 * @brief 100 Hz motorcycle lean-angle sensor fusion engine (5-step dynamic complementary filter).
 *
 * WHY AN ACCELEROMETER ALONE FAILS ON A MOTORCYCLE:
 * In a coordinated turn, gravity (down) and centrifugal force (outward) combine into
 * a resultant force vector aligned straight down the motorcycle's chassis (`ay ~ 0 g`,
 * `az ~ 1.41 g` at 45 deg). An accelerometer alone reads ~0 deg!
 *
 * OUR 5-STEP SOLUTION (Running @ 100 Hz on Core 1):
 *   1. Bias-corrected IMU inputs (from ImuManager) + NVS mounting zero offset.
 *   2. Anti-vibration LPF inputs (from ImuManager).
 *   3. Moving reference (v > 15 km/h with 3D GPS fix):
 *        yaw_earth = gy * sin(phi_sensor) + gz * cos(phi_sensor)
 *        theta_kin = atan2(v * yaw_earth, 9.80665)
 *   4. Stationary / low-speed reference (v <= 15 km/h):
 *        theta_acc = atan2(ay, az) - roll_mounting_offset
 *   5. Dynamic Complementary Filter @ 100 Hz:
 *        phi = alpha * (phi + gx * dt) + (1 - alpha) * theta_ref
 *      where `alpha` increases dynamically toward 0.995-0.998 during hard braking,
 *      pothole bumps, or temporary GPS loss (tunnels) to prevent angle spikes.
 */
#pragma once

#include "imu_manager.h"
#include "gps_manager.h"
#include <stdint.h>

/**
 * @brief Output metrics calculated on every 100 Hz cycle.
 */
struct LeanState {
    float lean_deg;        // Estimated true lean angle in degrees (-left, +right)
    float peak_left_deg;   // Session max LEFT lean as a POSITIVE magnitude (e.g., 42.5)
    float peak_right_deg;  // Session max RIGHT lean as a POSITIVE magnitude (e.g., 44.0)
    float brake_g;         // Longitudinal braking G (+braking, -acceleration)
    float lat_g;           // Horizontal cornering G (+right turn, -left turn)
    float active_alpha;    // Current complementary filter alpha (useful for Serial debugging)
};

/**
 * @brief Fuses 100 Hz BMI160 readings with 10 Hz NEO-M8N GPS speed to estimate lean angle.
 */
class LeanEstimator {
public:
    LeanEstimator();

    /**
     * @brief Loads the persisted 0-degree mounting offset from ESP32 NVS (`Preferences`).
     */
    void begin();

    /**
     * @brief Advances the sensor fusion filter by one timestep `dtSeconds` (~0.01 s).
     *
     * @param imu       Latest filtered 6-axis reading from ImuManager.
     * @param gps       Latest thread-safe GPS snapshot from GpsManager.
     * @param dtSeconds Exact elapsed seconds since the previous update.
     * @param out       Output struct receiving lean angle, peaks, and G-forces.
     */
    void update(const ImuData& imu, const GpsData& gps, float dtSeconds, LeanState& out);

    /**
     * @brief Calibrates the current upright motorcycle angle as 0.0 deg and saves it to NVS.
     *
     * SAFETY INTERLOCK:
     * Automatically REFUSES to calibrate if the motorcycle is moving (`speed_kmh > 2.0`),
     * preventing accidental screen taps or button presses mid-ride from corrupting 0 deg.
     *
     * @param imu Latest filtered IMU reading (used to measure mounting tilt relative to gravity).
     * @param gps Latest GPS snapshot (used to verify bike is stationary).
     * @return true if calibration succeeded and was saved to NVS; false if blocked by speed lock.
     */
    bool calibrateZeroMounting(const ImuData& imu, const GpsData& gps);

    /**
     * @brief Resets session maximum left and right lean angles back to 0.0 deg.
     */
    void resetPeaks();

    /**
     * @brief Returns the currently active mounting zero offset (degrees).
     */
    float getRollOffsetDeg() const { return _rollOffsetDeg; }

private:
    void loadOffsetFromNvs();
    void saveOffsetToNvs();

    float _leanDeg;            // Current fused lean angle (deg, -left / +right)
    float _rollOffsetDeg;      // Static mounting tilt offset saved in NVS (deg)
    float _peakLeftDeg;        // Session max left lean  (positive deg)
    float _peakRightDeg;       // Session max right lean (positive deg)
    bool  _initialized;        // Seeds initial lean angle on the very first sample
    uint32_t _lastMovingMs;    // Last timestamp when GPS confirmed bike was moving > 15 km/h
};

/**
 * @file lean_estimator.cpp
 * @brief Implementation of the 100 Hz motorcycle lean estimator and NVS zero calibration.
 */
#include "lean_estimator.h"
#include "config.h"

#include <Arduino.h>
#include <Preferences.h>
#include <math.h>

namespace {

// NVS key storing the mounting roll zero offset (max 15 chars in ESP32 Preferences)
constexpr const char* KEY_ROLL_OFFSET = "roll_offset";

// If GPS drops out (e.g., entering a tunnel) within 5 seconds of riding > 15 km/h,
// treat the bike as still moving so we don't snap to the misleading accelerometer!
constexpr uint32_t TUNNEL_GRACE_MS = 5000;

// Helper function to keep any float within [minVal, maxVal]
float clampf(float val, float minVal, float maxVal) {
    if (val < minVal) return minVal;
    if (val > maxVal) return maxVal;
    return val;
}

}  // namespace

// =============================================================================
// CONSTRUCTOR & NVS LOADING
// =============================================================================
LeanEstimator::LeanEstimator()
    : _leanDeg(0.0f),
      _rollOffsetDeg(0.0f),
      _peakLeftDeg(0.0f),
      _peakRightDeg(0.0f),
      _initialized(false),
      _lastMovingMs(0) {}

void LeanEstimator::begin() {
    loadOffsetFromNvs();
}

// =============================================================================
// 100 Hz DYNAMIC COMPLEMENTARY FILTER UPDATE
// =============================================================================
void LeanEstimator::update(const ImuData& imu, const GpsData& gps,
                           float dtSeconds, LeanState& out) {
    // Protect against invalid dt (e.g., first cycle or debugger halt)
    if (dtSeconds <= 0.0f || dtSeconds > 0.25f) {
        dtSeconds = IMU_DT_NOMINAL_S;
    }

    // -------------------------------------------------------------------------
    // STEP 4 (computed first so we can seed initial angle at boot):
    // Static accelerometer roll angle relative to Earth gravity ("bubble level"):
    //   theta_acc = atan2(ay, az) - roll_mounting_offset
    // -------------------------------------------------------------------------
    const float thetaAccDeg = (atan2f(imu.ay, imu.az) * RAD_TO_DEG_F) - _rollOffsetDeg;

    if (!_initialized) {
#if SIMULATE_SENSORS
        // In simulation mode, start cleanly at 0 deg and let kinematic + gyro converge
        _leanDeg = 0.0f;
#else
        _leanDeg = clampf(thetaAccDeg, -MAX_VALID_LEAN_DEG, MAX_VALID_LEAN_DEG);
#endif
        _initialized = true;
    }

    // -------------------------------------------------------------------------
    // STEP 3: 3D Gyroscope Yaw Projection onto Earth's Vertical Axis
    // -------------------------------------------------------------------------
    // Because the IMU is bolted to a leaning motorcycle, its +Z axis tilts with the
    // bike and loses `1 - cos(phi)` of the true turn rate (~30% lost at 45 deg!).
    // Adding back the component sensed on the +Y pitch axis restores 100% of the
    // true horizontal map turn rate:
    //   yaw_earth = gy * sin(phi_sensor) + gz * cos(phi_sensor)
    //
    // Note: we include `_rollOffsetDeg` in `phiSensorRad` so even if the 3D-printed
    // box is mounted 2-3 deg crooked on the tank, the projection stays exact!
    const float phiSensorRad = (_leanDeg + _rollOffsetDeg) * DEG_TO_RAD_F;
    const float gyRadS = imu.gy * DEG_TO_RAD_F;
    const float gzRadS = imu.gz * DEG_TO_RAD_F;
    const float yawEarthRadS = (gyRadS * sinf(phiSensorRad)) + (gzRadS * cosf(phiSensorRad));

    // Kinematic equilibrium lean angle (valid whenever motorcycle moves > 15 km/h):
    //   tan(theta_kin) = (v * yaw_earth) / g   =>   theta_kin = atan2(v * yaw_earth, g)
    const float thetaKinDeg = atan2f(gps.speed_ms * yawEarthRadS, GRAVITY_MSS) * RAD_TO_DEG_F;

    // -------------------------------------------------------------------------
    // STEP 5A: Fast Gyroscope Integration Branch (100 Hz — Instant, No Noise)
    // -------------------------------------------------------------------------
    // Adding `gx * dt` captures rapid flicks into a corner with zero lag.
    // Its only weakness is slow long-term drift, which the reference branch fixes.
    const float gyroPredictedDeg = _leanDeg + (imu.gx * dtSeconds);

    // -------------------------------------------------------------------------
    // STEP 5B: Dynamic Alpha Selection (Reference Mode + Disturbance Rejection)
    // -------------------------------------------------------------------------
    const uint32_t nowMs = millis();
    const float absLongG = fabsf(imu.ax);
    const float accNormG = sqrtf((imu.ax * imu.ax) + (imu.ay * imu.ay) + (imu.az * imu.az));

    const bool gpsMoving = gps.has_3d_fix && (gps.speed_ms > KINEMATIC_MIN_SPEED_MS);
    if (gpsMoving) {
        _lastMovingMs = nowMs;
    }

    float thetaRefDeg = thetaAccDeg;
    float alpha       = COMP_ALPHA_STATIC_NORMAL;

    if (gpsMoving) {
        // --- RIDING MODE (v > 15 km/h with valid 3D GPS fix) ---
        // Use the kinematic GPS + projected yaw reference (immune to centrifugal force!)
        thetaRefDeg = thetaKinDeg;

        // If braking/accelerating hard or cresting a bump, trust gyro more temporarily
        const bool disturbed = (absLongG > DISTURB_LONG_G_THRESHOLD) ||
                               (accNormG < DISTURB_ACC_NORM_LOW_G);
        alpha = disturbed ? COMP_ALPHA_DISTURBED : COMP_ALPHA_KINEMATIC_NORMAL;
    } else if (!gps.has_3d_fix && (_lastMovingMs != 0) &&
               ((nowMs - _lastMovingMs) < TUNNEL_GRACE_MS)) {
        // --- TUNNEL / TEMPORARY GPS LOSS WHILE RIDING ---
        // Do NOT let the stationary accelerometer pull lean toward 0 deg mid-corner!
        // Trust pure gyro integration almost 100% until GPS signal returns.
        thetaRefDeg = gyroPredictedDeg;
        alpha = COMP_ALPHA_NO_GPS_MOVING;
    } else {
        // --- STATIONARY / LOW-SPEED MANEUVERING (v <= 15 km/h) ---
        // Use filtered accelerometer bubble-level reference with bump rejection
        thetaRefDeg = thetaAccDeg;

        const bool disturbed = (absLongG > DISTURB_LONG_G_THRESHOLD) ||
                               (accNormG < DISTURB_ACC_NORM_LOW_G) ||
                               (accNormG > DISTURB_ACC_NORM_HIGH_G);
        alpha = disturbed ? COMP_ALPHA_DISTURBED : COMP_ALPHA_STATIC_NORMAL;
    }

    // Complementary filter blend:
    //   lean_deg = alpha * (fast gyro prediction) + (1 - alpha) * (drift-free reference)
    _leanDeg = (alpha * gyroPredictedDeg) + ((1.0f - alpha) * thetaRefDeg);
    _leanDeg = clampf(_leanDeg, -MAX_VALID_LEAN_DEG, MAX_VALID_LEAN_DEG);

    // -------------------------------------------------------------------------
    // SESSION PEAK TRACKING (Positive magnitudes for Left and Right)
    // -------------------------------------------------------------------------
    if (_leanDeg < 0.0f) {
        const float leftMag = -_leanDeg;
        if (leftMag > _peakLeftDeg) {
            _peakLeftDeg = leftMag;
        }
    } else {
        if (_leanDeg > _peakRightDeg) {
            _peakRightDeg = _leanDeg;
        }
    }

    // -------------------------------------------------------------------------
    // LONGITUDINAL (BRAKE) G AND HORIZONTAL LATERAL (CORNERING) G
    // -------------------------------------------------------------------------
    // Convention:
    //   brake_g = -ax  -> Positive while braking (+0.85 G), negative while accelerating (-0.45 G)
    //   lat_g          -> True horizontal cornering G `(v * yaw_earth) / g` when GPS has 3D fix
    //                     (gives ~1.00 G at 45 deg lean instead of the chassis-aligned ay ~ 0 G!)
    const float brakeG = -imu.ax;
    const float latG   = gps.has_3d_fix
                             ? ((gps.speed_ms * yawEarthRadS) / GRAVITY_MSS)
                             : 0.0f;

    out.lean_deg       = _leanDeg;
    out.peak_left_deg  = _peakLeftDeg;
    out.peak_right_deg = _peakRightDeg;
    out.brake_g        = brakeG;
    out.lat_g          = latG;
    out.active_alpha   = alpha;
}

// =============================================================================
// MOUNTING ZERO CALIBRATION (WITH > 2 km/h SAFETY LOCK)
// =============================================================================
bool LeanEstimator::calibrateZeroMounting(const ImuData& imu, const GpsData& gps) {
    // SAFETY LOCK: Refuse calibration if the motorcycle is moving!
    // (In SIMULATE_SENSORS mode, we allow testing the 0x03 command from the PWA on your desk.)
#if !SIMULATE_SENSORS
    if (gps.has_3d_fix && gps.speed_kmh > ZERO_CAL_MAX_SPEED_KMH) {
        Serial.printf("[LEAN] ZERO 0 deg BLOCKED for safety: speed is %.1f km/h (> %.1f km/h).\n",
                      gps.speed_kmh, ZERO_CAL_MAX_SPEED_KMH);
        return false;
    }
    // Capture the raw static gravity roll angle as the new mounting offset
    _rollOffsetDeg = atan2f(imu.ay, imu.az) * RAD_TO_DEG_F;
#else
    (void)imu;
    (void)gps;
    _rollOffsetDeg = 0.0f;
#endif

    // Immediately align estimated lean to 0.0 deg and persist offset in Flash (NVS)
    _leanDeg = 0.0f;
    saveOffsetToNvs();

    Serial.printf("[LEAN] Mounting 0 deg calibrated & saved to NVS (offset = %.2f deg).\n",
                  _rollOffsetDeg);
    return true;
}

void LeanEstimator::resetPeaks() {
    _peakLeftDeg  = 0.0f;
    _peakRightDeg = 0.0f;
    Serial.println("[LEAN] Session peaks reset to 0.0 deg.");
}

// =============================================================================
// NVS PERSISTENCE HELPERS
// =============================================================================
void LeanEstimator::loadOffsetFromNvs() {
    Preferences prefs;
    if (prefs.begin(NVS_NAMESPACE, true)) {
        _rollOffsetDeg = prefs.getFloat(KEY_ROLL_OFFSET, 0.0f);
        prefs.end();
        Serial.printf("[LEAN] Loaded mounting 0 deg offset from NVS: %.2f deg\n", _rollOffsetDeg);
    }
}

void LeanEstimator::saveOffsetToNvs() {
    Preferences prefs;
    if (prefs.begin(NVS_NAMESPACE, false)) {
        prefs.putFloat(KEY_ROLL_OFFSET, _rollOffsetDeg);
        prefs.end();
    }
}

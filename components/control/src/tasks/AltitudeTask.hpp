#pragma once
#include "BaseTask.hpp"

#include <MS561101BA03.hpp>
#include <SerialLogger.hpp>
#include <RocketModel.hpp>
#include <utils.h>
#include <config.h>
#include <array>
#include <algorithm>

class RocketLogger;

// Barometer noise filtering
// ALTITUDE_FILTER_WINDOW: Size of median filter window for pressure/altitude smoothing
// Smaller = faster response but more noise (1 = no filtering)
// Larger = smoother but more lag (recommended: 3-7)
// At 10Hz sampling: window=5 adds 50ms lag
inline constexpr size_t ALTITUDE_FILTER_MAX_WINDOW = 31;
inline constexpr size_t APOGEE_DETECTOR_MAX_WINDOW = 64;
inline constexpr uint32_t ALTITUDE_FILTER_DEFAULT_WINDOW = 11;
inline constexpr uint32_t APOGEE_DETECTOR_DEFAULT_WINDOW = 25;

// TODO: ApogeeDetectorConfig?
struct AltitudeConfig {
    uint32_t filter_window;
    float max_pressure_rate_pa_per_s;
    uint32_t apogee_window_size;
    float apogee_sample_rate_hz;
    float apogee_trigger_velocity_mps;
    uint8_t apogee_confirmation_windows;
    uint8_t selected_barometer;
};

struct EkfConfig {
    float sigma_acc;
    float sigma_baro;
    float sigma_bias;
    float P0_h;
    float P0_v;
    float P0_bias;
};

/**
 * @brief RTOS-Safe Median Filter using fixed-size arrays.
 */
template <size_t MaxWindowSize>
class FixedMedianFilter {
public:
    FixedMedianFilter() { buffer.fill(0.0f); }

    float update(float newValue, size_t windowSize) {
        buffer[head] = newValue;
        head = (head + 1) % windowSize;
        
        if (count < windowSize) {
            count++;
            return newValue; 
        }

        std::array<float, MaxWindowSize> sorted = buffer;
        std::sort(sorted.begin(), sorted.begin() + windowSize);

        const size_t mid = windowSize / 2;
        if (windowSize % 2 == 0) {
            return (sorted[mid - 1] + sorted[mid]) / 2.0f;
        } else {
            return sorted[mid];
        }
    }
    
    void reset() { count = 0; head = 0; }
    bool isReady(size_t windowSize) const { return count >= windowSize; }
    
private:
    std::array<float, MaxWindowSize> buffer;
    size_t head = 0;
    size_t count = 0;
};

// International Standard Atmosphere (troposphere) constants
// [Temporary hardcoding]
namespace Atmosphere {
    inline constexpr float TEMP_GRADIENT = 0.0065f; // [K/m]
    inline constexpr float AIR_GAS_CONST = 287.05f; // [J/Kg/K]
    inline constexpr float TEMP_REF      = 288.15f; // [K]
    // Exponent of p/p_ref in the hypsometric formula, and its inverse.
    inline constexpr float N             = GRAVITY / (AIR_GAS_CONST * TEMP_GRADIENT); // g/RL
    inline constexpr float N_INV         = (AIR_GAS_CONST * TEMP_GRADIENT) / GRAVITY;
}

inline constexpr float _DEG_TO_RAD = 0.0174532925f;

struct Quaternion {
    float w ;
    float x;
    float y;
    float z;
};

struct SensorCalibration {
    static constexpr int window = 150; // 3s calibration window at 50 Hz
    int n = 0;
    float gyro_samples[3] = {};
    float acc_samples[3] = {};

    void reset() {
        n = 0;
        for (uint8_t i = 0; i < 3; i++) gyro_samples[i] = acc_samples[i] = 0.0f;
    }
};

/**
 * @brief Body-to-world attitude (world z up) integrated from the gyro.
 */
class Attitude { 
public:
    Attitude() : _aligned(false) {
        _q.w = 1.0f;
        _q.x = 0.0f;
        _q.y = 0.0f;
        _q.z = 0.0f;
    }

    /**
    * @brief Pad alignment from an accelerometer reading at rest (reads +g along "up"):
    *        shortest rotation taking that direction onto world +z. 
    */
    void align(float fx, float fy, float fz) {
        const float f_norm = sqrtf(fx * fx + fy * fy + fz * fz);
        const float ax = fx / f_norm;
        const float ay = fy / f_norm;
        const float az = fz / f_norm;

        const float w = 1 + az;
        const float q_norm = sqrtf(w * w + ay * ay + ax * ax);
        
        if (q_norm < 1.0e-6f) { // updside down
            _q.w = 0.0f;
            _q.x = 1.0f;
            _q.y = 0.0f;
            _q.z = 0.0f;
        } else {
            _q.w = w / q_norm;
            _q.x = ay / q_norm;
            _q.y = -ax / q_norm;
            _q.z = 0.0f; 
        }

        _aligned = true;
    }

    void propagate(float wx, float wy, float wz, float dt) {
        wx -= _bx;
        wy -= _by;
        wz -= _bz;

        const float w_norm = sqrtf(wx * wx + wy * wy + wz * wz);

        if (w_norm < 1.0e-9f) return;

        const float half_theta = 0.5f * w_norm * dt;

        const float s = sinf(half_theta);
        const float c = cosf(half_theta);

        const float ux = s * (wx / w_norm);
        const float uy = s * (wy / w_norm);
        const float uz = s * (wz / w_norm);

        Quaternion q;
        q.w = _q.w * c - _q.x * ux - _q.y * uy - _q.z * uz; 
        q.x = _q.x * c + _q.w * ux + _q.y * uz - _q.z * uy;
        q.y = _q.y * c + _q.w * uy + _q.z * ux - _q.x * uz;
        q.z = _q.z * c + _q.w * uz + _q.x * uy - _q.y * ux;

        const float q_norm = sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);

        _q.w = q.w / q_norm;
        _q.x = q.x / q_norm;
        _q.y = q.y / q_norm;
        _q.z = q.z / q_norm;
    }

    float bodyToWorldUp(float x, float y, float z) {
        return 2.0f * (_q.x * _q.z - _q.w * _q.y) * x + 
               2.0f * (_q.y * _q.z + _q.w * _q.x) * y + 
               (1.0f - 2.0f * (_q.x * _q.x + _q.y * _q.y)) * z;
    }

    void setGyroBias(float bx, float by, float bz) {
        _bx = bx;
        _by = by;
        _bz = bz;
    }

    bool isAligned() const { return _aligned; }
    Quaternion getQuat() const { return _q; }
private:
    Quaternion _q;

    float _bx = 0.0f;
    float _by = 0.0f;
    float _bz = 0.0f;

    bool _aligned;
};

// 3-state Extended Kalman Filter
// https://kalman-filter.com 
class ExtKalmanFilter {
public:
    static constexpr float P_MIN          = 1.0e-6f;  // covariance floor
    static constexpr float P_MAX          = 1.0e6f;   // inflation cap
    static constexpr float MAX_DT_S       = 0.2f;     // longest IMU gap predict() integrates
    static constexpr float NIS_GATE       = 10.83f;   // chi-square, 1 DOF, 99.9%
    static constexpr int   INFLATE_AFTER  = 3;        // consecutive rejections before inflation
    static constexpr float INFLATE_FACTOR = 2.0f;     // P *= k per further rejection

    ExtKalmanFilter() {}

    /**
     * @brief Initializes the filter's initial state, covariance and noise.
     *
     *  Until this isn't called, prediction() and update() won't run.
     */
    void init(float h0, float vz0, float b_az0, 
            float p11, float p22, float p33, 
            float sigma_acc, float sigma_baro, float sigma_bias) 
    {
        _acc_var     = sigma_acc * sigma_acc;
        _baro_var    = sigma_baro * sigma_baro;
        _rw_bias_var = sigma_bias * sigma_bias;
        R = _baro_var;

        h    = h0;
        vz   = vz0;
        b_az = b_az0;

        P11 = std::max(p11, P_MIN);
        P22 = std::max(p22, P_MIN);
        P33 = std::max(p33, P_MIN);

        P12 = 0.0f;
        P13 = 0.0f;
        P23 = 0.0f;

        _is_initialized = true;
    }

    /**
     * @return false if the sample was not integrated (non-finite input or dt
     *         outside (0, EKF_MAX_DT]).
     */
    bool predict(float fz, float dt) {
        if (!_is_initialized) return false;

        if (!std::isfinite(fz) || dt <= 0.0f || dt > MAX_DT_S) return false;

        const float az = fz - GRAVITY - b_az;

        /* --- State Jacobians --- */
        const float F12 = dt;
        const float F13 = -0.5f * dt * dt;
        const float F23 = -dt;

        const float B11 = 0.5f * dt * dt;
        const float B21 = dt;
        /* --- --- --- --- --- --- */

        /* --- Process Noise  --- */
        Q11 = B11 * B11 * _acc_var;
        Q12 = B11 * B21 * _acc_var;
        Q22 = B21 * B21 * _acc_var;
        Q33 = _rw_bias_var * dt;
        /* --- --- --- --- --- --- */

        /* --- State Prediction --- */
        h  += vz * dt + 0.5f * az * dt * dt;
        vz += az * dt;

        /* --- State Covariance Prediction --- */
        P11 += 2 * P12 * F12 + 2 * P13 * F13 + 2 * P23 * F12 * F13 + P22 * F12 * F12 + P33 * F13 * F13 + Q11;
        P12 += P13 * F23 + P22 * F12 + P23 * F23 * F12 + P23 * F13 + P33 * F23 * F13 + Q12;
        P13 += P23 * F12 + P33 * F13;
        P22 += 2 * P23 * F23 + P33 * F23 * F23 + Q22;
        P23 += P33 * F23;
        P33 += Q33;

        return true;
    }

    /**
     * @param p    Measured static pressure [Pa]
     * @param gate NIS rejection threshold (chi-square, 1 DOF)
     * @param extraVariance Variance added to the barometer noise for this sample
     *        only [Pa^2], for a known extra error such as the airbrake venting residual.
     * @return true if the measurement was applied, false if it was rejected.
     */
    bool update(float p, float gate, float extraVariance = 0.0f) {
        if (!_is_initialized) return false;

        const float base = pressure_base();
        if (_p_ref <= 0.0f || base <= 0.0f) return false;

        const float m_pressure = pressureModel(base);
        const float H11        = pressureGradient(base);

        /* --- Innovation --- */
        const float y = p - m_pressure;
        /* --- Measurement noise for this sample --- */
        const float Rk = R + ((std::isfinite(extraVariance) && extraVariance > 0.0f) ? extraVariance : 0.0f);
        
        /* --- Innovation Covariance --- */ 
        const float S = P11 * H11 * H11 + Rk;

        if (S <= 0.0f || !std::isfinite(y)) return false; // invalid

        // Normalized Innovation Squared. Outlier rejection technique
        _last_nis = (y * y) / S;

        // Inflate P to avoid gate locking.
        if (_last_nis > gate) {
            if (_consec_rejections < SIZE_MAX) ++_consec_rejections;
            if (_consec_rejections >= INFLATE_AFTER) {
                inflateCovariance(INFLATE_FACTOR);
            }
            return false;
        }
        _consec_rejections = 0;

        /* --- Kalman Gain --- */
        const float G11 = P11 / S * H11;
        const float G21 = P12 / S * H11;
        const float G31 = P13 / S * H11;

        /* --- State Update --- */
        h    = h    + G11 * y;
        vz   = vz   + G21 * y;
        b_az = b_az + G31 * y;
        
        /* --- State Covariance Update (Joseph form) --- */
        const float J11 = 1.0f -G11 * H11;
        const float J21 = -G21 * H11;
        const float J31 = -G31 * H11;
        
        P22 = P11 * J21 * J21 + 2 * P12 * J21 + P22 + G21 * G21 * Rk;
        P23 = (P11 * J31 + P13) * J21 + P12 * J31 + P23 + G21 * G31 * Rk;
        P33 = P11 * J31 * J31 + 2 * P13 * J31 + P33 + G31 * G31 * Rk;
        P13 = (P11 * J31 + P13) * J11 + G11 * G31 * Rk;
        P12 = (P11 * J21 + P12) * J11 + G11 * G21 * Rk;
        P11 = P11 * J11 * J11 + G11 * G11 * Rk;

        return true;
    }

    /**
     * @brief Sets the reference atmosphere used by the pressure observation model.
     *
     * The state altitude `h` is above the launch pad. `altitudeOffsetM` is the
     * pad's altitude above the level where pressure equals `pressureRefPa`:
     * 0 when the reference is the zeroed launchpad pressure, or the launch-site
     * altitude when the reference is sea-level pressure. Until this is called
     * with a positive pressure, update() rejects every measurement.
     */
    void setAtmosphere(float pressureRefPa, float tempRefK, float altitudeOffsetM) {
        _p_ref = pressureRefPa;
        _t_ref = tempRefK;
        _h_off = altitudeOffsetM;
    }

    float getEstimatedAltitude() const { return h; }
    float getEstimatedVelocity() const { return vz; }
    float getEstimatedBias()     const { return b_az; }
    float lastNis()              const { return _last_nis; }

    bool isInitialized() const { return _is_initialized; }
private:
    // State vector
    float h = 0.0f, vz = 0.0f, b_az = 0.0f;

    // Variances
    float _acc_var, _baro_var, _rw_bias_var;

    // Reference atmosphere for the observation model (unset => updates rejected)
    float _p_ref = 0.0f;
    float _t_ref = Atmosphere::TEMP_REF;
    float _h_off = 0.0f;

    // State vector covariance matrix [P]
    float P11, P12, P13, P22, P23, P33;

    // Noise matrices
    float Q11, Q12, Q22, Q33;
    float R;

    size_t _consec_rejections = 0;
    float _last_nis = 0.0f;
    bool _is_initialized = false;

    // Base of the hypsometric power law at the current state:
    // $$ \beta = 1 - \frac{L (h + h_{off})}{T_{ref}} $$
    // It must stay positive (h below ~44 km for T_ref = 288 K).
    float pressure_base() const {
        return 1.0f - Atmosphere::TEMP_GRADIENT * (h + _h_off) / _t_ref;
    }

    // Observation function: expected pressure at the current altitude
    // $$ p(h) = p_{ref} \beta^{n}, \quad n = \frac{g}{R_{air} L} $$
    float pressureModel(float base) const {
        return _p_ref * powf(base, Atmosphere::N);
    }

    // Observation function derivative
    // $$ \frac{dp}{dh} = -\frac{p_{ref}\, n\, L}{T_{ref}} \beta^{n-1} $$
    float pressureGradient(float base) const {
        return -_p_ref * Atmosphere::N * Atmosphere::TEMP_GRADIENT / _t_ref * powf(base, Atmosphere::N - 1.0f);
    }

    // Gate lockout protection
    void inflateCovariance(float k) {
        if (P11 * k > P_MAX || k <= 1.0f) return;
        P11 *= k;
        P12 *= k;
        P13 *= k;
        P22 *= k;
        P23 *= k;
        P33 *= k;
    }
};

/**
 * @brief Estimates vertical velocity from a bounded window of altitude samples.
 *
 * Given timestamped samples $(t_i, h_i)$, the detector fits:
 *
 * $$ h_i = v t_i + b $$
 *
 * by ordinary least squares. The fitted slope $v$ is vertical velocity.
 * Real barometer timestamps are used, so a delayed sample changes the sample
 * interval instead of producing a false velocity estimate.
 *
 */
template <size_t MaxWindowSize>
class OLSApogeeDetector {
public:
    OLSApogeeDetector()
    {
        _altitudeSamplesM.fill(0.0f);
        _sampleTimestampsMs.fill(0);
    }

    // The caller supplies RuntimeConfig-validated values before the first sample.
    void configure(size_t windowSize, float apogeeTriggerVelocityMps,
                   uint8_t confirmationWindows)
    {
        _activeWindowSize = windowSize;
        _apogeeTriggerVelocityMps = apogeeTriggerVelocityMps;
        _confirmationWindows = confirmationWindows;
        reset();
    }

    void update(float altitudeM, uint32_t timestampMs)
    {
        const size_t windowSize = _activeWindowSize;

        // `_nextWriteIndex` always points to the oldest element after a full
        // circular buffer wraps.  Iterating from it restores chronological order.
        _altitudeSamplesM[_nextWriteIndex] = altitudeM;
        _sampleTimestampsMs[_nextWriteIndex] = timestampMs;
        _nextWriteIndex = (_nextWriteIndex + 1) % windowSize;
        if (_sampleCount < windowSize) ++_sampleCount;

        // A partially filled regression window has a changing response; do not
        // use it for apogee decisions. Until then the fit state is the newest
        // sample (velocity stays 0).
        if (_sampleCount < windowSize) {
            _fitAltitudeM = altitudeM;
            _fitTimestampMs = timestampMs;
            return;
        }

        const uint32_t oldestTimestampMs = _sampleTimestampsMs[_nextWriteIndex];
        float sumTimeS = 0.0f;
        float sumAltitudeM = 0.0f;
        float sumTimeSquaredS2 = 0.0f;
        float sumTimeAltitudeMS = 0.0f;

        for (size_t sampleOffset = 0; sampleOffset < windowSize; ++sampleOffset) {
            const size_t sampleIndex = (_nextWriteIndex + sampleOffset) % windowSize;
            // Unsigned subtraction also handles millis() wrap for this short window.
            const float timeSinceOldestS = static_cast<float>(
                _sampleTimestampsMs[sampleIndex] - oldestTimestampMs) / 1000.0f;
            const float sampleAltitudeM = _altitudeSamplesM[sampleIndex];

            sumTimeS += timeSinceOldestS;
            sumAltitudeM += sampleAltitudeM;
            sumTimeSquaredS2 += timeSinceOldestS * timeSinceOldestS;
            sumTimeAltitudeMS += timeSinceOldestS * sampleAltitudeM;
        }

        // Least-squares slope of altitude over time:
        //
        // $$ v = \frac{N\sum(t_i h_i) - \sum t_i \sum h_i}{N\sum(t_i^2) - (\sum t_i)^2} $$
        //
        // `timeSinceOldestS` is seconds and altitude is metres, so v is m/s.
        const float slopeDenominator =
            (windowSize * sumTimeSquaredS2) - (sumTimeS * sumTimeS);
        if (slopeDenominator > 0.000001f) {
            _estimatedVelocityMps =
                ((windowSize * sumTimeAltitudeMS) - (sumTimeS * sumAltitudeM)) /
                slopeDenominator;

            // The fitted line at the window centroid: the altitude at the
            // same instant the slope describes.
            _fitAltitudeM = sumAltitudeM / static_cast<float>(windowSize);
            _fitTimestampMs = oldestTimestampMs +
                static_cast<uint32_t>(1000.0f * sumTimeS / static_cast<float>(windowSize) + 0.5f);

            // Require consecutive descending OLS fits to reject a one-window
            // noise excursion. The configured threshold remains the definition
            // of a descending fit (normally a small negative velocity).
            if (_estimatedVelocityMps <= _apogeeTriggerVelocityMps) {
                if (_consecutiveDescendingFits < _confirmationWindows) {
                    ++_consecutiveDescendingFits;
                }
            } else {
                _consecutiveDescendingFits = 0;
            }
        }
    }

    bool isRising() const
    {
        // Remain safely "rising" until enough descending fits confirm apogee.
        return _sampleCount < _activeWindowSize ||
               _consecutiveDescendingFits < _confirmationWindows;
    }

    float getVelocity() const { return _estimatedVelocityMps; }
    /** Altitude of the fitted line at the window centroid, the instant getVelocity() refers to. */
    float getFitAltitude() const { return _fitAltitudeM; }
    /** Timestamp of the window centroid, ms. */
    uint32_t getFitTimestamp() const { return _fitTimestampMs; }
    bool isReady() const { return _sampleCount >= _activeWindowSize; }
    void reset()
    {
        _nextWriteIndex = 0;
        _sampleCount = 0;
        _consecutiveDescendingFits = 0;
        _estimatedVelocityMps = 0.0f;
        _fitAltitudeM = 0.0f;
        _fitTimestampMs = 0;
    }

private:
    std::array<float, MaxWindowSize> _altitudeSamplesM;
    std::array<uint32_t, MaxWindowSize> _sampleTimestampsMs;
    size_t _nextWriteIndex = 0;
    size_t _sampleCount = 0;
    size_t _activeWindowSize = MaxWindowSize;
    float _apogeeTriggerVelocityMps = -0.5f;
    uint8_t _confirmationWindows = 3;
    uint8_t _consecutiveDescendingFits = 0;
    float _estimatedVelocityMps = 0.0f;
    float _fitAltitudeM = 0.0f;
    uint32_t _fitTimestampMs = 0;
};

/**
 * @brief Task responsible for reading pressure, filtering, and calculating AGL altitude.
 */
class AltitudeTask : public BaseTask
{
public:
    /**
     * Parses the embedded airbrake venting table here, at boot, so a bad CSV
     * shows up in the boot log and the parse runs on the large main-task stack
     * instead of the altitude task's.
     */
    AltitudeTask(std::shared_ptr<RocketModel> rocketModel,
                 std::shared_ptr<RocketLogger> logger);

    void taskFunction() override;

    /**
     * @brief Clears filter/detector state so a restart without a power cycle
     *        (HIL runs, ground tests) does not inherit the previous run's state.
     */
    void onTaskStart() override;

    ~AltitudeTask() override
    {
        stop();
    }
 
private:
    std::shared_ptr<RocketModel> _rocketModel;
    std::shared_ptr<RocketLogger> _logger;

    float _max_altitude_read;
    bool _launched = false;
    size_t _consec_launch_detected = 0;

    // RTOS-Safe Filters
    FixedMedianFilter<ALTITUDE_FILTER_MAX_WINDOW> pressureFilter;
    ExtKalmanFilter _ekf;
    Attitude _attitude;
    SensorCalibration _clb;
    
    // OLS Apogee Detector: 
    // Window, sample rate, and trigger velocity come from RuntimeConfig.
    // We could switch the -0.5 to something positive like 1.0/2.0 to try triggering 
    // it before the apogee, but we should be carefull at the end of the motor burnout, 
    // as there is a strong drag force (which should be covered by the RuntimeConfig apogee lockout)
    OLSApogeeDetector<APOGEE_DETECTOR_MAX_WINDOW> apogeeDetector;

    // Atmospheric Constants
    static constexpr float TEMP_GRADIENT = Atmosphere::TEMP_GRADIENT; // [K/m]
    static constexpr float TEMP_REF      = Atmosphere::TEMP_REF;      // [K]

    // Precomputed inverse exponent for the altitude formula
    static constexpr float N_INV = Atmosphere::N_INV;

    /**
     * @brief Calculates altitude using the hypsometric formula.
     */
    float calculateAltitude(float pressure, float pressureRef);

    /**
     * @brief Updates the trend buffer and evaluates if the rocket is still rising.
     */
    void updateRisingTrend(float currentAltitude, uint32_t timestamp);
};

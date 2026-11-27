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


class ExtKalmanFilter {
public:
    ExtKalmanFilter(float h0, float vz0, float b_az0) {}

    void predict(float fz, float dt) {
        float az = fz - 9.80665f - b_az;

        /* --- State Jacobians --- */
        F12 = dt;
        F13 = -0.5f * dt * dt;
        F23 = -dt;

        B11 = 0.5f * dt * dt;
        B21 = dt;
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
    }

    void update(float p, float gate) {
        const float m_alt = model_altitude();
        const float H11   = hdot();

        /* --- Innovation --- */
        const float y = p - m_alt;
        
        /* --- Innovation Covariance --- */
        const float S = P11 * H11 * H11 + R;

        const float nis = (y * y) / S;

        // Normalized Innovation Squared. Outlier rejection technique
        if (nis > gate) return; // TODO: add rejection count & P inflation. 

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
        
        P22 = P11 * J21 * J21 + 2 * P12 * J21 + P22 + G21 * G21 * R;
        P23 = (P11 * J31 + P13) * J21 + P12 * J31 + P23 + G21 * G31 * R;
        P33 = P11 * J31 * J31 + 2 * P13 * J31 + P33 + G31 * G31 * R;
        P13 = (P11 * J31 + P13) * J11 + G11 * G31 * R;
        P12 = (P11 * J21 + P12) * J11 + G11 * G21 * R;
        P11 = P11 * J11 * J11 + G11 * G11 * R;
    }
private:
    // State vector
    float h, vz, b_az;

    // Variances
    float _acc_var, _baro_var, _rw_bias_var;

    // State vector Jacobians [F], [B]
    float F12, F13, F23;
    float B11, B21;

    // State vector covariance matrix [P]
    float P11, P12, P13, P22, P23, P33;

    // Noise matrices
    float Q11, Q12, Q22, Q33;
    float R;

    // Observation function
    float model_altitude() const;
    
    // Observation function derivative 
    float hdot() const;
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
        // use it for apogee decisions.
        if (_sampleCount < windowSize) return;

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
    bool isReady() const { return _sampleCount >= _activeWindowSize; }
    void reset()
    {
        _nextWriteIndex = 0;
        _sampleCount = 0;
        _consecutiveDescendingFits = 0;
        _estimatedVelocityMps = 0.0f;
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
};

/**
 * @brief Task responsible for reading pressure, filtering, and calculating AGL altitude.
 */
class AltitudeTask : public BaseTask
{
public:
    AltitudeTask(std::shared_ptr<RocketModel> rocketModel,
                 std::shared_ptr<RocketLogger> logger)
        : BaseTask("AltitudeTask"),
          _rocketModel(rocketModel),
          _logger(logger),
          _max_altitude_read(-1000.0f)
    {
    }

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
    
    // RTOS-Safe Filters
    FixedMedianFilter<ALTITUDE_FILTER_MAX_WINDOW> pressureFilter;
    
    // OLS Apogee Detector: 
    // Window, sample rate, and trigger velocity come from RuntimeConfig.
    // We could switch the -0.5 to something positive like 1.0/2.0 to try triggering 
    // it before the apogee, but we should be carefull at the end of the motor burnout, 
    // as there is a strong drag force (which should be covered by the RuntimeConfig apogee lockout)
    OLSApogeeDetector<APOGEE_DETECTOR_MAX_WINDOW> apogeeDetector;

    // Atmospheric Constants
    static constexpr float TEMP_GRADIENT = 0.0065f; // [K/m]
    static constexpr float AIR_GAS_CONST = 287.05f; // [J/Kg/K]
    static constexpr float TEMP_REF      = 288.15f; // [K]
    
    // Precomputed inverse exponent for the altitude formula
    static constexpr float N_INV = (AIR_GAS_CONST * TEMP_GRADIENT) / GRAVITY;

    /**
     * @brief Calculates altitude using the hypsometric formula.
     */
    float calculateAltitude(float pressure, float pressureRef);

    /**
     * @brief Updates the trend buffer and evaluates if the rocket is still rising.
     */
    void updateRisingTrend(float currentAltitude, uint32_t timestamp);
};

#include "AltitudeTask.hpp"
#include <cmath>
#include <config.h>
#include <SerialLogger.hpp>
#include "RuntimeConfig.hpp"
#include "RocketLogger.hpp"
#include "AltitudeData.hpp"
#include "airbrakes/AeroTableCsv.hpp"
#include "airbrakes/BaroVentingCompensation.hpp"
#include "sdkconfig.h"

#ifdef CONFIG_AIRBRAKES_BARO_VENTING_COMPENSATION
static constexpr bool BARO_VENTING_COMPENSATION_ENABLED = true;
#else
static constexpr bool BARO_VENTING_COMPENSATION_ENABLED = false;
#endif

static constexpr uint32_t ALTITUDE_LOG_PERIOD_MS = 500;
static constexpr uint32_t ALTITUDE_DIAGNOSTIC_PERIOD_MS = 5000;
static constexpr uint32_t UNUSUAL_BAROMETER_DT_MS = 75;
// Flight-recorder diagnostic rate: log every processed altitude sample by default.
// Increase this value to reduce flash/SPI load without changing estimator behavior.
static constexpr uint32_t ALTITUDE_LOG_INTERVAL_SAMPLES = 1;
static_assert(ALTITUDE_LOG_INTERVAL_SAMPLES > 0);
// The venting correction leaves an error on each barometer sample: the venting
// varies from sample to sample around the table value, and the brake lags the
// command. While the brakes are open the EKF treats the sample as this much
// less precise: sigma = VENTING_RESIDUAL_REL_SIGMA * deltaP_hat, added in quadrature to
// sigma_baro. Without it the EKF rejects those samples, inflates its covariance
// (bias included) and snaps back, so the velocity jumps by several m/s whenever
// the brakes move fast or open wide.
static constexpr float VENTING_RESIDUAL_REL_SIGMA = 0.25f;

AltitudeTask::AltitudeTask(std::shared_ptr<RocketModel> rocketModel,
                           std::shared_ptr<RocketLogger> logger)
    : BaseTask("AltitudeTask"),
      _rocketModel(rocketModel),
      _logger(logger),
      _max_altitude_read(-1000.0f)
{
    if (BARO_VENTING_COMPENSATION_ENABLED) {
        const OpeningMachTableLoad &venting = embeddedBaroVentingTable();
        if (!venting.ok) {
            LOG_ERROR("AltitudeTask", "Airbrake venting table invalid, barometer will not be compensated: %s",
                      venting.error);
        }
    }
}

void AltitudeTask::taskFunction()
{
    LOG_INFO("AltitudeTask", "Starting Altitude task pipeline...");

    uint32_t lastTimestamp = 0;
    uint32_t altitudeLogSampleCounter = 0;
    RuntimeConfig runtimeConfig = runtime_config_get_flight_snapshot();
    TickType_t taskPeriod = pdMS_TO_TICKS(static_cast<uint32_t>(1000.0f / runtimeConfig.altitude.apogee_sample_rate_hz));
    TickType_t lastWakeTime = xTaskGetTickCount();
    apogeeDetector.configure(runtimeConfig.altitude.apogee_window_size,
                             runtimeConfig.altitude.apogee_trigger_velocity_mps,
                             runtimeConfig.altitude.apogee_confirmation_windows);
    
    // Baseline for the slew rate limiter
    float lastValidPressure = -1.0f;
    uint32_t lastImuTimestamp = 0;

    // Airbrake venting compensation: the CFD deltaP table, or nullptr when the
    // compensation is disabled in menuconfig or the embedded table is invalid
    // (the pre-launch checklist blocks ready-for-launch in the latter case).
    const OpeningMachTable *ventingTable = nullptr;
    if (BARO_VENTING_COMPENSATION_ENABLED) {
        const OpeningMachTableLoad &venting = embeddedBaroVentingTable();
        if (venting.ok) {
            ventingTable = &venting.table;
            LOG_INFO("AltitudeTask", "Airbrake venting compensation active (%u openings x %u Mach)",
                     static_cast<unsigned>(venting.table.opening_count),
                     static_cast<unsigned>(venting.table.mach_count));
        } else {
            LOG_ERROR("AltitudeTask", "Airbrake venting compensation disabled, table invalid: %s", venting.error);
            if (_logger) _logger->logError("AltitudeTask", venting.error);
        }
    } else {
        LOG_WARNING("AltitudeTask", "Airbrake venting compensation disabled in menuconfig");
    }
    // Altitude of the previous sample, for the speed of sound of the Mach estimate.
    float lastAltitudeAglM = 0.0f;

    while (running)
    {
        esp_task_wdt_reset();
        if(!running) break;

        if (runtime_config_get_flight_revision() != runtimeConfig.config_revision) {
            const RuntimeConfig updatedConfig = runtime_config_get_flight_snapshot();
            const bool filterChanged =
                updatedConfig.altitude.filter_window != runtimeConfig.altitude.filter_window;
            const bool barometerChanged =
                updatedConfig.altitude.selected_barometer != runtimeConfig.altitude.selected_barometer;
            const bool detectorChanged = filterChanged || barometerChanged ||
                updatedConfig.altitude.apogee_window_size != runtimeConfig.altitude.apogee_window_size ||
                updatedConfig.altitude.apogee_trigger_velocity_mps != runtimeConfig.altitude.apogee_trigger_velocity_mps ||
                updatedConfig.altitude.apogee_confirmation_windows != runtimeConfig.altitude.apogee_confirmation_windows ||
                updatedConfig.mission.sea_level_pressure_hpa != runtimeConfig.mission.sea_level_pressure_hpa ||
                updatedConfig.mission.launch_site_altitude_m != runtimeConfig.mission.launch_site_altitude_m;
            const bool periodChanged =
                updatedConfig.altitude.apogee_sample_rate_hz != runtimeConfig.altitude.apogee_sample_rate_hz;

            const bool atmosphereChanged =
                updatedConfig.mission.sea_level_pressure_hpa != runtimeConfig.mission.sea_level_pressure_hpa ||
                updatedConfig.mission.launch_site_altitude_m != runtimeConfig.mission.launch_site_altitude_m;

            const bool ekfChanged = 
                updatedConfig.kalman.sigma_acc != runtimeConfig.kalman.sigma_acc ||
                updatedConfig.kalman.sigma_baro != runtimeConfig.kalman.sigma_baro ||
                updatedConfig.kalman.sigma_bias != runtimeConfig.kalman.sigma_bias ||
                updatedConfig.kalman.P0_h != runtimeConfig.kalman.P0_h ||
                updatedConfig.kalman.P0_v != runtimeConfig.kalman.P0_v ||
                updatedConfig.kalman.P0_bias != runtimeConfig.kalman.P0_bias;

            runtimeConfig = updatedConfig;
            if (filterChanged || barometerChanged) pressureFilter.reset();
            // New sensor or reference: re-initialize the EKF from the next barometer sample
            if (barometerChanged || atmosphereChanged || ekfChanged) _ekf = ExtKalmanFilter{};
            if (barometerChanged) {
                lastTimestamp = 0;
                lastValidPressure = -1.0f;
            }
            if (detectorChanged) {
                apogeeDetector.configure(runtimeConfig.altitude.apogee_window_size,
                                         runtimeConfig.altitude.apogee_trigger_velocity_mps,
                                         runtimeConfig.altitude.apogee_confirmation_windows);
                _max_altitude_read = -1000.0f;
            }
            if (periodChanged) {
                taskPeriod = pdMS_TO_TICKS(static_cast<uint32_t>(1000.0f / runtimeConfig.altitude.apogee_sample_rate_hz));
                lastWakeTime = xTaskGetTickCount();
            }
            LOG_INFO("AltitudeTask", "Applied RuntimeConfig revision %lu",
                     static_cast<unsigned long>(runtimeConfig.config_revision));
        }

        const bool useEkf = _ekf.isInitialized() && _attitude.isAligned();

        IMUData imuData;
        if (_rocketModel->getBNO055Data(imuData) == SensorReadStatus::OK && imuData.timestamp != lastImuTimestamp) {
            const float dt = lastImuTimestamp != 0 ? static_cast<float>(imuData.timestamp - lastImuTimestamp) * 1.0e-3f : 0.0f;
            lastImuTimestamp = imuData.timestamp;

            const float ax = imuData.acceleration_x;
            const float ay = imuData.acceleration_y;
            const float az = imuData.acceleration_z;

            const float wx = imuData.angular_velocity_x * _DEG_TO_RAD;
            const float wy = imuData.angular_velocity_y * _DEG_TO_RAD;
            const float wz = imuData.angular_velocity_z * _DEG_TO_RAD;            

            _attitude.propagate(wx, wy, wz, dt);

            if (!_launched) {
                const float f_norm = sqrtf(ax * ax + ay * ay + az * az);
                // Under 1g acceleration and < 0.1 rad/s rotations
                const bool still = fabsf(f_norm - GRAVITY) < 1.0f && sqrtf(wx * wx + wy * wy + wz * wz) < 0.1f;

                // Gyro & Accelerometer biases calculations
                // Fixed window (3 s at 50 Hz)
                if (still) {
                    _clb.gyro_samples[0] += wx;
                    _clb.gyro_samples[1] += wy;
                    _clb.gyro_samples[2] += wz;

                    _clb.acc_samples[0] += ax;
                    _clb.acc_samples[1] += ay;
                    _clb.acc_samples[2] += az;

                    if (++_clb.n == _clb.window) {
                        const float inv = 1.0f / SensorCalibration::window;
                        const float fx = _clb.acc_samples[0] * inv;
                        const float fy = _clb.acc_samples[1] * inv;
                        const float fz = _clb.acc_samples[2] * inv;

                        _attitude.setGyroBias(_clb.gyro_samples[0] * inv, _clb.gyro_samples[1] * inv, _clb.gyro_samples[2] * inv);
                        _attitude.align(fx, fy, fz);

                        _clb.reset();
                    }
                } else {
                    _clb.reset();
                }

                if (f_norm - GRAVITY > runtimeConfig.flight.liftoff_accel_threshold_mps2) {
                    if (++_consec_launch_detected >= 3) _launched = true;
                } else {
                    _consec_launch_detected = 0;
                }
            }

            if (dt > 0.0f && useEkf) {
                _ekf.predict(_attitude.bodyToWorldUp(ax, ay, az), dt);
            } 
        }

        PressureSensorData baroData;
        SensorReadStatus baro_status = runtimeConfig.altitude.selected_barometer == 1
            ? _rocketModel->getMS561101BA03Data_1(baroData)
            : _rocketModel->getMS561101BA03Data_2(baroData);
        // Reject identical simulated packets
        if ((baro_status != SensorReadStatus::OK) || baroData.pressure <= 0.0f || baroData.timestamp == lastTimestamp) {
            vTaskDelayUntil(&lastWakeTime, taskPeriod);
            continue;
        }
        
        // Remove the airbrake venting disturbance before any estimator sees the
        // sample: P_corrected = P_meas - deltaP_hat(M_hat, opening)
        float ventingDpPa = 0.0f;
        if (ventingTable != nullptr) {
            const float openingPct = std::clamp(_rocketModel->getCommand().getAirbrakes(), 0.0f, 1.0f) * 100.0f;
            if (openingPct > 0.0f && (useEkf || apogeeDetector.isReady())) {
                const float vzForMach = useEkf ? _ekf.getEstimatedVelocity() : apogeeDetector.getVelocity();
                const float hAglForMach = useEkf ? _ekf.getEstimatedAltitude() : lastAltitudeAglM;
                const float mach = estimateMach(vzForMach, hAglForMach + runtimeConfig.mission.launch_site_altitude_m);
                ventingDpPa = estimateBaroVentingDpPa(*ventingTable, openingPct, mach);
            }
        }
        const float compensatedPressure = baroData.pressure - ventingDpPa;

        // --- EKF update: once per NEW barometer sample, with the venting-compensated pressure ---
        // (the duplicate check above guarantees this sample has not been fused yet;
        {
            float pRef, hOff;
            if (_rocketModel->isBarometerZeroed()) {
                pRef = _rocketModel->getLaunchpadBasePressure();
                hOff = 0.0f;
            } else {
                pRef = runtimeConfig.mission.sea_level_pressure_hpa * 100.0f;
                hOff = runtimeConfig.mission.launch_site_altitude_m;
            }
            // Same temperature reference as calculateAltitude()
            const float tRef = _rocketModel->isTemperatureZeroed()
                ? _rocketModel->getLaunchpadBaseTemperature() : TEMP_REF;

            if (!_ekf.isInitialized()) {
                // Lazy init: seed h from this sample so the first innovation is ~0
                _ekf.setAtmosphere(pRef, tRef, hOff);
                _ekf.init(calculateAltitude(compensatedPressure, pRef) - hOff, 0.0f, 0.0f,
                          runtimeConfig.kalman.P0_h, runtimeConfig.kalman.P0_v, runtimeConfig.kalman.P0_bias,
                          runtimeConfig.kalman.sigma_acc, runtimeConfig.kalman.sigma_baro, runtimeConfig.kalman.sigma_bias);
                LOG_INFO("AltitudeTask", "EKF initialized: h0=%.2f m pRef=%.1f Pa tRef=%.2f K", _ekf.getEstimatedAltitude(), pRef, tRef);
            } else if (useEkf) {
                const float ventingSigmaPa = VENTING_RESIDUAL_REL_SIGMA * ventingDpPa;
                _ekf.update(compensatedPressure, ExtKalmanFilter::NIS_GATE, ventingSigmaPa * ventingSigmaPa);
            }
        }

        const uint32_t sampleDtMs = lastTimestamp == 0 ? 0 : baroData.timestamp - lastTimestamp;
        lastTimestamp = baroData.timestamp;
        float rawPressure = compensatedPressure;

        // Clamp by elapsed time so a delayed SPI sample retains its legitimate pressure change.
        if (lastValidPressure < 0.0f) {
            lastValidPressure = rawPressure;
        } else {
            float deltaP = rawPressure - lastValidPressure;
            const float maxDeltaPa = runtimeConfig.altitude.max_pressure_rate_pa_per_s *
                                     (static_cast<float>(sampleDtMs) / 1000.0f);
            if (deltaP > maxDeltaPa) {
                rawPressure = lastValidPressure + maxDeltaPa;
            } else if (deltaP < -maxDeltaPa) {
                rawPressure = lastValidPressure - maxDeltaPa;
            }
            lastValidPressure = rawPressure;
        }
        
        // Median Filter (removes isolated outliers)
        float filteredPressure = pressureFilter.update(rawPressure, runtimeConfig.altitude.filter_window);

        if (!pressureFilter.isReady(runtimeConfig.altitude.filter_window)) {
            vTaskDelayUntil(&lastWakeTime, taskPeriod);
            continue;
        }
        
        // Altitude Calculation
        float currentAltitude = 0.0f;
        if (_rocketModel->isBarometerZeroed()) {
            currentAltitude = calculateAltitude(filteredPressure, _rocketModel->getLaunchpadBasePressure());
        } else {
            const float seaLevelPressurePa = runtimeConfig.mission.sea_level_pressure_hpa * 100.0f;
            currentAltitude = calculateAltitude(filteredPressure, seaLevelPressurePa) - runtimeConfig.mission.launch_site_altitude_m;
        }

        lastAltitudeAglM = currentAltitude;

        // Apogee & Trend Detection
        updateRisingTrend(currentAltitude, baroData.timestamp);
        
        if (currentAltitude > _max_altitude_read) {
            _max_altitude_read = currentAltitude;
        }

        // Update Model: publish the EKF state once per barometer sample 
        const float olsVelocity = apogeeDetector.getVelocity();
        const float publishedAltitude = useEkf ? _ekf.getEstimatedAltitude() : currentAltitude;
        float currentVelocity = useEkf ? _ekf.getEstimatedVelocity() : olsVelocity;

        _rocketModel->setCurrentHeight(publishedAltitude);
        _rocketModel->setFilteredPressure(filteredPressure);
        _rocketModel->setHeightGainSpeed(currentVelocity, baroData.timestamp);

        // A time-consistent (altitude, velocity) pair for the airbrake apogee
        // predictor. The EKF state is the current one, so both values describe
        // this barometer sample. The OLS fallback pairs the slope with the fitted
        // altitude at the window centroid, the instant that slope describes.
        RocketModel::VerticalFitState fitState;
        if (useEkf) {
            fitState.altitude_m = publishedAltitude;
            fitState.vertical_velocity_mps = currentVelocity;
            fitState.fit_timestamp_ms = baroData.timestamp;
        } else {
            fitState.altitude_m = apogeeDetector.getFitAltitude();
            fitState.vertical_velocity_mps = olsVelocity;
            fitState.fit_timestamp_ms = apogeeDetector.getFitTimestamp();
        }
        fitState.sample_timestamp_ms = baroData.timestamp;
        _rocketModel->setVerticalFitState(fitState);

        // Preserve the exact data consumed by the apogee detector so flight
        // analysis can compare raw pressure with the filtered estimator input.
        if (_logger && ++altitudeLogSampleCounter >= ALTITUDE_LOG_INTERVAL_SAMPLES) {
            altitudeLogSampleCounter = 0;
            _logger->logSensorData(AltitudeData{
                filteredPressure,
                currentAltitude,
                olsVelocity,
                apogeeDetector.isReady(),
                apogeeDetector.isRising(),
                baroData.timestamp,
                ventingDpPa,
            });
        }

        LOG_EVERY_MS(ALTITUDE_LOG_PERIOD_MS, INFO, "AltitudeTask", "Alt: %0.2f m | Vz: %0.2f m/s | Max: %0.2f m",
                     currentAltitude, olsVelocity, _max_altitude_read);
        // EKF vs OLS
        LOG_EVERY_MS(ALTITUDE_LOG_PERIOD_MS, INFO, "AltitudeTask",
                     "EKF h=%0.2f m v=%0.2f m/s b=%0.3f m/s^2 nis=%0.2f fz=%0.2f | OLS h=%0.2f v=%0.2f",
                     _ekf.getEstimatedAltitude(), _ekf.getEstimatedVelocity(), _ekf.getEstimatedBias(),
                     _ekf.lastNis(), _attitude.bodyToWorldUp(imuData.acceleration_x, imuData.acceleration_y, imuData.acceleration_z), currentAltitude, olsVelocity);

        const uint32_t sampleAgeMs = Utils::millis() - baroData.timestamp;
        LOG_EVERY_MS(ALTITUDE_DIAGNOSTIC_PERIOD_MS, INFO, "AltitudeTask", "Baro timing: dt=%lu ms age=%lu ms Vz=%0.2f m/s%s",
                     static_cast<unsigned long>(sampleDtMs),
                     static_cast<unsigned long>(sampleAgeMs),
                     currentVelocity,
                     sampleDtMs > UNUSUAL_BAROMETER_DT_MS ? " (delayed)" : "");

        vTaskDelayUntil(&lastWakeTime, taskPeriod);
    }
}

void AltitudeTask::onTaskStart()
{
    // Clear state left over from a previous run so a HIL/ground-test restart
    // (no power cycle) doesn't inherit filter state from the last flight.
    pressureFilter.reset();
    apogeeDetector.reset();
    _ekf = ExtKalmanFilter{};   // re-initialized lazily
    _attitude = Attitude{};
    _launched = false;
    _consec_launch_detected = 0;
    _max_altitude_read = -1000.0f;
    LOG_INFO("AltitudeTask", "State reset for new run");
}

float AltitudeTask::calculateAltitude(float pressure, float pressureRef)
{
    if (pressureRef <= 0.0f || pressure <= 0.0f) return 0.0f;
    
    float tempRef = TEMP_REF;
    if (_rocketModel->isTemperatureZeroed()) {
        tempRef = _rocketModel->getLaunchpadBaseTemperature();
    }

    return (tempRef / TEMP_GRADIENT) * (1.0f - powf(pressure / pressureRef, N_INV));
}

void AltitudeTask::updateRisingTrend(float currentAltitude, uint32_t timestamp)
{
    apogeeDetector.update(currentAltitude, timestamp);
    _rocketModel->setIsRising(apogeeDetector.isRising());
}

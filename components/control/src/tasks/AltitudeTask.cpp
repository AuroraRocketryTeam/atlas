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

static constexpr uint32_t ALTITUDE_LOG_PERIOD_MS = 5000;
static constexpr uint32_t ALTITUDE_DIAGNOSTIC_PERIOD_MS = 5000;
static constexpr uint32_t UNUSUAL_BAROMETER_DT_MS = 75;
// Flight-recorder diagnostic rate: log every processed altitude sample by default.
// Increase this value to reduce flash/SPI load without changing estimator behavior.
static constexpr uint32_t ALTITUDE_LOG_INTERVAL_SAMPLES = 1;
static_assert(ALTITUDE_LOG_INTERVAL_SAMPLES > 0);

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

            runtimeConfig = updatedConfig;
            if (filterChanged || barometerChanged) pressureFilter.reset();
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

        PressureSensorData baroData;
        SensorReadStatus baro_status = runtimeConfig.altitude.selected_barometer == 1
            ? _rocketModel->getMS561101BA03Data_1(baroData)
            : _rocketModel->getMS561101BA03Data_2(baroData);
        // Reject identical simulated packets
        if ((baro_status != SensorReadStatus::OK) || baroData.pressure <= 0.0f || baroData.timestamp == lastTimestamp) {
            vTaskDelayUntil(&lastWakeTime, taskPeriod);
            continue;
        }
        
        const uint32_t sampleDtMs = lastTimestamp == 0 ? 0 : baroData.timestamp - lastTimestamp;
        lastTimestamp = baroData.timestamp;
        float rawPressure = baroData.pressure;

        // Remove the airbrake venting disturbance before the slew limiter and the
        // median filter see the sample: P_corrected = P_meas - deltaP_hat(M_hat, opening).
        // The opening is the commanded one (the servo position is not measured) and
        // the Mach comes from the previous OLS fit, |vz| over the ISA speed of sound.
        float ventingDpPa = 0.0f;
        if (ventingTable != nullptr) {
            const float openingPct = std::clamp(_rocketModel->getCommand().getAirbrakes(), 0.0f, 1.0f) * 100.0f;
            if (openingPct > 0.0f && apogeeDetector.isReady()) {
                const float mach = estimateMach(apogeeDetector.getVelocity(),
                                                lastAltitudeAglM + runtimeConfig.mission.launch_site_altitude_m);
                ventingDpPa = estimateBaroVentingDpPa(*ventingTable, openingPct, mach);
                rawPressure -= ventingDpPa;
            }
        }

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

        // Update Model
        _rocketModel->setFilteredPressure(filteredPressure);
        _rocketModel->setCurrentHeight(currentAltitude);
        
        float currentVelocity = apogeeDetector.getVelocity();

        _rocketModel->setHeightGainSpeed(currentVelocity, baroData.timestamp);

        // Same fit, as a time-consistent (altitude, velocity) pair for the
        // airbrake apogee predictor.
        RocketModel::VerticalFitState fitState;
        fitState.altitude_m = apogeeDetector.getFitAltitude();
        fitState.vertical_velocity_mps = currentVelocity;
        fitState.fit_timestamp_ms = apogeeDetector.getFitTimestamp();
        fitState.sample_timestamp_ms = baroData.timestamp;
        _rocketModel->setVerticalFitState(fitState);

        // Preserve the exact data consumed by the apogee detector so flight
        // analysis can compare raw pressure with the filtered estimator input.
        if (_logger && ++altitudeLogSampleCounter >= ALTITUDE_LOG_INTERVAL_SAMPLES) {
            altitudeLogSampleCounter = 0;
            _logger->logSensorData(AltitudeData{
                filteredPressure,
                currentAltitude,
                currentVelocity,
                apogeeDetector.isReady(),
                apogeeDetector.isRising(),
                baroData.timestamp,
                ventingDpPa,
            });
        }

        LOG_EVERY_MS(ALTITUDE_LOG_PERIOD_MS, INFO, "AltitudeTask", "Alt: %0.2f m | Vz: %0.2f m/s | Max: %0.2f m",
                     currentAltitude, currentVelocity, _max_altitude_read);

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

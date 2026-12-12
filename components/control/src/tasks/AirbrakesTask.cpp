#include "AirbrakesTask.hpp"
#include "AirbrakesData.hpp"
#include "RuntimeConfig.hpp"
#include <SerialLogger.hpp>
#include <cstdint>
#include <utils.h>
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/projdefs.h"
#include <cstdio>
#include "FlightState.hpp"
#include "airbrakes/AeroTableCsv.hpp"
#include "airbrakes/AirbrakesController.hpp"

static const char* TAG = "Airbrakes";

// Control-command rate, fixed by the controller (its integrator step).
static constexpr uint32_t TASK_PERIOD_MS = AirbrakesController::kControlPeriodMs;

// The vertical velocity is published by AltitudeTask with every barometer
// sample (~25 Hz), if it stops changing for this long the estimate is not
// trustworthy, so the brakes are driven closed until it resumes.
static constexpr uint32_t VELOCITY_STALE_MS = 1000;

// Log one AIRBRAKES record every N control cycles (10 Hz at 50 ms)
static constexpr uint32_t LOG_INTERVAL_CYCLES = 2;

// Warn once if the control law eats most of the control period.
static constexpr uint32_t COMPUTE_WARNING_US = 40000;

// Puts the Cd-table load result in the flight log as a system event, so the
// flash record shows whether the predictive controller could run.
void logCdTableStatus(RocketLogger &logger, const AeroTableLoad &aero)
{
    if (!aero.ok) {
        logger.logError(TAG, aero.error);
        return;
    }
    char message[96];
    std::snprintf(message, sizeof(message), "Cd table loaded: %u openings x %u Mach%s",
                    static_cast<unsigned>(aero.table.opening_count), static_cast<unsigned>(aero.table.mach_count),
                    aero.monotonic ? "" : " (Cd not monotonic in opening)");
    logger.logInfo(TAG, message);
}

AirbrakesTask::AirbrakesTask(std::shared_ptr<RocketModel> rocketModel,
                             std::shared_ptr<RocketLogger> logger, IStateMachine* fsm)
    : BaseTask("AirbrakesTask"),
      _rocketModel(rocketModel),
      _logger(logger),
      _fsm(fsm)
{

    // Parse the embedded Cd table at boot (tasks are constructed once by
    // TaskManager), so a bad CSV shows up in the boot log
    const AeroTableLoad &aero = embeddedAeroTable();
    if (aero.ok) {
        LOG_INFO(TAG, "Cd table loaded: %u openings x %u Mach breakpoints%s",
                 static_cast<unsigned>(aero.table.opening_count), static_cast<unsigned>(aero.table.mach_count),
                 aero.monotonic ? "" : " (warning: Cd decreases with opening somewhere)");
    } else {
        LOG_ERROR(TAG, "Cd table invalid, airbrakes will stay closed: %s", aero.error);
    }
    // Boot events wait in RAM and are written at the start of the flight file.
    if (_logger) logCdTableStatus(*_logger, aero);
}

void AirbrakesTask::airbrakesCommand(float deployment)
{
    _rocketModel->setAirbrakesCommand(deployment);
}

void AirbrakesTask::calibrate()
{
    airbrakesCommand(1.0f);
    vTaskDelay(pdMS_TO_TICKS(1000));
    airbrakesCommand(0.0f);
    vTaskDelay(pdMS_TO_TICKS(1000));
    // need to delay because the servo command isn't blocking
}

void AirbrakesTask::onTaskStart()
{
#ifdef CONFIG_TELEMETRY_LINK_E220
    // TODO: dynamic checks.
    LOG_ERROR(TAG, "servo pins belong to the E220 link in this build, airbrakes are not actuated");
#else
    if (!_rocketModel->startAirbrakes())
    {
        LOG_ERROR(TAG, "servo start failed, airbrakes are not actuated");
    }
#endif
}

void AirbrakesTask::onTaskStop()
{
    airbrakesCommand(0.0f);
    LOG_INFO(TAG, "airbrakes task stopped, commanding closed (stack free: %lu bytes)",
             static_cast<unsigned long>(uxTaskGetStackHighWaterMark(nullptr)));
}

void AirbrakesTask::airbrakes_ctl_law() {
    const AeroTableLoad &aeroTable = embeddedAeroTable();
    if (_logger) logCdTableStatus(*_logger, aeroTable);

    if (!aeroTable.ok)
    {
        // Without the Cd table the control law has nothing to run on: hold the
        // brakes closed and only keep the watchdog fed until the FSM stops us.
        airbrakesCommand(0.0f);
        if (_logger) _logger->logError(TAG, "airbrakes disabled for this flight, brakes held closed");
        LOG_ERROR(TAG, "Cd table invalid, airbrakes disabled for this flight");
        while (running)
        {
            esp_task_wdt_reset();
            vTaskDelay(pdMS_TO_TICKS(TASK_PERIOD_MS));
        }
        return;
    }

    AirbrakesController controller;
    {
        // Scoped so the full RuntimeConfig copy does not stay on the stack.
        const RuntimeConfig runtimeConfig = runtime_config_get_flight_snapshot();
        const AirbrakesConfig &cfg = runtimeConfig.airbrakes;
        AirbrakesController::Params predictor{};
        predictor.opening_altitude_m = cfg.opening_altitude_m;
        predictor.target_apogee_m = cfg.target_apogee_m;
        predictor.launch_site_altitude_m = runtimeConfig.mission.launch_site_altitude_m;
        predictor.dry_mass_kg = cfg.dry_mass_kg;
        predictor.reference_area_m2 = cfg.reference_area_m2;
        predictor.prediction_dt_s = cfg.prediction_dt_s;
        predictor.prediction_max_steps = cfg.prediction_max_steps;
        predictor.aero = &aeroTable.table;
        controller.setParams(predictor);
        LOG_INFO(TAG, "PID law: target %.1f m AGL, gate %.1f m AGL",
                 static_cast<double>(predictor.target_apogee_m),
                 static_cast<double>(predictor.opening_altitude_m));
    }

    // Published every cycle for HIL comparison against the simulated truth.
    const AirbrakesController::Params &activeParams = controller.params();
    AirbrakesTelemetry telemetry{};
    telemetry.target_apogee_m = activeParams.target_apogee_m;
    telemetry.opening_altitude_m = activeParams.opening_altitude_m;
    telemetry.dry_mass_kg = activeParams.dry_mass_kg;
    telemetry.reference_area_m2 = activeParams.reference_area_m2;
    telemetry.launch_site_altitude_m = activeParams.launch_site_altitude_m;
    telemetry.prediction_dt_s = activeParams.prediction_dt_s;
    telemetry.prediction_max_steps = activeParams.prediction_max_steps;

    const TickType_t taskPeriod = pdMS_TO_TICKS(TASK_PERIOD_MS);
    TickType_t lastWakeTime = xTaskGetTickCount();
    TickType_t lastControlTime = lastWakeTime;

    bool openingAltitudeReached = false;
    bool computeWarningIssued = false;
    uint32_t logCycleCounter = 0;

    // The task also runs through APOGEE, only so that the apogee
    // transition does not wait for it to stop, once the FSM has left
    // BALLISTIC_FLIGHT the brakes stay closed
    bool holdClosed = false;

    while (running)
    {
        esp_task_wdt_reset();

        if (!holdClosed && _fsm->getCurrentState() != RocketState::BALLISTIC_FLIGHT)
        {
            holdClosed = true;
            airbrakesCommand(0.0f);
            LOG_INFO(TAG, "left BALLISTIC_FLIGHT, airbrakes held closed");
            if (_logger) _logger->logInfo(TAG, "left BALLISTIC_FLIGHT, airbrakes held closed");
        }
        if (holdClosed)
        {
            airbrakesCommand(0.0f);
            vTaskDelay(pdMS_TO_TICKS(TASK_PERIOD_MS));
            continue;
        }

        const TickType_t controlTime = xTaskGetTickCount();
        const TickType_t elapsedTicks = controlTime - lastControlTime;
        lastControlTime = controlTime;

        /* ===== READ MODEL ===== */
        const RocketModel::VerticalFitState fit = _rocketModel->getVerticalFitState();
        const float altitude = fit.altitude_m;
        const float verticalVelocity = fit.vertical_velocity_mps;
        const uint32_t velocityTimestamp = fit.sample_timestamp_ms;

        /* ===== OPENING-ALTITUDE GATE ===== */
        // Nothing is computed or commanded until the opening altitude is
        // first reached (Euroc Rules: 1500m)
        if (!openingAltitudeReached)
        {
            const float latestAltitude = _rocketModel->getCurrentHeight();
            if (!(latestAltitude >= controller.params().opening_altitude_m))
            {
                vTaskDelayUntil(&lastWakeTime, taskPeriod);
                continue;
            }
            openingAltitudeReached = true;
            LOG_INFO(TAG, "opening altitude reached (%.1f m AGL), predictive control active",
                     static_cast<double>(latestAltitude));
        }

        // Same freshness rule as RocketFSM: judge the newest sample in the fit by its own age.
        const bool velocityFresh = velocityTimestamp != 0 &&
                                   Utils::millis() - velocityTimestamp <= VELOCITY_STALE_MS;

        /* ===== CONTROL LAW ===== */
        AirbrakesController::Outputs out{};
        uint32_t computeUs = 0;
        if (velocityFresh)
        {
            const int64_t start = esp_timer_get_time();
            out = controller.computeCommand({altitude, verticalVelocity});
            computeUs = static_cast<uint32_t>(esp_timer_get_time() - start);
        }
        else
        {
            controller.reset();
        }

        if (computeUs > COMPUTE_WARNING_US && !computeWarningIssued)
        {
            computeWarningIssued = true;
            LOG_WARNING(TAG, "control law took %lu us of the %lu ms period",
                        static_cast<unsigned long>(computeUs), static_cast<unsigned long>(TASK_PERIOD_MS));
        }

        // Opening breakpoints are percent of full travel, so the command is a
        // direct scale of the control-law output.
        const float deployment = out.armed ? out.opening_pct / 100.0f : 0.0f;

        /* ===== WRITE COMMAND AND ACTUATE ===== */
        LOG_INFO(TAG, "AirBrakes commanded %f", deployment);
        airbrakesCommand(deployment);

        /* ===== PUBLISH AND LOG ===== */
        AirbrakesData record;
        record.altitude_m = altitude;
        record.vertical_velocity_mps = verticalVelocity;
        record.mach = out.mach;
        record.deployment = deployment;
        record.cd_cmd = out.cd_cmd;
        record.predicted_apogee_m = out.predicted_apogee_m;
        record.time_to_apogee_s = out.time_to_apogee_s;
        record.compute_us = computeUs;
        record.armed = out.armed;
        record.velocity_fresh = velocityFresh;
        record.timestamp = Utils::millis();

        ++telemetry.cycle;
        // The instant the controller's (altitude, velocity) state refers to.
        telemetry.velocity_timestamp_ms = fit.fit_timestamp_ms;
        telemetry.record = record;
        _rocketModel->setAirbrakesTelemetry(telemetry);

        if (_logger && ++logCycleCounter >= LOG_INTERVAL_CYCLES)
        {
            logCycleCounter = 0;
            _logger->logSensorData(record);
        }

        // Re-anchor after a missed period so vTaskDelayUntil() cannot run catch-up
        // iterations back-to-back and spam identical control commands.
        if (elapsedTicks >= taskPeriod * 2) {
            lastWakeTime = controlTime;
        }
        vTaskDelayUntil(&lastWakeTime, taskPeriod);
    }
}

void AirbrakesTask::taskFunction() {
    switch (_fsm->getCurrentState()) {
        case RocketState::CALIBRATING:
            calibrate();
            break;
        default:
            airbrakes_ctl_law();
    }
}

#include "TelemetryTask.hpp"
#include "esp_system.h"
#include <cstdio>
#include <utils.h>
#include "RuntimeConfig.hpp"

static constexpr uint32_t TELEMETRY_SENSOR_LOG_PERIOD_MS = 5000;

constexpr float TROPOSPHERE_HEIGHT = 11000.f; // Troposphere height [m]
constexpr float a = 0.0065f;                  // Troposphere temperature gradient [deg/m]
constexpr float R = 287.05f;                  // Air gas constant [J/Kg/K]
#define n (GRAVITY / (R * a))
#define nInv ((R * a) / GRAVITY)

namespace {
std::atomic_bool s_loraAvailable{false};
std::atomic_uint32_t s_loraSuccessfulMessages{0};
std::atomic_uint32_t s_loraFailedMessages{0};
std::atomic_uint32_t s_loraLastSuccessMs{0};
}

float relAltitude_tele(float pressure, float pressureRef = 101325.0f,
                       float temperatureRef = 288.15f)
{
    return temperatureRef / a * (1 - powf(pressure / pressureRef, nInv));
}


TelemetryTask::TelemetryTask(std::shared_ptr<RocketModel> rocketModel,
                             IStateMachine* fsm)
    : BaseTask("TelemetryTask"),
      _rocketModel(rocketModel),
      _fsm(fsm),
      _lastTransmitTime(0),
      _lastAckCommandId(0),
      _messagesCreated(0),
      _transmitErrors(0)
{
    LOG_INFO("Telemetry", "Telemetry packet size: %d bytes", sizeof(TelemetryPacket));
}

void TelemetryTask::onTaskStart()
{
    LOG_INFO("Telemetry", "Task started with stack: %u bytes", config.stackSize);
    LOG_INFO("Telemetry", "LoRa transmitter: %s", _loraTransmitter ? "OK" : "NULL");
    _lastTransmitTime = Utils::millis();
    s_loraAvailable.store(_loraTransmitter != nullptr, std::memory_order_release);
    s_loraSuccessfulMessages.store(0, std::memory_order_relaxed);
    s_loraFailedMessages.store(0, std::memory_order_relaxed);
    s_loraLastSuccessMs.store(0, std::memory_order_relaxed);
}

void TelemetryTask::setLoRaTransmitter(std::shared_ptr<TelemetryLink> transmitter)
{
    _loraTransmitter = std::move(transmitter);
    s_loraAvailable.store(_loraTransmitter != nullptr, std::memory_order_release);
}

void TelemetryTask::onTaskStop()
{
    LOG_INFO("Telemetry", "Task stopped - Stats: messages=%lu, errors=%lu",
             _messagesCreated, _transmitErrors);
}

void TelemetryTask::taskFunction()
{
    RuntimeConfig runtimeConfig = runtime_config_get_flight_snapshot();
    uint32_t transmitIntervalMs = runtimeConfig.telemetry.period_ms;
    uint32_t pollingIntervalMs = transmitIntervalMs / 10 < 10
        ? 10
        : transmitIntervalMs / 10;
    TickType_t pollingPeriod = pdMS_TO_TICKS(pollingIntervalMs);
    TickType_t lastWakeTime = xTaskGetTickCount();
    LOG_INFO("Telemetry", "RuntimeConfig telemetry period: %lu ms", static_cast<unsigned long>(transmitIntervalMs));

    while (running)
    {
        esp_task_wdt_reset();

        // Check early for fast exit
        if (!running)
            break;

        if (runtime_config_get_flight_revision() != runtimeConfig.config_revision) {
            const RuntimeConfig updatedConfig = runtime_config_get_flight_snapshot();
            if (updatedConfig.telemetry.period_ms != transmitIntervalMs) {
                transmitIntervalMs = updatedConfig.telemetry.period_ms;
                pollingIntervalMs = transmitIntervalMs / 10 < 10
                    ? 10
                    : transmitIntervalMs / 10;
                pollingPeriod = pdMS_TO_TICKS(pollingIntervalMs);
                lastWakeTime = xTaskGetTickCount();
                LOG_INFO("Telemetry", "Applied RuntimeConfig telemetry period: %lu ms",
                         static_cast<unsigned long>(transmitIntervalMs));
            }
            runtimeConfig = updatedConfig;
        }

        uint32_t now = Utils::millis();

        // Check if it's time to transmit
        if (now - _lastTransmitTime >= transmitIntervalMs)
        {
            _lastTransmitTime = now;

            // Read what the last transmission brought back before building the
            // packet, so a command is acknowledged within the same cycle.
            if (_loraTransmitter && running)
                pollLoRaRx();

            // Collect sensor data into binary packet
            TelemetryPacket packet;
            if (collectSensorData(packet) && running)
            {
                // Convert packet to byte array
                std::vector<uint8_t> message(sizeof(TelemetryPacket));
                memcpy(message.data(), &packet, sizeof(TelemetryPacket));

                // LOG_DEBUG("Telemetry", "Packet size: %d bytes", message.size());
                ++_messagesCreated;

                // Transmit via LoRa
                if (_loraTransmitter && running)
                {
                    auto result = _loraTransmitter->transmit(message);
                    if (result.isOk())
                    {
                        s_loraSuccessfulMessages.fetch_add(1, std::memory_order_relaxed);
                        s_loraLastSuccessMs.store(now, std::memory_order_release);
                        LOG_EVERY_MS(5000, INFO, "Telemetry", "Packet %lu transmitted via LoRa", _messagesCreated);
                    }
                    else
                    {
                        _transmitErrors++;
                        s_loraFailedMessages.fetch_add(1, std::memory_order_relaxed);
                        LOG_WARNING("Telemetry", "LoRa transmit failed: %s", result.getDescription().c_str());
                    }
                }
                else
                {
                    LOG_EVERY_MS(10000, WARNING, "Telemetry", "LoRa transmitter not available, skipping LoRa transmission");
                }
            }
        }

        const LoRaTelemetryStatus lora = getLoRaStatus();
        LOG_EVERY_MS(5000, INFO, "Telemetry",
                     "Stats: msgs=%lu, errors=%lu, lora_ok=%lu, lora_fail=%lu, heap=%u",
                     _messagesCreated, _transmitErrors,
                     lora.successful_messages, lora.failed_messages, esp_get_free_heap_size());

        // Wake ten times per transmit interval (minimum 10 ms) so shutdown
        // reacts promptly without adding the preceding work time to the schedule.
        vTaskDelayUntil(&lastWakeTime, pollingPeriod);
    }
}

bool TelemetryTask::collectSensorData(TelemetryPacket &packet)
{
    if (!_rocketModel)
    {
        return false;
    }

    try
    {
        // Initialize packet to zeros
        memset(&packet, 0, sizeof(TelemetryPacket));

        // Add timestamp and validity
        packet.timestamp = Utils::millis();
        packet.dataValid = true;
        packet.flight_phase = _fsm ? static_cast<uint8_t>(_fsm->getCurrentState()) : 0;
        packet.last_ack_command_id = _lastAckCommandId;
        _lastAckCommandId = 0;

        IMUData outBnoData;
        SensorReadStatus bnoStatus = _rocketModel->getBNO055Data(outBnoData);
        if (bnoStatus == SensorReadStatus::OK) {
            packet.imu.accel_x = outBnoData.acceleration_x;
            packet.imu.accel_y = outBnoData.acceleration_y;
            packet.imu.accel_z = outBnoData.acceleration_z;
            packet.imu.orientation_x = outBnoData.orientation_x;
            packet.imu.orientation_y = outBnoData.orientation_y;
            packet.imu.orientation_z = outBnoData.orientation_z;
            packet.imu.linear_accel_x = outBnoData.linear_acceleration_x;
            packet.imu.linear_accel_y = outBnoData.linear_acceleration_y;
            packet.imu.linear_accel_z = outBnoData.linear_acceleration_z;
            packet.imu.gyro_x = outBnoData.angular_velocity_x;
            packet.imu.gyro_y = outBnoData.angular_velocity_y;
            packet.imu.gyro_z = outBnoData.angular_velocity_z;
            packet.imu.calib_sys = outBnoData.calibration_sys;
            packet.imu.calib_gyro = outBnoData.calibration_gyro;
            packet.imu.calib_accel = outBnoData.calibration_accel;
            packet.imu.calib_mag = outBnoData.calibration_mag;
        }

        PressureSensorData outMs56Data1;
        SensorReadStatus baro1Status = _rocketModel->getMS561101BA03Data_1(outMs56Data1);
        if (baro1Status == SensorReadStatus::OK) {
            packet.baro1.pressure = outMs56Data1.pressure;
            packet.baro1.temperature = outMs56Data1.temperature;
            packet.baro_altitude = relAltitude_tele(outMs56Data1.pressure,
                                                    _rocketModel->getLaunchpadBasePressure(),
                                                    runtime_config_get_flight_snapshot().launch_site_temperature_c + 273.15f);
        }

        PressureSensorData outMs56Data2;
        SensorReadStatus baro2Status = _rocketModel->getMS561101BA03Data_2(outMs56Data2);
        if (baro2Status == SensorReadStatus::OK) {
            packet.baro2.pressure = outMs56Data2.pressure;
            packet.baro2.temperature = outMs56Data2.temperature;
        }

        GPSData gpsData;
        SensorReadStatus gpsStatus = _rocketModel->getGPSData(gpsData);
        if (gpsStatus == SensorReadStatus::OK) {
            packet.gps.latitude = gpsData.latitude;
            packet.gps.longitude = gpsData.longitude;
            packet.gps.altitude = gpsData.altitude;
        }

        packet.velocity = _rocketModel->getHeightGainSpeed();

        // Single periodic readout of everything this packet carries. A sensor
        // that failed to read is reported as "n/a" rather than as a zeroed value.
        logSensorValues(packet, bnoStatus, baro1Status, baro2Status, gpsStatus);
    }
    catch (const std::exception &e)
    {
        LOG_ERROR("Telemetry", "Exception collecting data: %s", e.what());
        return false;
    }

    return true;
}

void TelemetryTask::logSensorValues(const TelemetryPacket &packet,
                                    SensorReadStatus imuStatus,
                                    SensorReadStatus baro1Status,
                                    SensorReadStatus baro2Status,
                                    SensorReadStatus gpsStatus) const
{
    const bool imuOk = imuStatus == SensorReadStatus::OK;
    const bool baro1Ok = baro1Status == SensorReadStatus::OK;
    const bool baro2Ok = baro2Status == SensorReadStatus::OK;
    const bool gpsOk = gpsStatus == SensorReadStatus::OK;

    char imuText[160] = "n/a";
    char baro1Text[64] = "n/a";
    char baro2Text[64] = "n/a";
    char gpsText[64] = "n/a";

    if (imuOk) {
        snprintf(imuText, sizeof(imuText),
                 "a=%.2f/%.2f/%.2f att=%.1f/%.1f/%.1f lin=%.2f/%.2f/%.2f gyro=%.1f/%.1f/%.1f deg/s calib=%u%u%u%u",
                 packet.imu.accel_x, packet.imu.accel_y, packet.imu.accel_z,
                 packet.imu.orientation_x, packet.imu.orientation_y, packet.imu.orientation_z,
                 packet.imu.linear_accel_x, packet.imu.linear_accel_y, packet.imu.linear_accel_z,
                 packet.imu.gyro_x, packet.imu.gyro_y, packet.imu.gyro_z,
                 packet.imu.calib_sys, packet.imu.calib_gyro, packet.imu.calib_accel, packet.imu.calib_mag);
    }
    if (baro1Ok) {
        snprintf(baro1Text, sizeof(baro1Text), "%.1fPa %.2fC alt=%.2fm",
                 packet.baro1.pressure, packet.baro1.temperature, packet.baro_altitude);
    }
    if (baro2Ok) {
        snprintf(baro2Text, sizeof(baro2Text), "%.1fPa %.2fC",
                 packet.baro2.pressure, packet.baro2.temperature);
    }
    if (gpsOk) {
        snprintf(gpsText, sizeof(gpsText), "%.6f,%.6f %.2fm",
                 packet.gps.latitude, packet.gps.longitude, packet.gps.altitude);
    }

    LOG_EVERY_MS(TELEMETRY_SENSOR_LOG_PERIOD_MS, INFO, "Telemetry",
                 "Sensors | IMU %s | Baro1 %s | Baro2 %s | GPS %s | v=%.2fm/s",
                 imuText, baro1Text, baro2Text, gpsText, packet.velocity);
}

void TelemetryTask::pollLoRaRx()
{
    // LOG_DEBUG("Telemetry", "Polling LoRa RX for commands");
    CommandPacket cmd;
    while (_loraTransmitter->receive(&cmd))
    {
        LOG_INFO("Telemetry", "Command received: 0x%02X", cmd.command_id);
        _lastAckCommandId = cmd.command_id;
        handleCommand(static_cast<CommandId>(cmd.command_id));
    }
}

void TelemetryTask::handleCommand(CommandId id)
{
    if (!_fsm) return;

    switch (id)
    {
        case CommandId::PING:
            LOG_INFO("Telemetry", "PING received from ground station");
            break;
        case CommandId::ABORT:
            LOG_WARNING("Telemetry", "ABORT command received! Sending event");
            _fsm->sendEvent(FSMEvent::EMERGENCY_ABORT);
            break;
        case CommandId::EMERG_CHUTE_OPEN:
            LOG_WARNING("Telemetry", "EMERG_CHUTE_OPEN command received! Forcing transition to APOGEE");
            _fsm->forceTransition(RocketState::APOGEE);
            break;
        default:
            LOG_WARNING("Telemetry", "Unknown command id: 0x%02X", id);
            break;
    }
}

void TelemetryTask::getStats(uint32_t &messages, uint32_t &errors) const
{
    messages = _messagesCreated;
    errors = _transmitErrors;
}

LoRaTelemetryStatus TelemetryTask::getLoRaStatus()
{
    return {
        s_loraAvailable.load(std::memory_order_acquire),
        s_loraSuccessfulMessages.load(std::memory_order_relaxed),
        s_loraFailedMessages.load(std::memory_order_relaxed),
        s_loraLastSuccessMs.load(std::memory_order_acquire),
    };
}

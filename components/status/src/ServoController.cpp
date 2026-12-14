#include "ServoController.hpp"
#include "SerialLogger.hpp"
#include "driver/ledc.h"
#include <cstdint>
#include <driver/gpio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

static constexpr ledc_mode_t      LEDC_MODE             = LEDC_LOW_SPEED_MODE;
static constexpr ledc_timer_bit_t SERVO_DUTY_RESOLUTION = LEDC_TIMER_14_BIT;
// Time between power supply and first pulse
static constexpr uint32_t         POWER_SETTLE_MS       = 300;
// Rate limiter update period, one servo PWM period at 100 Hz
static constexpr uint64_t         RAMP_PERIOD_US        = 10000;

ServoController::ServoController(gpio_num_t signalPin, ledc_timer_t timer, ledc_channel_t channel,
                                 uint32_t closedUs, uint32_t openUs, float maxRatePerSec,
                                 gpio_num_t powerPin, uint32_t servo_freq)
    : _signalPin(signalPin), _timer(timer), _channel(channel), _powerPin(powerPin), _started(false), _freq(servo_freq), 
      _closed_us(closedUs), _open_us(openUs), _target(0.0f), _current(0.0f), _maxRate(maxRatePerSec), _lastUpdateUs(0), _rampTimer(nullptr)
{}

bool ServoController::start()
{
    if (_started) return true;

    if (_powerPin != GPIO_NUM_NC) {
        // Highest drive strength
        gpio_reset_pin(_powerPin);
        gpio_set_level(_powerPin, 1);
        gpio_set_direction(_powerPin, GPIO_MODE_OUTPUT);
        gpio_set_drive_capability(_powerPin, GPIO_DRIVE_CAP_3);
        vTaskDelay(pdMS_TO_TICKS(POWER_SETTLE_MS));
    }

    ledc_timer_config_t timerConfig = {};
    timerConfig.speed_mode      = LEDC_MODE;
    timerConfig.duty_resolution = SERVO_DUTY_RESOLUTION;
    timerConfig.timer_num       = _timer;
    timerConfig.freq_hz         = _freq;
    timerConfig.clk_cfg         = LEDC_AUTO_CLK;
    esp_err_t err = ledc_timer_config(&timerConfig);
    if (err != ESP_OK) {
        LOG_ERROR("Servo", "LEDC timer config failed: %s", esp_err_to_name(err));
        if (_powerPin != GPIO_NUM_NC) gpio_reset_pin(_powerPin);
        return false;
    }

    ledc_channel_config_t channelConfig = {};
    channelConfig.gpio_num   = _signalPin;
    channelConfig.speed_mode = LEDC_MODE;
    channelConfig.channel    = _channel;
    channelConfig.intr_type  = LEDC_INTR_DISABLE;
    channelConfig.timer_sel  = _timer;
    channelConfig.duty       = 0;
    channelConfig.hpoint     = 0;
    err = ledc_channel_config(&channelConfig);
    if (err != ESP_OK) {
        LOG_ERROR("Servo", "LEDC channel config failed: %s", esp_err_to_name(err));
        if (_powerPin != GPIO_NUM_NC) gpio_reset_pin(_powerPin);
        return false;
    }

    _started = true;
    _current = _target;
    writeMicroseconds(_closed_us + _current * (_open_us - _closed_us));
    _lastUpdateUs = esp_timer_get_time();

    esp_timer_create_args_t rampArgs = {};
    rampArgs.callback = &rampTimerCallback;
    rampArgs.arg      = this;
    rampArgs.name     = "servo_ramp";
    err = esp_timer_create(&rampArgs, &_rampTimer);
    if (err != ESP_OK) {
        LOG_ERROR("Servo", "ESP timer create failed: %s", esp_err_to_name(err));
        if (_powerPin != GPIO_NUM_NC) gpio_reset_pin(_powerPin);
        ledc_stop(LEDC_MODE, _channel, 0);
        _started = false;
        return false;
    }

    err = esp_timer_start_periodic(_rampTimer, RAMP_PERIOD_US);
    if (err != ESP_OK) {
        LOG_ERROR("Servo", "ESP timer start failed: %s", esp_err_to_name(err));
        esp_timer_delete(_rampTimer);
        _rampTimer = nullptr;
        if (_powerPin != GPIO_NUM_NC) gpio_reset_pin(_powerPin);
        ledc_stop(LEDC_MODE, _channel, 0);
        _started = false;
        return false;
    }

    LOG_INFO("Servo", "Servo started at freq %lu", _freq);
    return true;
}

void ServoController::writeMicroseconds(uint32_t pulseUs)
{
    if (!_started) return;

    const uint64_t fullScale = 1ULL << SERVO_DUTY_RESOLUTION;
    const uint32_t duty = static_cast<uint32_t>(pulseUs * fullScale * _freq / 1000000ULL);
    // Consider changing hpoint throughout the various PWMs if we want to reduce power spikes.
    // TODO: single point of configuration hpoint configuration. 
    // ledc_set_duty_and_update(LEDC_MODE, _channel, duty, 0U); Doesn't work.
    ledc_set_duty(LEDC_MODE, _channel, duty);
    ledc_update_duty(LEDC_MODE, _channel);
}

void ServoController::stop()
{
    if (!_started) return;

    if (_rampTimer != nullptr) {
        esp_timer_stop(_rampTimer);
        esp_timer_delete(_rampTimer);
        _rampTimer = nullptr;
    }

    ledc_stop(LEDC_MODE, _channel, 0);
    gpio_reset_pin(_signalPin);
    if (_powerPin != GPIO_NUM_NC) gpio_reset_pin(_powerPin);
    _started = false;
}

bool ServoController::setFrequency(uint32_t new_freq) {
    ledc_timer_config_t timerConfig = {};
    timerConfig.speed_mode      = LEDC_MODE;
    timerConfig.duty_resolution = SERVO_DUTY_RESOLUTION;
    timerConfig.timer_num       = _timer;
    timerConfig.freq_hz         = new_freq;
    timerConfig.clk_cfg         = LEDC_AUTO_CLK;
    esp_err_t err = ledc_timer_config(&timerConfig);
    if (err != ESP_OK) {
        LOG_ERROR("Servo", "LEDC timer config failed: %s", esp_err_to_name(err));
        if (_powerPin != GPIO_NUM_NC) gpio_reset_pin(_powerPin);
        return false;
    }
    _freq = new_freq;
    return true;
}

/**
    * @brief Clamp the requested deployment and store it as the ramp target.
    * @param deployment 0.0f fully closed, 1.0f fully open.
    */
void ServoController::command(float deployment)
{
    if (deployment < 0.0f || deployment > 1.0f) {
        LOG_WARNING("Servo", "Commanded impossible deployment %f!", deployment);
    };

    float clamped = deployment;
    if (clamped < 0.0f) clamped = 0.0f;
    if (clamped > 1.0f) clamped = 1.0f;
    _target = clamped;
}

void ServoController::setMaxRate(float ratePerSec) {
    if (ratePerSec <= 0.0f) {
        LOG_WARNING("Servo", "Ignored invalid max rate %f", ratePerSec);
        return;
    }
    _maxRate = ratePerSec;
}

void ServoController::rampTimerCallback(void* arg) {
    ServoController* servoController = static_cast<ServoController*>(arg);
    servoController->updateRamp();
}

void ServoController::updateRamp() {
    int64_t now;
    float deltaTime;
    const float target = _target;
    const float rate   = _maxRate;
    float maxStep;
    float diff;

    now = esp_timer_get_time();
        
    if(_current == target) {
        _lastUpdateUs = now;
        return;
    }

    deltaTime = (now - _lastUpdateUs) / 1000000.0F;
    _lastUpdateUs = now;

    maxStep = rate * deltaTime;

    diff = target - _current;

    if (diff > maxStep) _current += maxStep;
    else if (diff < -maxStep) _current -= maxStep;
    else _current = target;

    writeMicroseconds(_closed_us + _current * (_open_us - _closed_us));
}

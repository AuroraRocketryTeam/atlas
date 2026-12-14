#pragma once
#include "IAirbrakesActuator.hpp"
#include "soc/gpio_num.h"
#include "esp_timer.h"
#include <driver/ledc.h>
#include <cstdint>
#include <atomic>

class ServoController : public IAirbrakesActuator
{
public:
    /**
     * @brief Construct the controller
     * @param signalPin GPIO for control signalk
     * @param timer LEDC timer reserved for the servo
     * @param channel LEDC channel reserved for the servo
     * @param powerPin GPIO held high as power source, GPIO_NUM_NC for none
     * @param servo_freq Frequency at which the servo can operate (~signal resolution)
     * @param maxRatePerSec Maximum deployment change per second, as a fraction of full travel (0.5f = 50%/s)
     */
    ServoController(gpio_num_t signalPin, ledc_timer_t timer, ledc_channel_t channel,
                    uint32_t closedUs, uint32_t openUs, float maxRatePerSec,
                    gpio_num_t powerPin = GPIO_NUM_NC, uint32_t servo_freq = 100);

    /**
     * @brief Init the controller and power on the powerPin
     *
     * @return true if timer and channel successfully configured
     */
    bool start() override;

    /**
     * @brief Stop the pulses and release the signal and power pins.
     */
    void stop() override;

    /**
     * @brief Set the target deployment. The servo moves towards it no faster
     *        than the max rate. A new target replaces the previous one immediately.
     * @param deployment 0.0f closed, 1.0f open.
     */
    void command(float deployment) override;

    /**
     * @brief Set the pulse width
     * @param pulseUs High time of each pulse in microseconds
     */
    void writeMicroseconds(uint32_t pulseUs);

    bool isStarted() const { return _started; }
    uint32_t getFrequency() const { return _freq; }
    bool setFrequency(uint32_t freq);

    /**
     * @brief Change the maximum deployment rate at runtime.
     * @param ratePerSec Fraction of full travel per second (0.5f = 50%/s), must be > 0.
     */
    void setMaxRate(float ratePerSec);
    float getMaxRate() const { return _maxRate; }

private:
    gpio_num_t          _signalPin;
    ledc_timer_t        _timer;
    ledc_channel_t      _channel;
    gpio_num_t          _powerPin;
    bool                _started;
    uint32_t            _freq;
    uint32_t            _closed_us;
    uint32_t            _open_us;
    std::atomic<float>  _target;
    float               _current;
    std::atomic<float>  _maxRate;
    int64_t             _lastUpdateUs;
    esp_timer_handle_t  _rampTimer;

    static void rampTimerCallback(void* arg); 
    void updateRamp();
};

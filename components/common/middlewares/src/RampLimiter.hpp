#pragma once
#include <SerialLogger.hpp>

/**
 * @brief Limits how fast a value can change, moving it toward a target at a maximum rate.
 */
class RampLimiter
{
public:
    /**
     * @brief Create a limiter with a maximum rate and a starting value.
     * @param maxRatePerSec Maximum change per second, in the units of the input (e.g. 50.0f = 50 %/s).
     * @param initialValue Value the output starts from.
     */
    RampLimiter(float maxRatePerSec, float initialValue)
                :_maxRate(maxRatePerSec), _current(initialValue) {}

    /**
     * @brief Move the output toward the target by at most maxRate * dt.
     * @param target Desired value.
     * @param dt Time since the last call, in seconds.
     * @return The limited value.
     */
    float update(float target, float dt) {
        float maxStep;
        float diff;

        maxStep = _maxRate * dt;
        diff = target - _current;

        if (diff > maxStep) _current += maxStep;
        else if (diff < -maxStep) _current -= maxStep;
        else _current = target;
        return _current;
    }

    /**
     * @brief Set the output to a value immediately, without limiting.
     * @param resetValue New output value.
     */
    void reset(float resetValue) {
        _current = resetValue;
    }

    /**
     * @brief Change the maximum rate at runtime.
     * @param ratePerSec Maximum change per second, in the units of the input; must be > 0.
     */
    void setMaxRate(float ratePerSec) {
        if (ratePerSec <= 0.0f) {
            LOG_WARNING("RampLimiter", "Ignored invalid max rate %f", ratePerSec);
            return;
        }
        _maxRate = ratePerSec;
    }

    /** @brief Current maximum rate, in units per second. */
    float getMaxRate() const { return _maxRate; }

    /** @brief Last limited value. */
    float getValue() const { return _current; }

private:
    float   _maxRate;
    float   _current;
};
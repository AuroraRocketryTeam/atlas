#pragma once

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
    RampLimiter(float maxRatePerSec, float initialValue);

    /**
     * @brief Move the output toward the target by at most maxRate * dt.
     * @param target Desired value.
     * @param dt Time since the last call, in seconds.
     * @return The limited value.
     */
    float update(float target, float dt);

    /**
     * @brief Set the output to a value immediately, without limiting.
     * @param resetValue New output value.
     */
    void reset(float resetValue) { _current = resetValue; }

    /**
     * @brief Change the maximum rate at runtime.
     * @param ratePerSec Maximum change per second, in the units of the input; must be > 0.
     */
    void setMaxRate(float ratePerSec);

    /** @brief Current maximum rate, in units per second. */
    float getMaxRate() const { return _maxRate; }

    /** @brief Last limited value. */
    float getValue() const { return _current; }

private:
    float   _maxRate;
    float   _current;
};
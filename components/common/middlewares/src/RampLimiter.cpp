#include "RampLimiter.hpp"
#include "SerialLogger.hpp"

RampLimiter::RampLimiter(float maxRatePerSec, float initialValue)
                :_maxRate(maxRatePerSec), _current(initialValue) {}

float RampLimiter::update(float target, float dt) 
{
    float maxStep;
    float diff;

    maxStep = _maxRate * dt;
    diff = target - _current;

    if (diff > maxStep) _current += maxStep;
    else if (diff < -maxStep) _current -= maxStep;
    else _current = target;
    
    return _current;
}

void RampLimiter::setMaxRate(float ratePerSec) 
{
    if (ratePerSec <= 0.0f) {
        LOG_WARNING("RampLimiter", "Ignored invalid max rate %f", ratePerSec);
        return;
    }
    _maxRate = ratePerSec;
}
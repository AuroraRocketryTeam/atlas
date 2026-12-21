#pragma once

#include "config.h"

#include <algorithm>
#include <cmath>

/**
 * @brief Simplified ISA troposphere, as in isaAtmosphere() of the GNC Airbrakes.m file.
 *
 * @param altitudeMslM Geometric altitude above mean sea level, clamped to [0, 11000] m.
 * @param densityKgm3 Receives the air density, kg/m^3.
 * @param speedOfSoundMps Receives the speed of sound, m/s.
 */
inline void isaAtmosphere(float altitudeMslM, float &densityKgm3, float &speedOfSoundMps)
{
    constexpr float pressureExponent = GRAVITY / (ISA_GAS_CONSTANT * ISA_LAPSE_RATE_K_PER_M);

    const float h = std::clamp(altitudeMslM, 0.0f, ISA_TROPOPAUSE_M);
    const float temperatureK = ISA_T0_K - ISA_LAPSE_RATE_K_PER_M * h;
    const float pressurePa = ISA_P0_PA * std::pow(temperatureK / ISA_T0_K, pressureExponent);
    densityKgm3 = pressurePa / (ISA_GAS_CONSTANT * temperatureK);
    speedOfSoundMps = std::sqrt(ISA_GAMMA * ISA_GAS_CONSTANT * temperatureK);
}

/** @brief ISA speed of sound only (no pow()), m/s. */
inline float isaSpeedOfSound(float altitudeMslM)
{
    const float h = std::clamp(altitudeMslM, 0.0f, ISA_TROPOPAUSE_M);
    const float temperatureK = ISA_T0_K - ISA_LAPSE_RATE_K_PER_M * h;
    return std::sqrt(ISA_GAMMA * ISA_GAS_CONSTANT * temperatureK);
}

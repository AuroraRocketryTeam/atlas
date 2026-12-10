#pragma once

#include "IsaAtmosphere.hpp"
#include "OpeningMachTable.hpp"

#include <cmath>

/**
 * @brief CFD-based compensation of the airbrake venting disturbance.
 *
 * Open airbrakes create a high-pressure region that reaches the barometer vent
 * holes, so the barometer reads above the free-stream static pressure
 * (GNC, "Airbrake-Induced Pressure Disturbances at Barometric Vent Ports",
 * section 2.3):
 *
 *   P_meas = P_inf + deltaP_aero + noise
 *   P_corrected = P_meas - deltaP_hat(M_hat, opening)
 *
 * deltaP_hat comes from the CFD table airbrakes_baro_venting_dp_table.csv. The
 * HIL simulator adds its disturbance with the same table and the same
 * out-of-range rules, so a perfect state estimate cancels it exactly.
 */

/**
 * @brief Estimated pressure rise at the barometer vent holes, Pa.
 *
 * @param table deltaP(opening, Mach) table, Pa.
 * @param openingPct Airbrake opening, percent of full travel. 0 or less means closed.
 * @param mach Free-stream Mach estimate; its sign is ignored.
 * @return 0 with the brakes closed or a non-finite input. Below the first Mach
 *         breakpoint the value falls linearly to 0 at Mach 0 (the disturbance
 *         scales with dynamic pressure); above the last one the last column is held.
 */
inline float estimateBaroVentingDpPa(const OpeningMachTable &table, float openingPct, float mach)
{
    if (!(openingPct > 0.0f) || !std::isfinite(openingPct) || !std::isfinite(mach)) return 0.0f;

    const float speedMach = std::fabs(mach);
    const float firstMach = table.mach_bp[0];
    if (firstMach > 0.0f && speedMach < firstMach)
    {
        return interpolateOpeningMach(table, openingPct, firstMach) * (speedMach / firstMach);
    }
    return interpolateOpeningMach(table, openingPct, speedMach);
}

/**
 * @brief Mach estimate from the flight computer's own state.
 *
 * The flight computer only estimates vertical velocity, so this treats it as
 * the airspeed: exact for a vertical, windless coast, and low by the
 * horizontal component otherwise. The speed of sound is ISA at the estimated
 * altitude.
 *
 * @param verticalVelocityMps Estimated vertical velocity, m/s; its sign is ignored.
 * @param altitudeMslM Estimated altitude above mean sea level, m.
 */
inline float estimateMach(float verticalVelocityMps, float altitudeMslM)
{
    return std::fabs(verticalVelocityMps) / isaSpeedOfSound(altitudeMslM);
}

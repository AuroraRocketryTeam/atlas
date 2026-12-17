#include "AirbrakesController.hpp"

#include "IsaAtmosphere.hpp"
#include "config.h"

#include <algorithm>
#include <cmath>

using AeroTable = AirbrakesController::AeroTable;

/** Cd(Mach) row at an arbitrary opening (`openingToCdRow`). */
static void cdRowAtOpening(const AeroTable &aero, float openingPct, float row[])
{
    float w = 0.0f;
    const size_t k = findTableSegment(aero.opening_bp_pct, aero.opening_count, openingPct, w);
    for (size_t m = 0; m < aero.mach_count; ++m)
    {
        row[m] = (1.0f - w) * aero.value[k][m] + w * aero.value[k + 1][m];
    }
}

/** Cd along Mach for one Cd(Mach) row (`interpCd`). */
static float cdAtMach(const AeroTable &aero, const float row[], float mach)
{
    float w = 0.0f;
    const size_t k = findTableSegment(aero.mach_bp, aero.mach_count, mach, w);
    return (1.0f - w) * row[k] + w * row[k + 1];
}

void AirbrakesController::setParams(const Params &params)
{
    _params = params;
    reset();
}

void AirbrakesController::reset()
{
    _integrator = 0.0f;
    _previousOpeningPct = _params.aero != nullptr ? _params.aero->opening_bp_pct[0] : 0.0f;
    _rampLimiter.reset(_previousOpeningPct);
}

void AirbrakesController::predictApogee(float openingPct, float altitudeAglM, float verticalVelocityMps,
                                        float &apogeeAglM, float &timeToApogeeS) const
{
    float cdRow[kMaxMachBreakpoints];
    cdRowAtOpening(*_params.aero, openingPct, cdRow);

    const float dt = _params.prediction_dt_s;
    const float dragFactor = 0.5f * _params.reference_area_m2 / _params.dry_mass_kg;

    float v = verticalVelocityMps;
    float h = altitudeAglM;
    float t = 0.0f;

    for (uint32_t i = 0; i < _params.prediction_max_steps; ++i)
    {
        float rho = 0.0f;
        float speedOfSound = 0.0f;
        isaAtmosphere(h + _params.launch_site_altitude_m, rho, speedOfSound);

        const float cd = cdAtMach(*_params.aero, cdRow, v / speedOfSound);
        const float a = -dragFactor * cd * rho * v * v - GRAVITY;
        v += a * dt;
        h += v * dt;
        t += dt;
        if (v < 0.0f)
        {
            break;
        }
    }

    // Also the result when the horizon is exhausted, as in the reference
    apogeeAglM = h;
    timeToApogeeS = t;
}

AirbrakesController::Outputs AirbrakesController::computeCommand(const Inputs &inputs)
{
    Outputs out{};
    if (_params.aero == nullptr)
    {
        return out;
    }

    const AeroTable &aero = *_params.aero;
    const float closedPct = aero.opening_bp_pct[0];
    const float fullyOpenPct = aero.opening_bp_pct[aero.opening_count - 1];
    out.opening_pct = closedPct;

    const float h0 = inputs.altitude_agl_m;
    const float v0 = inputs.vertical_velocity_mps;
    const bool finite = std::isfinite(h0) && std::isfinite(v0);
    if (finite)
    {
        float rho0 = 0.0f;
        float a0 = 0.0f;
        isaAtmosphere(h0 + _params.launch_site_altitude_m, rho0, a0);
        out.mach = std::fabs(v0) / a0;
    }

    if (!finite || h0 < _params.opening_altitude_m || v0 <= 0.0f)
    {
        // Controller not active (resetPID = 1): state reset, brakes closed
        reset();
    }
    else
    {
        out.armed = true;

        // Predict the apogee holding the previous command
        predictApogee(_previousOpeningPct, h0, v0, out.predicted_apogee_m, out.time_to_apogee_s);

        // PI on the apogee error with Forward-Euler integrator
        const float err = out.predicted_apogee_m - _params.target_apogee_m;
        const float unsaturated = kKp * err + _integrator;
        const float saturated = std::clamp(unsaturated, 0.0f, 1.0f);

        // Hold the integrator while saturated in the direction the error is pushing.
        const bool windingUp = unsaturated >= 1.0f && err > 0.0f;
        const bool windingDown = unsaturated <= 0.0f && err < 0.0f;
        if (!windingUp && !windingDown)
        {
            _integrator += kKi * (kControlPeriodMs / 1000.0f) * err;
        }

        out.opening_pct = std::clamp(saturated * 100.0f, closedPct, fullyOpenPct);
        
        // Limit how fast the opening can change, so the next prediction uses the real opening
        out.opening_pct = _rampLimiter.update(out.opening_pct, (kControlPeriodMs / 1000.0f));
        _previousOpeningPct = out.opening_pct;
    }

    float cdRow[kMaxMachBreakpoints];
    cdRowAtOpening(aero, out.opening_pct, cdRow);
    out.cd_cmd = cdAtMach(aero, cdRow, out.mach);
    return out;
}

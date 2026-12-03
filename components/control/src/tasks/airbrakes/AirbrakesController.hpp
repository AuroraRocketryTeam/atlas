#pragma once

#include <cstddef>
#include <cstdint>

/**
 * @brief Predictive PID airbrake law
 *
 * Each cycle the law:
 *
 *  1. Is inactive below the opening altitude and closed when descending
 *  2. Predicts the apogee holding the opening it commanded on the previous
 *     cycle: the unpowered vertical coast is integrated with Cd(Mach) 
 *     interpolated at that opening and ISA density
 *     and speed of sound re-evaluated at each step's altitude.
 *  3. Feeds err = predicted apogee - target into a PI controller, saturates 
 *     the result to [0, 1] and scales it to percent.
 *
 * Note: the integrator has clamping anti-windup: it stops integrating while the 
 * output is saturated and the error pushes it further.
 */
class AirbrakesController
{
public:
    static constexpr size_t kMaxOpeningBreakpoints = 8;
    static constexpr size_t kMaxMachBreakpoints = 8;
    
    /** Proportional and Integral gains*/
    static constexpr float kKp = 0.002f;
    static constexpr float kKi = 0.008f;

    /** Task period */
    static constexpr uint32_t kControlPeriodMs = 50;

    /**
     * @brief Airbrake drag map Cd(opening, Mach), sized at runtime.
     *
     * Loaded from airbrakes_cd_table.csv (only the first "opening_count" x "mach_count"
     * entries are used).
     */
    struct AeroTable
    {
        uint8_t opening_count;
        uint8_t mach_count;
        /** Opening breakpoints, percent of full travel, strictly increasing. */
        float opening_bp_pct[kMaxOpeningBreakpoints];
        /** Mach breakpoints, strictly increasing. */
        float mach_bp[kMaxMachBreakpoints];
        /** Drag coefficient indexed [opening][Mach] (rows = opening). */
        float cd[kMaxOpeningBreakpoints][kMaxMachBreakpoints];
    };

    /**
     * @brief Constants for one flight, copied from the locked flight snapshot.
     */
    struct Params
    {
        /** Altitude below which the brakes stay closed, m AGL ("openingAlt") */
        float opening_altitude_m;
        /** Apogee the controller aims for, m AGL ("targetAlt") */
        float target_apogee_m;
        /** Launch-site elevation, m MSL. Added to AGL altitude for the ISA model. */
        float launch_site_altitude_m;
        /** Burnout mass, kg ("dry_mass") */
        float dry_mass_kg;
        /** Aerodynamic reference area, m^2 ("Aref") */
        float reference_area_m2;
        /** Prediction integration step, s ("dt") */
        float prediction_dt_s;
        /** Maximum prediction steps ("Nmax") */
        uint32_t prediction_max_steps;
        /** Cd table ("Cd_table", "Opening_bp", "Mach_bp") */
        const AeroTable *aero;
    };

    /**
     * @brief Flight state for one cycle.
     */
    struct Inputs
    {
        /** Current altitude, m AGL */
        float altitude_agl_m;
        /** Current vertical velocity, m/s */
        float vertical_velocity_mps;
    };

    /**
     * @brief One cycle of controller output.
     */
    struct Outputs
    {
        /** False when the law is holding the brakes closed by rule */
        bool armed;
        /** Commanded opening, percent of full travel ("cmdOpening") */
        float opening_pct;
        /** Cd of the commanded opening at the current Mach ("Cd_cmd") */
        float cd_cmd;
        /** Predicted apogee holding the previous command, m AGL ("apogeeAlt") */
        float predicted_apogee_m;
        /** Predicted time from now to apogee, s ("t_apogee" - currentTime) */
        float time_to_apogee_s;
        /** Current Mach number */
        float mach;
    };

    /** @brief Replace the per-flight constants and reset the state. */
    void setParams(const Params &params);

    /** @brief Current per-flight constants. */
    const Params &params() const { return _params; }

    /**
     * @brief Clear the integrator and the previous command (brakes closed).
     *
     */
    void reset();

    /**
     * @brief Run one cycle of the law and advance its state.
     *
     * With no table ("params().aero == nullptr") the law stays disarmed.
     */
    Outputs computeCommand(const Inputs &inputs);

private:
    /**
     * @brief Predict apogee holding @p openingPct for the whole coast.
     *
     * @param openingPct Opening to hold, percent (clamped to the table range).
     * @param altitudeAglM Starting altitude, m AGL.
     * @param verticalVelocityMps Starting vertical velocity, m/s.
     * @param apogeeAglM Receives the predicted apogee, m AGL.
     * @param timeToApogeeS Receives the predicted time to apogee, s.
     */
    void predictApogee(float openingPct, float altitudeAglM, float verticalVelocityMps,
                       float &apogeeAglM, float &timeToApogeeS) const;

    Params _params{};
    /** Discrete integrator state */
    float _integrator = 0.0f;
    /** Opening commanded on the previous cycle*/
    float _previousOpeningPct = 0.0f;
};

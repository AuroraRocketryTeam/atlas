#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>

/**
 * @brief A value tabulated over airbrake opening and Mach, sized at runtime.
 *
 * Used for the drag map Cd(opening, Mach) (airbrakes_cd_table.csv) and for the
 * barometer venting disturbance deltaP(opening, Mach)
 * (airbrakes_baro_venting_dp_table.csv). Only the first
 * "opening_count" x "mach_count" entries are used.
 */
struct OpeningMachTable
{
    static constexpr size_t kMaxOpeningBreakpoints = 12;
    static constexpr size_t kMaxMachBreakpoints = 12;

    uint8_t opening_count;
    uint8_t mach_count;
    /** Opening breakpoints, percent of full travel, strictly increasing. */
    float opening_bp_pct[kMaxOpeningBreakpoints];
    /** Mach breakpoints, strictly increasing. */
    float mach_bp[kMaxMachBreakpoints];
    /** Tabulated value indexed [opening][Mach] (rows = opening). */
    float value[kMaxOpeningBreakpoints][kMaxMachBreakpoints];
};

/**
 * @brief Find which pair of breakpoints @p value falls between.
 *
 * @p value is first clamped to the breakpoint range. Returns the index of the
 * lower breakpoint and sets @p fraction to how far @p value is towards the
 * next one (0 to 1). Needs at least 2 breakpoints.
 */
inline size_t findTableSegment(const float *breakpoints, size_t count, float value, float &fraction)
{
    const float clamped = std::clamp(value, breakpoints[0], breakpoints[count - 1]);
    size_t k = 0;
    while (k + 2 < count && clamped > breakpoints[k + 1])
    {
        ++k;
    }
    fraction = (clamped - breakpoints[k]) / (breakpoints[k + 1] - breakpoints[k]);
    return k;
}

/**
 * @brief Bilinear lookup, with both inputs clamped to the table range.
 */
inline float interpolateOpeningMach(const OpeningMachTable &table, float openingPct, float mach)
{
    float wo = 0.0f;
    float wm = 0.0f;
    const size_t o = findTableSegment(table.opening_bp_pct, table.opening_count, openingPct, wo);
    const size_t m = findTableSegment(table.mach_bp, table.mach_count, mach, wm);
    const float low = (1.0f - wm) * table.value[o][m] + wm * table.value[o][m + 1];
    const float high = (1.0f - wm) * table.value[o + 1][m] + wm * table.value[o + 1][m + 1];
    return (1.0f - wo) * low + wo * high;
}

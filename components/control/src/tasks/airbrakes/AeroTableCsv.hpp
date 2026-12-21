#pragma once

#include "AirbrakesController.hpp"
#include "OpeningMachTable.hpp"

#include <cstddef>

/**
 * @brief Airbrake tables over (opening, Mach), loaded from CSV files.
 *
 * The tables are aero data, not operator settings, so they live in CSV files
 * next to the controller instead of in RuntimeConfig. The files are embedded in
 * the firmware image at build time and parsed once; each parsed table has a
 * single static instance that its users reference, so it costs no
 * RuntimeConfig, NVS or task-stack space.
 *
 *  - airbrakes_cd_table.csv: drag coefficient Cd(opening, Mach), used by the
 *    apogee predictor.
 *  - airbrakes_baro_venting_dp_table.csv: pressure rise deltaP(opening, Mach)
 *    in Pa that open airbrakes cause at the barometer vent holes, subtracted
 *    from the barometer reading by AltitudeTask.
 */
/** Result of loading a CSV. Messages are plain ASCII without quotes, safe to embed in JSON. */
struct OpeningMachTableLoad
{
    /** True when the table parsed and passed every check; its users refuse to run otherwise. */
    bool ok;
    /** False when the value decreases with opening somewhere (allowed, but both tables are expected to grow with opening). */
    bool monotonic;
    /** Why loading failed, with the file name and CSV line number. Empty when ok. */
    char error[128];
    OpeningMachTable table;
};

/** The Cd table load result (historical name). */
using AeroTableLoad = OpeningMachTableLoad;

/**
 * @brief What a table CSV holds, for validation and error messages.
 */
struct OpeningMachTableSpec
{
    /** File name used in error messages. */
    const char *file_name;
    /** Name of the tabulated value used in error messages, e.g. "Cd". */
    const char *value_name;
    /** Smallest accepted value. */
    float min_value;
    /** When true the value must be strictly greater than min_value. */
    bool min_exclusive;
    /** Largest accepted value. */
    float max_value;
};

/**
 * @brief Parse and validate the CSV text of an (opening, Mach) table.
 *
 * Format: '#' comments and blank lines are skipped. The first data row is a
 * label cell followed by the Mach breakpoints; each following row is an
 * opening in percent followed by one value per Mach breakpoint.
 *
 * @param text CSV text; parsing stops at @p length bytes or a NUL.
 * @param length Number of bytes available at @p text.
 * @param spec Accepted value range and the names used in error messages.
 * @param out Receives the table and the verdict.
 * @return out.ok
 */
bool parseOpeningMachTableCsv(const char *text, size_t length, const OpeningMachTableSpec &spec,
                              OpeningMachTableLoad &out);

/** @brief Parse a Cd table: 0 < Cd <= 5. */
bool parseAeroTableCsv(const char *text, size_t length, AeroTableLoad &out);

/** @brief Parse a barometer venting table: 0 <= deltaP <= 10000 Pa. */
bool parseBaroVentingTableCsv(const char *text, size_t length, OpeningMachTableLoad &out);

/**
 * @brief The table embedded from airbrakes_cd_table.csv, parsed on first use.
 *
 * Defined in EmbeddedAeroTable.cpp (firmware only).
 */
const AeroTableLoad &embeddedAeroTable();

/**
 * @brief The table embedded from airbrakes_baro_venting_dp_table.csv, parsed on first use.
 *
 * Defined in EmbeddedAeroTable.cpp (firmware only).
 */
const OpeningMachTableLoad &embeddedBaroVentingTable();

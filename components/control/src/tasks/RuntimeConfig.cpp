#include "RuntimeConfig.hpp"

#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

#include "IBoardHardware.hpp"
#include "airbrakes/AeroTableCsv.hpp"
#include "cJSON.h"
#include "config.h"
#include "esp_log.h"
#include "nvs.h"

static const char *TAG = "RuntimeConfig";
static const char *NVS_NAMESPACE = "runtime_cfg";
static const char *NVS_KEY_ACTIVE = "active";

static RuntimeConfig s_active_config;
static RuntimeConfig s_flight_snapshot;
static IBoardHardware *s_board = nullptr;
static bool s_loaded = false;
static bool s_flight_snapshot_valid = false;
static portMUX_TYPE s_config_mux = portMUX_INITIALIZER_UNLOCKED;

/*
 * Nominal RuntimeConfig workflow:
 * 1. Main initializes board-owned NVS and RuntimeConfig before creating
 *    sensors, the FSM, or any task that consumes configuration.
 * 2. runtime_config_init() loads the active NVS blob. Empty, corrupt, or
 *    unsupported data is replaced with config.h-backed firmware defaults.
 * 3. The dashboard reads runtime_config_to_json(), runtime_config_schema_json(),
 *    and runtime_config_validation_json() to render editable mission, flight,
 *    altitude, and recovery fields,
 *    read-only compiled constants, board hardware metadata, and validation
 *    status.
 * 4. Dashboard edits are applied by runtime_config_update_from_json(), which
 *    accepts only editable RuntimeConfig fields and persists the whole blob
 *    back to NVS with a checksum.
 * 5. Before leaving Ground Services, runtime_config_lock_for_flight() validates
 *    the active config, persists the lock bit, and copies an immutable flight
 *    snapshot for flight tasks.
 */

/** Schema of the RuntimeConfig layout below; bump with every layout change. */
static constexpr uint32_t RUNTIME_CONFIG_SCHEMA_VERSION = 12;

/**
 * @brief Airbrake defaults from the GNC Simulink support script
 *        (Support_Atlas.m): Nemesis vehicle, 3000 m AGL target. The Cd table
 *        itself is in airbrakes/airbrakes_cd_table.csv.
 */
static AirbrakesConfig make_default_airbrakes_config()
{
    AirbrakesConfig ab = {};
    ab.opening_altitude_m = 1500.0f;
    ab.target_apogee_m = 3000.0f;
    ab.dry_mass_kg = 22.3f;
    ab.reference_area_m2 = 0.0176714587f;
    ab.prediction_dt_s = 0.05f;
    ab.prediction_max_steps = 1000;
    return ab;
}

/**
 * @brief Build the firmware defaults for persisted mission settings.
 *
 * These defaults come from config.h because they are shared with legacy flight
 * code and represent the firmware's compiled baseline. RuntimeConfig persists
 * operator edits in NVS under NVS_NAMESPACE/NVS_KEY_ACTIVE, validates them
 * against the schema emitted by runtime_config_schema_json(), and falls back to
 * these defaults if NVS is empty, corrupt, or from an unsupported schema.
 */
static RuntimeConfig make_default_config()
{
    RuntimeConfig cfg = {};
    cfg.schema_version = RUNTIME_CONFIG_SCHEMA_VERSION;
    cfg.config_revision = 1;
    snprintf(cfg.mission.rocket_name, sizeof(cfg.mission.rocket_name), "%s", "Atlas Manny");
    snprintf(cfg.mission.launch_site, sizeof(cfg.mission.launch_site), "%s", "Launch Site");
    snprintf(cfg.mission.operator_note, sizeof(cfg.mission.operator_note), "%s", "Ground services runtime config");
    cfg.mission.launch_site_altitude_m = SEA_LEVEL;
    cfg.mission.sea_level_pressure_hpa = SEA_LEVEL_PRESSURE_HPA;
    cfg.launch_site_temperature_c = ISA_T0_K - 273.15f;
    cfg.flight.liftoff_accel_threshold_mps2 = LIFTOFF_ACCELERATION_THRESHOLD;
    cfg.flight.liftoff_timeout_ms = LIFTOFF_TIMEOUT_MS;
    cfg.flight.apogee_lockout_ms = APOGEE_LOCKOUT_MS;
    cfg.flight.drogue_apogee_timeout_ms = DROGUE_APOGEE_TIMEOUT;
    cfg.flight.main_altitude_threshold_m = MAIN_ALTITUDE_THRESHOLD;
    cfg.flight.launch_to_ballistic_threshold_ms = LAUNCH_TO_BALLISTIC_THRESHOLD;
    cfg.flight.launch_to_apogee_threshold_ms = LAUNCH_TO_APOGEE_THRESHOLD;
    cfg.flight.touchdown_altitude_threshold_m = TOUCHDOWN_ALTITUDE_THRESHOLD;
    cfg.telemetry.period_ms = TELEMETRY_INTERVAL_MS;
    cfg.airbrakes = make_default_airbrakes_config();
    cfg.altitude.filter_window = ALTITUDE_FILTER_DEFAULT_WINDOW;
    // Above the expected flight envelope; this is an outlier guard, not a flight-rate limiter.
    cfg.altitude.max_pressure_rate_pa_per_s = 100000.0f;
    cfg.altitude.apogee_sample_rate_hz = 50.0f;
    cfg.altitude.apogee_trigger_velocity_mps = 2.0f;
    cfg.altitude.apogee_confirmation_windows = 3;
    cfg.altitude.selected_barometer = 1;
    cfg.kalman.sigma_acc = 0.5f;
    cfg.kalman.sigma_baro = 2.0f;
    cfg.kalman.sigma_bias = 0.02f;
    cfg.kalman.P0_h = 1.0f;
    cfg.kalman.P0_v = 0.01f;
    cfg.kalman.P0_bias = 0.25f;
    cfg.calibration.timeout_ms = 10000;
    cfg.calibration.barometer_samples = 100;
    cfg.calibration.temperature_samples = 100;
    cfg.recovery.mode = AURORA_RECOVERY_MODE;
    snprintf(cfg.storage_logging.flight_filename, sizeof(cfg.storage_logging.flight_filename),
             "%s", "flight_telemetry_000001.jsonl");
    cfg.actuators.pulse_count = 3;
    cfg.actuators.pulse_duration_ms = 3;
    cfg.flight_transitions.burnout_velocity_drop_mps = 5.0f;
    cfg.flight_transitions.landing_vertical_velocity_threshold = 2.0f;
    cfg.flight_transitions.landing_acceleration_threshold = 2.0f;
    cfg.flight_transitions.landing_stability_ms = 2000;
    cfg.config_locked = false;
    return cfg;
}

static int gpio_to_int(gpio_num_t pin)
{
    return static_cast<int>(pin);
}

static const char *recovery_mode_to_string(RecoveryMode mode)
{
    switch (mode) {
        case RecoveryMode::OneParachuteMode:
            return "one_parachute";
        case RecoveryMode::TwoParachuteMode:
            return "two_parachute";
        default:
            return "unknown";
    }
}

const RuntimeConfig &runtime_config_defaults()
{
    static RuntimeConfig defaults = make_default_config();
    return defaults;
}

/**
 * @brief Small deterministic checksum used to detect stale/corrupt NVS blobs.
 *
 * The checksum is integrity metadata, not a security mechanism. It catches
 * partial writes, schema-size mismatches, and accidental corruption before the
 * config can be activated.
 */
static uint32_t fnv1a32(const void *data, size_t len)
{
    const uint8_t *bytes = static_cast<const uint8_t *>(data);
    uint32_t hash = 2166136261u;
    for (size_t i = 0; i < len; ++i) {
        hash ^= bytes[i];
        hash *= 16777619u;
    }
    return hash;
}

static uint32_t compute_checksum(RuntimeConfig cfg)
{
    cfg.checksum = 0;
    return fnv1a32(&cfg, sizeof(cfg));
}

/*
 * Frozen layouts of older schemas, used only to migrate NVS blobs. Do not edit
 * them; add a new frozen layout for the next layout break instead.
 *
 * Schemas 6, 7 and 8 are prefixes of schema 9 (fields were appended). Schema
 * 10 replaced the four-float bang-bang AirbrakesConfig in the middle of the
 * struct with the predictive controller's config and appended EkfConfig.
 * Schema 11 removed AltitudeConfig::apogee_window_size together with the OLS
 * apogee detector. Both breaks shift every later field, so older blobs must be
 * decoded with these layouts, not RuntimeConfig. Schema 11 is a prefix of
 * schema 12, which appended launch_site_temperature_c.
 */
struct LegacyAltitudeConfigV10 {
    uint32_t filter_window;
    float max_pressure_rate_pa_per_s;
    uint32_t apogee_window_size;
    float apogee_sample_rate_hz;
    float apogee_trigger_velocity_mps;
    uint8_t apogee_confirmation_windows;
    uint8_t selected_barometer;
};

struct LegacyAirbrakesConfigV9 {
    float open_altitude_m;
    float close_altitude_m;
    float open_rate_per_s;
    float close_rate_per_s;
};

struct RuntimeConfigV9 {
    uint32_t schema_version;
    uint32_t config_revision;
    MissionConfig mission;
    FlightParametersConfig flight;
    LegacyAirbrakesConfigV9 airbrakes;
    LegacyAltitudeConfigV10 altitude;
    CalibrationConfig calibration;
    RecoveryConfig recovery;
    TelemetryConfig telemetry;
    bool config_locked;
    uint32_t checksum;
    StorageLoggingConfig storage_logging;
    ActuatorConfig actuators;
    FlightTransitionConfig flight_transitions;
};

struct RuntimeConfigV10 {
    uint32_t schema_version;
    uint32_t config_revision;
    MissionConfig mission;
    FlightParametersConfig flight;
    AirbrakesConfig airbrakes;
    LegacyAltitudeConfigV10 altitude;
    CalibrationConfig calibration;
    RecoveryConfig recovery;
    TelemetryConfig telemetry;
    bool config_locked;
    uint32_t checksum;
    StorageLoggingConfig storage_logging;
    ActuatorConfig actuators;
    FlightTransitionConfig flight_transitions;
    EkfConfig kalman;
};

/** Large enough for the current layout and every legacy one, so any stored blob is read whole. */
union StoredRuntimeConfig {
    RuntimeConfig current;
    RuntimeConfigV9 v9;
    RuntimeConfigV10 v10;
};

/**
 * @brief Check a legacy checksum, computed over the first @p length bytes with
 *        the checksum field (at @p checksumOffset) zeroed, exactly as older
 *        firmware stored it.
 */
static bool legacy_checksum_ok(const uint8_t *blob, size_t length, size_t checksumOffset)
{
    uint8_t copy[sizeof(StoredRuntimeConfig)];
    if (length > sizeof(copy) || checksumOffset + sizeof(uint32_t) > length) return false;
    memcpy(copy, blob, length);
    uint32_t storedChecksum;
    memcpy(&storedChecksum, copy + checksumOffset, sizeof(storedChecksum));
    memset(copy + checksumOffset, 0, sizeof(storedChecksum));
    return storedChecksum == fnv1a32(copy, length);
}

/** Copy the schema 10 altitude section, dropping the removed OLS apogee window. */
static AltitudeConfig altitude_from_legacy(const LegacyAltitudeConfigV10 &legacy)
{
    AltitudeConfig altitude = {};
    altitude.filter_window = legacy.filter_window;
    altitude.max_pressure_rate_pa_per_s = legacy.max_pressure_rate_pa_per_s;
    altitude.apogee_sample_rate_hz = legacy.apogee_sample_rate_hz;
    altitude.apogee_trigger_velocity_mps = legacy.apogee_trigger_velocity_mps;
    altitude.apogee_confirmation_windows = legacy.apogee_confirmation_windows;
    altitude.selected_barometer = legacy.selected_barometer;
    return altitude;
}

/**
 * @brief Decode a schema 10 blob (the merged airbrakes + Kalman layout) into
 *        the current layout. Every value is kept; only the OLS apogee window
 *        is dropped.
 */
static bool migrate_v10_config(const uint8_t *blob, size_t size, RuntimeConfig *out)
{
    if (size != sizeof(RuntimeConfigV10) ||
        !legacy_checksum_ok(blob, size, offsetof(RuntimeConfigV10, checksum))) {
        return false;
    }
    RuntimeConfigV10 legacy;
    memcpy(&legacy, blob, sizeof(legacy));

    RuntimeConfig cfg = make_default_config();
    cfg.config_revision = legacy.config_revision;
    cfg.mission = legacy.mission;
    cfg.flight = legacy.flight;
    cfg.airbrakes = legacy.airbrakes;
    cfg.altitude = altitude_from_legacy(legacy.altitude);
    cfg.calibration = legacy.calibration;
    cfg.recovery = legacy.recovery;
    cfg.telemetry = legacy.telemetry;
    cfg.config_locked = false;
    cfg.storage_logging = legacy.storage_logging;
    cfg.actuators = legacy.actuators;
    cfg.flight_transitions = legacy.flight_transitions;
    cfg.kalman = legacy.kalman;
    *out = cfg;
    return true;
}

/** Decode a schema 11 blob: a prefix of the current layout, every value is kept. */
static bool migrate_v11_config(const uint8_t *blob, size_t size, RuntimeConfig *out)
{
    if (size != offsetof(RuntimeConfig, launch_site_temperature_c) ||
        !legacy_checksum_ok(blob, size, offsetof(RuntimeConfig, checksum))) {
        return false;
    }
    RuntimeConfig cfg = make_default_config();
    memcpy(&cfg, blob, size);
    cfg.schema_version = RUNTIME_CONFIG_SCHEMA_VERSION;
    cfg.config_locked = false;
    *out = cfg;
    return true;
}

/**
 * @brief Decode a schema 6-11 blob into the current layout.
 *
 * Fields that did not exist in the stored schema take firmware defaults. For
 * schemas 6-9 the airbrake section always takes defaults: those values
 * parameterised the removed bang-bang law and have no meaning for the
 * predictive one. The flight lock is cleared so the migrated values are
 * reviewed and re-locked.
 *
 * @return true when @p blob was a valid legacy config and @p out was filled.
 */
static bool migrate_legacy_config(const uint8_t *blob, size_t size, RuntimeConfig *out)
{
    uint32_t schemaVersion = 0;
    if (size < sizeof(schemaVersion)) return false;
    memcpy(&schemaVersion, blob, sizeof(schemaVersion));
    if (schemaVersion == 11) return migrate_v11_config(blob, size, out);
    if (schemaVersion == 10) return migrate_v10_config(blob, size, out);

    RuntimeConfigV9 legacy = {};
    memcpy(&legacy, blob, size < sizeof(legacy) ? size : sizeof(legacy));

    size_t storedLength = 0;
    switch (legacy.schema_version) {
        case 6: storedLength = offsetof(RuntimeConfigV9, storage_logging); break;
        case 7: storedLength = offsetof(RuntimeConfigV9, actuators); break;
        case 8: storedLength = offsetof(RuntimeConfigV9, flight_transitions); break;
        case 9: storedLength = sizeof(RuntimeConfigV9); break;
        default: return false;
    }
    if (size != storedLength || !legacy_checksum_ok(blob, storedLength, offsetof(RuntimeConfigV9, checksum))) return false;

    const RuntimeConfig defaults = make_default_config();
    RuntimeConfig cfg = defaults;
    cfg.config_revision = legacy.config_revision;
    cfg.mission = legacy.mission;
    cfg.flight = legacy.flight;
    cfg.altitude = altitude_from_legacy(legacy.altitude);
    cfg.calibration = legacy.calibration;
    cfg.recovery = legacy.recovery;
    cfg.telemetry = legacy.telemetry;
    cfg.config_locked = false;
    if (legacy.schema_version >= 7) cfg.storage_logging = legacy.storage_logging;
    if (legacy.schema_version >= 8) cfg.actuators = legacy.actuators;
    if (legacy.schema_version >= 9) cfg.flight_transitions = legacy.flight_transitions;
    *out = cfg;
    return true;
}

static void update_checksum(RuntimeConfig *cfg)
{
    if (cfg != nullptr) {
        cfg->checksum = compute_checksum(*cfg);
    }
}

static bool checksum_ok(const RuntimeConfig *cfg)
{
    return cfg != nullptr && cfg->checksum == compute_checksum(*cfg);
}

/**
 * @brief Write a validation error into a caller-owned buffer and return failure.
 */
static esp_err_t validation_fail(char *reason, size_t reason_size, const char *msg)
{
    if (reason != nullptr && reason_size > 0) {
        snprintf(reason, reason_size, "%s", msg);
    }
    return ESP_ERR_INVALID_ARG;
}

struct ValidationAccumulator {
    bool has_error;
    char *reason;
    size_t reason_size;
};

/**
 * @brief Adapter that turns multi-item validation into the first error string.
 */
static void add_validation_item(const RuntimeConfigValidationItem &item, void *ctx)
{
    auto *acc = static_cast<ValidationAccumulator *>(ctx);
    if (acc == nullptr) return;
    if (strcmp(item.severity, "error") == 0) {
        acc->has_error = true;
        if (acc->reason != nullptr && acc->reason_size > 0 && acc->reason[0] == '\0') {
            snprintf(acc->reason, acc->reason_size, "%s", item.message);
        }
    }
}

/**
 * @brief Emit one validation item when the caller requested itemized output.
 */
static void emit_item(RuntimeConfigValidationCallback cb, void *ctx, const char *field, const char *severity, const char *message)
{
    if (cb == nullptr) return;
    RuntimeConfigValidationItem item{field, severity, message};
    cb(item, ctx);
}

/**
 * @brief Airbrake controller rules (the Cd table is checked by AeroTableCsv).
 *
 * Field paths end with the dashboard key so the UI can attach the message to
 * the right input. Ranges match runtime_config_schema_json().
 */
template <typename ErrorFn, typename WarningFn>
static void validate_airbrakes(const AirbrakesConfig &ab, ErrorFn error, WarningFn warning)
{
    if (!std::isfinite(ab.target_apogee_m) || ab.target_apogee_m < 100.0f || ab.target_apogee_m > 20000.0f) {
        error("airbrakes.airbrakes_target_apogee_m", "Airbrake target apogee must be between 100 and 20000 m AGL");
    }
    if (!std::isfinite(ab.opening_altitude_m) || ab.opening_altitude_m < 0.0f ||
        !(ab.opening_altitude_m < ab.target_apogee_m)) {
        error("airbrakes.airbrakes_opening_altitude_m", "Airbrake opening altitude must be at least 0 m and below the target apogee");
    }
    if (!std::isfinite(ab.dry_mass_kg) || ab.dry_mass_kg < 0.1f || ab.dry_mass_kg > 500.0f) {
        error("airbrakes.airbrakes_dry_mass_kg", "Airbrake dry mass must be between 0.1 and 500 kg");
    }
    if (!std::isfinite(ab.reference_area_m2) || ab.reference_area_m2 < 0.0001f || ab.reference_area_m2 > 1.0f) {
        error("airbrakes.airbrakes_reference_area_m2", "Airbrake reference area must be between 0.0001 and 1 m^2");
    }
    if (!std::isfinite(ab.prediction_dt_s) || ab.prediction_dt_s < 0.01f || ab.prediction_dt_s > 0.2f) {
        error("airbrakes.airbrakes_prediction_dt_s", "Airbrake prediction step must be between 0.01 and 0.2 s");
    }
    if (ab.prediction_max_steps < 10 || ab.prediction_max_steps > 10000) {
        error("airbrakes.airbrakes_prediction_max_steps", "Airbrake prediction steps must be between 10 and 10000");
    } else if (std::isfinite(ab.prediction_dt_s) &&
               static_cast<float>(ab.prediction_max_steps) * ab.prediction_dt_s < 30.0f) {
        warning("airbrakes.airbrakes_prediction_max_steps", "Prediction horizon (steps x step) is under 30 s and may end before apogee");
    }
}

esp_err_t runtime_config_validate_each(const RuntimeConfig *cfg, RuntimeConfigValidationCallback cb, void *ctx)
{
    if (cfg == nullptr) {
        emit_item(cb, ctx, "", "error", "config pointer is null");
        return ESP_ERR_INVALID_ARG;
    }

    bool has_error = false;
    auto error = [&](const char *field, const char *message) {
        has_error = true;
        emit_item(cb, ctx, field, "error", message);
    };
    auto warning = [&](const char *field, const char *message) {
        emit_item(cb, ctx, field, "warning", message);
    };

    // Keep validation ranges aligned with runtime_config_schema_json(). The
    // dashboard uses schema ranges for client-side checks, but firmware repeats
    // validation here because NVS and HTTP input cannot be trusted.
    if (cfg->schema_version != RUNTIME_CONFIG_SCHEMA_VERSION) error("schema_version", "Unsupported runtime config schema");
    if (cfg->storage_logging.flight_filename[0] == '\0') error("storage.flight_filename", "Flight filename is required");
    if (cfg->actuators.pulse_count < 1 || cfg->actuators.pulse_count > 10) {
        error("actuators.pulse_count", "Actuator pulse count must be between 1 and 10");
    }
    if (cfg->actuators.pulse_duration_ms < 1 || cfg->actuators.pulse_duration_ms > 100) {
        error("actuators.pulse_duration_ms", "Actuator pulse duration must be between 1 and 100 ms");
    }
    if (cfg->mission.rocket_name[0] == '\0') error("identity.rocket_name", "Rocket name is required");
    if (cfg->mission.launch_site[0] == '\0') error("identity.launch_site", "Launch site is required");
    if (!std::isfinite(cfg->mission.launch_site_altitude_m) || cfg->mission.launch_site_altitude_m < 0.0f || cfg->mission.launch_site_altitude_m > 6000.0f) {
        error("environment.launch_site_altitude_m", "Launch site altitude must be between 0 and 6000 m");
    }
    if (!std::isfinite(cfg->launch_site_temperature_c) || cfg->launch_site_temperature_c < -40.0f || cfg->launch_site_temperature_c > 85.0f) {
        error("environment.launch_site_temperature_c", "Launch site air temperature must be between -40 and 85 C");
    }
    if (!std::isfinite(cfg->mission.sea_level_pressure_hpa) || cfg->mission.sea_level_pressure_hpa < 850.0f || cfg->mission.sea_level_pressure_hpa > 1100.0f) {
        error("environment.sea_level_pressure_hpa", "Sea-level pressure must be between 850 and 1100 hPa");
    }
    if (!std::isfinite(cfg->flight.liftoff_accel_threshold_mps2) || cfg->flight.liftoff_accel_threshold_mps2 < 10.0f || cfg->flight.liftoff_accel_threshold_mps2 > 150.0f) {
        error("flight.liftoff_accel_threshold_mps2", "Liftoff acceleration threshold must be between 10 and 150 m/s^2");
    }
    if (cfg->flight.liftoff_timeout_ms < 20 || cfg->flight.liftoff_timeout_ms > 10000) {
        error("flight.liftoff_timeout_ms", "Liftoff timeout must be between 20 and 10000 ms");
    }
    if (cfg->flight.apogee_lockout_ms > 120000) error("flight.apogee_lockout_ms", "Apogee lockout must be at most 120000 ms");
    if (cfg->flight.drogue_apogee_timeout_ms > 120000) error("flight.drogue_apogee_timeout_ms", "Drogue apogee timeout must be at most 120000 ms");
    if (!std::isfinite(cfg->flight.main_altitude_threshold_m) || cfg->flight.main_altitude_threshold_m < 50.0f || cfg->flight.main_altitude_threshold_m > 1000.0f) {
        error("flight.main_altitude_threshold_m", "Main altitude must be between 50 and 1000 m");
    }
    if (cfg->flight.launch_to_ballistic_threshold_ms < 1 || cfg->flight.launch_to_ballistic_threshold_ms > 300000) {
        error("flight.launch_to_ballistic_threshold_ms", "Launch-to-ballistic timeout is outside firmware limits");
    }
    if (cfg->flight.launch_to_apogee_threshold_ms < 1 || cfg->flight.launch_to_apogee_threshold_ms > 300000) {
        error("flight.launch_to_apogee_threshold_ms", "Launch-to-apogee timeout is outside firmware limits");
    }
    if (!std::isfinite(cfg->flight.touchdown_altitude_threshold_m) || cfg->flight.touchdown_altitude_threshold_m < 0.0f || cfg->flight.touchdown_altitude_threshold_m > 200.0f) {
        error("flight.touchdown_altitude_threshold_m", "Touchdown altitude threshold must be between 0 and 200 m");
    }
    if (!std::isfinite(cfg->flight_transitions.burnout_velocity_drop_mps) ||
        cfg->flight_transitions.burnout_velocity_drop_mps < 0.5f ||
        cfg->flight_transitions.burnout_velocity_drop_mps > 100.0f) {
        error("flight.burnout_velocity_drop_mps", "Burnout velocity drop must be between 0.5 and 100 m/s");
    }
    if (!std::isfinite(cfg->flight_transitions.landing_vertical_velocity_threshold) ||
        cfg->flight_transitions.landing_vertical_velocity_threshold < 0.1f ||
        cfg->flight_transitions.landing_vertical_velocity_threshold > 20.0f) {
        error("flight.landing_vertical_velocity_threshold", "Landing barometric vertical-speed limit must be between 0.1 and 20 m/s");
    }
    if (!std::isfinite(cfg->flight_transitions.landing_acceleration_threshold) ||
        cfg->flight_transitions.landing_acceleration_threshold < 0.1f ||
        cfg->flight_transitions.landing_acceleration_threshold > 20.0f) {
        error("flight.landing_acceleration_threshold", "Landing IMU acceleration tolerance must be between 0.1 and 20 m/s^2");
    }
    if (cfg->flight_transitions.landing_stability_ms < 500 ||
        cfg->flight_transitions.landing_stability_ms > 30000) {
        error("flight.landing_stability_ms", "Landing stability time must be between 500 and 30000 ms");
    }
    if (cfg->telemetry.period_ms < 100 || cfg->telemetry.period_ms > 10000) {
        error("telemetry.telemetry_period_ms", "Telemetry period must be between 100 and 10000 ms");
    }
    validate_airbrakes(cfg->airbrakes, error, warning);
    if (cfg->altitude.filter_window < 1 || cfg->altitude.filter_window > ALTITUDE_FILTER_MAX_WINDOW) error("altitude.filter_window", "Altitude filter window must be between 1 and 31");
    if (!std::isfinite(cfg->altitude.max_pressure_rate_pa_per_s) || cfg->altitude.max_pressure_rate_pa_per_s < 1000.0f || cfg->altitude.max_pressure_rate_pa_per_s > 200000.0f) error("altitude.max_pressure_rate_pa_per_s", "Pressure slew rate must be between 1000 and 200000 Pa/s");
    if (!std::isfinite(cfg->altitude.apogee_sample_rate_hz) || cfg->altitude.apogee_sample_rate_hz < 1.0f || cfg->altitude.apogee_sample_rate_hz > 200.0f) error("altitude.apogee_sample_rate_hz", "Apogee sample rate must be between 1 and 200 Hz");
    if (!std::isfinite(cfg->altitude.apogee_trigger_velocity_mps) || cfg->altitude.apogee_trigger_velocity_mps < -20.0f || cfg->altitude.apogee_trigger_velocity_mps > 20.0f) error("altitude.apogee_trigger_velocity_mps", "Apogee trigger velocity must be between -20 and 20 m/s");
    if (cfg->altitude.apogee_confirmation_windows < 1 || cfg->altitude.apogee_confirmation_windows > 10) error("altitude.apogee_confirmation_windows", "Apogee confirmation must be between 1 and 10 consecutive samples");
    if (cfg->altitude.selected_barometer < 1 || cfg->altitude.selected_barometer > 2) error("altitude.selected_barometer", "Selected barometer must be 1 or 2");
    if (cfg->calibration.timeout_ms < 1000 || cfg->calibration.timeout_ms > 120000) error("calibration.timeout_ms", "Calibration timeout must be between 1 and 120 seconds");
    if (cfg->calibration.barometer_samples < 1 || cfg->calibration.barometer_samples > 1000) error("calibration.barometer_samples", "Barometer calibration samples must be between 1 and 1000");
    if (cfg->calibration.temperature_samples < 1 || cfg->calibration.temperature_samples > 1000) error("calibration.temperature_samples", "Temperature samples must be between 1 and 1000");
    if (cfg->recovery.mode > RecoveryMode::TwoParachuteMode) error("recovery.mode", "Recovery mode is invalid");

    if (!std::isfinite(cfg->kalman.sigma_acc) || cfg->kalman.sigma_acc < 0.01f || cfg->kalman.sigma_acc > 50.0f)  error("kalman.sigma_acc", "Accelerometer noise must be between 0.01 and 50 m/s^2");
    if (!std::isfinite(cfg->kalman.sigma_baro) || cfg->kalman.sigma_baro < 0.1f || cfg->kalman.sigma_baro > 500.0f) error("kalman.sigma_baro", "Barometer noise must be between 0.1 and 500 Pa");
    if (!std::isfinite(cfg->kalman.sigma_bias) || cfg->kalman.sigma_bias < 1e-4f || cfg->kalman.sigma_bias > 5.0f) error("kalman.sigma_bias", "Bias random walk must be between 1e-4 and 5.0 m/s^2/sqrt(s)");
    if (!std::isfinite(cfg->kalman.P0_h) || cfg->kalman.P0_h < 1e-6f || cfg->kalman.P0_h > 1.0e4f) error("kalman.P0_h", "Initial altitude variance must be between 1e-6 and 1e4 m^2");
    if (!std::isfinite(cfg->kalman.P0_v) || cfg->kalman.P0_v < 1e-6f || cfg->kalman.P0_v > 1.0e4f) error("kalman.P0_v", "Initial velocity variance must be between 1e-6 and 1e4 (m/s)^2");
    if (!std::isfinite(cfg->kalman.P0_bias) || cfg->kalman.P0_bias < 1e-6f || cfg->kalman.P0_bias > 100.0f) error("kalman.P0_bias", "Initial bias variance must be between 1e-6 and 100 (m/s^2)^2");  

    return has_error ? ESP_ERR_INVALID_ARG : ESP_OK;
}

/**
 * @brief Validate a config and collapse itemized validation to one reason.
 */
esp_err_t runtime_config_validate(const RuntimeConfig *cfg, char *reason, size_t reason_size)
{
    if (reason != nullptr && reason_size > 0) reason[0] = '\0';
    ValidationAccumulator acc{};
    acc.reason = reason;
    acc.reason_size = reason_size;
    runtime_config_validate_each(cfg, add_validation_item, &acc);
    if (acc.has_error) return ESP_ERR_INVALID_ARG;
    if (reason != nullptr && reason_size > 0) snprintf(reason, reason_size, "%s", "ok");
    return ESP_OK;
}

/**
 * @brief Persist a complete validated config snapshot to NVS.
 */
static esp_err_t persist_config(const RuntimeConfig *cfg)
{
    if (cfg == nullptr) return ESP_ERR_INVALID_ARG;

    // Persist whole-struct snapshots. This keeps the NVS contract simple and
    // lets checksum/schema validation reject old or partially written blobs.
    RuntimeConfig copy = *cfg;
    char reason[96];
    esp_err_t err = runtime_config_validate(&copy, reason, sizeof(reason));
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Refusing invalid config: %s", reason);
        return err;
    }
    update_checksum(&copy);

    nvs_handle_t handle;
    err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) return err;

    err = nvs_set_blob(handle, NVS_KEY_ACTIVE, &copy, sizeof(copy));
    if (err == ESP_OK) err = nvs_commit(handle);
    nvs_close(handle);

    if (err == ESP_OK) {
        portENTER_CRITICAL(&s_config_mux);
        s_active_config = copy;
        s_loaded = true;
        portEXIT_CRITICAL(&s_config_mux);
    }
    return err;
}

esp_err_t runtime_config_save(const RuntimeConfig *cfg)
{
    // This is the common write boundary for every normal RuntimeConfig setter.
    if (runtime_config_is_locked()) return ESP_ERR_INVALID_STATE;
    return persist_config(cfg);
}

esp_err_t runtime_config_record_flight_files(const char *flight_filename,
                                             const char *last_flight_filename)
{
    if (flight_filename == nullptr || last_flight_filename == nullptr) return ESP_ERR_INVALID_ARG;

    RuntimeConfig config;
    if (runtime_config_get(&config) != ESP_OK) return ESP_ERR_INVALID_STATE;
    snprintf(config.storage_logging.flight_filename,
             sizeof(config.storage_logging.flight_filename), "%s", flight_filename);
    snprintf(config.storage_logging.last_flight_filename,
             sizeof(config.storage_logging.last_flight_filename), "%s", last_flight_filename);
    config.config_revision++;

    // Recorder metadata is not a flight parameter. Persist only these two
    // internally generated fields without opening the normal locked write path.
    return persist_config(&config);
}

esp_err_t runtime_config_set_launch_site_temperature(float temperatureC)
{
    RuntimeConfig config;
    if (runtime_config_get(&config) != ESP_OK) return ESP_ERR_INVALID_STATE;
    config.launch_site_temperature_c = temperatureC;
    config.config_revision++;
    return runtime_config_save(&config);
}

/**
 * @brief Initialize the active config cache from NVS.
 */
esp_err_t runtime_config_init(IBoardHardware *board)
{
    // RuntimeConfig does not own the board. It only uses the interface to expose
    // read-only hardware metadata in JSON responses.
    s_board = board;

    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        RuntimeConfig cfg = runtime_config_defaults();
        return runtime_config_save(&cfg);
    }

    // Sized for the largest layout, so an older blob (schema 10 is larger than
    // the current one) is read whole instead of failing with a length error.
    StoredRuntimeConfig stored = {};
    size_t size = sizeof(stored);
    err = nvs_get_blob(handle, NVS_KEY_ACTIVE, &stored, &size);
    nvs_close(handle);

    if (err == ESP_OK && stored.current.schema_version != RUNTIME_CONFIG_SCHEMA_VERSION) {
        RuntimeConfig migrated;
        if (migrate_legacy_config(reinterpret_cast<const uint8_t *>(&stored), size, &migrated)) {
            ESP_LOGW(TAG, "Migrated runtime config schema %lu to %lu%s",
                     static_cast<unsigned long>(stored.current.schema_version),
                     static_cast<unsigned long>(RUNTIME_CONFIG_SCHEMA_VERSION),
                     stored.current.schema_version < 10 ? "; airbrake settings reset to defaults" : "");
            return runtime_config_save(&migrated);
        }
    }

    const RuntimeConfig cfg = stored.current;
    char reason[96];
    if (err != ESP_OK || size != sizeof(cfg) || !checksum_ok(&cfg) || runtime_config_validate(&cfg, reason, sizeof(reason)) != ESP_OK) {
        RuntimeConfig defaults = runtime_config_defaults();
        return runtime_config_save(&defaults);
    }

    portENTER_CRITICAL(&s_config_mux);
    s_active_config = cfg;
    s_loaded = true;
    s_flight_snapshot_valid = false;
    if (cfg.config_locked) {
        s_flight_snapshot = cfg;
        s_flight_snapshot_valid = true;
    }
    portEXIT_CRITICAL(&s_config_mux);
    return ESP_OK;
}

/**
 * @brief Copy the active config cache for callers that need a mutable value.
 */
esp_err_t runtime_config_get(RuntimeConfig *out)
{
    if (out == nullptr) return ESP_ERR_INVALID_ARG;
    portENTER_CRITICAL(&s_config_mux);
    if (!s_loaded) {
        portEXIT_CRITICAL(&s_config_mux);
        return ESP_ERR_INVALID_STATE;
    }
    *out = s_active_config;
    portEXIT_CRITICAL(&s_config_mux);
    return ESP_OK;
}

/**
 * @brief Check whether dashboard editing is disabled for flight.
 */
bool runtime_config_is_locked()
{
    portENTER_CRITICAL(&s_config_mux);
    const bool locked = s_loaded && s_active_config.config_locked;
    portEXIT_CRITICAL(&s_config_mux);
    return locked;
}

/**
 * @brief Return the task-facing config values.
 */
RuntimeConfig runtime_config_get_flight_snapshot()
{
    RuntimeConfig snapshot;
    bool loaded = false;
    portENTER_CRITICAL(&s_config_mux);
    loaded = s_loaded;
    if (s_flight_snapshot_valid) snapshot = s_flight_snapshot;
    else if (loaded) snapshot = s_active_config;
    portEXIT_CRITICAL(&s_config_mux);
    if (!loaded) snapshot = runtime_config_defaults();
    return snapshot;
}

uint32_t runtime_config_get_flight_revision()
{
    portENTER_CRITICAL(&s_config_mux);
    const uint32_t revision = s_flight_snapshot_valid
        ? s_flight_snapshot.config_revision
        : (s_loaded ? s_active_config.config_revision : 0);
    portEXIT_CRITICAL(&s_config_mux);
    return revision;
}

/**
 * @brief Restore config.h-backed defaults unless the config is locked.
 */
esp_err_t runtime_config_reset_defaults()
{
    if (runtime_config_is_locked()) return ESP_ERR_INVALID_STATE;
    RuntimeConfig cfg = runtime_config_defaults();
    RuntimeConfig active;
    if (runtime_config_get(&active) == ESP_OK) {
        cfg.config_revision = active.config_revision + 1;
        // Resetting operator settings must not reuse an existing flight filename.
        cfg.storage_logging = active.storage_logging;
    }
    return runtime_config_save(&cfg);
}

/**
 * @brief Clear the lock bit after the vehicle is no longer in active flight.
 */
esp_err_t runtime_config_unlock_after_recovery()
{
    if (!s_loaded) return ESP_ERR_INVALID_STATE;

    RuntimeConfig cfg;
    if (runtime_config_get(&cfg) != ESP_OK) return ESP_ERR_INVALID_STATE;
    cfg.config_locked = false;
    cfg.config_revision++;

    // Recovery unlock is intentionally the only write allowed while locked.
    esp_err_t err = persist_config(&cfg);
    if (err == ESP_OK) {
        portENTER_CRITICAL(&s_config_mux);
        s_flight_snapshot_valid = false;
        portEXIT_CRITICAL(&s_config_mux);
    }
    return err;
}

static const char *find_key(const char *json, const char *key)
{
    // Minimal parser for flat dashboard JSON. RuntimeConfig only accepts scalar
    // top-level fields; nested objects and arrays are intentionally ignored.
    char pattern[64];
    snprintf(pattern, sizeof(pattern), "\"%s\"", key);
    const char *p = strstr(json, pattern);
    if (p == nullptr) return nullptr;
    p += strlen(pattern);
    while (*p != '\0' && std::isspace(static_cast<unsigned char>(*p))) ++p;
    if (*p != ':') return nullptr;
    ++p;
    while (*p != '\0' && std::isspace(static_cast<unsigned char>(*p))) ++p;
    return p;
}

/**
 * @brief Read a flat JSON string field into a fixed-size C buffer.
 */
static bool json_get_string(const char *json, const char *key, char *out, size_t out_size)
{
    const char *p = find_key(json, key);
    if (p == nullptr || *p != '"' || out_size == 0) return false;
    ++p;
    size_t i = 0;
    while (*p != '\0' && *p != '"' && i + 1 < out_size) {
        if (*p == '\\') {
            ++p;
            if (*p == '"' || *p == '\\' || *p == '/') out[i++] = *p++;
            else if (*p == 'n') { out[i++] = '\n'; ++p; }
            else if (*p == 'r') { out[i++] = '\r'; ++p; }
            else if (*p == 't') { out[i++] = '\t'; ++p; }
            else return false;
        } else {
            out[i++] = *p++;
        }
    }
    out[i] = '\0';
    return *p == '"';
}

static bool json_escape_string(const char *input, char *out, size_t capacity)
{
    size_t written = 0;
    for (const unsigned char *p = reinterpret_cast<const unsigned char *>(input); *p; ++p) {
        const char *escape = *p == '"' ? "\\\"" : *p == '\\' ? "\\\\" :
                             *p == '\n' ? "\\n" : *p == '\r' ? "\\r" : *p == '\t' ? "\\t" : nullptr;
        if (*p < 0x20 && !escape) return false;
        const size_t length = escape ? 2 : 1;
        if (written + length >= capacity) return false;
        if (escape) { out[written++] = escape[0]; out[written++] = escape[1]; }
        else out[written++] = static_cast<char>(*p);
    }
    out[written] = '\0';
    return true;
}

/**
 * @brief Read a flat JSON floating-point field.
 */
static bool json_get_float(const char *json, const char *key, float *out)
{
    const char *p = find_key(json, key);
    if (p == nullptr || out == nullptr) return false;
    char *end = nullptr;
    float value = strtof(p, &end);
    if (end == p) return false;
    *out = value;
    return true;
}

/**
 * @brief Update a float only when the JSON field is present.
 */
static esp_err_t json_update_float_if_present(const char *json, const char *key, float *out)
{
    if (find_key(json, key) == nullptr) return ESP_OK;
    return json_get_float(json, key, out) ? ESP_OK : ESP_ERR_INVALID_ARG;
}

static esp_err_t json_update_uint_if_present(const char *json, const char *key, uint32_t *out)
{
    if (find_key(json, key) == nullptr || out == nullptr) return ESP_OK;
    const char *p = find_key(json, key);
    char *end = nullptr;
    unsigned long value = strtoul(p, &end, 10);
    if (end == p || value > UINT32_MAX) return ESP_ERR_INVALID_ARG;
    *out = static_cast<uint32_t>(value);
    return ESP_OK;
}

static esp_err_t json_update_recovery_mode_if_present(const char *json, RecoveryMode *out)
{
    if (find_key(json, "recovery_mode") == nullptr || out == nullptr) return ESP_OK;
    char value[24] = {};
    if (!json_get_string(json, "recovery_mode", value, sizeof(value))) return ESP_ERR_INVALID_ARG;
    if (strcmp(value, "one_parachute") == 0) *out = RecoveryMode::OneParachuteMode;
    else if (strcmp(value, "two_parachute") == 0) *out = RecoveryMode::TwoParachuteMode;
    else return ESP_ERR_INVALID_ARG;
    return ESP_OK;
}

/**
 * @brief Apply dashboard edits to the active config.
 */
esp_err_t runtime_config_update_from_json(const char *json, RuntimeConfig *updated_out)
{
    if (json == nullptr) return ESP_ERR_INVALID_ARG;
    RuntimeConfig cfg;
    esp_err_t err = runtime_config_get(&cfg);
    if (err != ESP_OK) return err;
    if (cfg.config_locked) return ESP_ERR_INVALID_STATE;

    // All persisted mission, flight, altitude, and recovery sections are
    // editable before the flight lock. Driver and transport details remain
    // outside RuntimeConfig.
    json_get_string(json, "rocket_name", cfg.mission.rocket_name, sizeof(cfg.mission.rocket_name));
    json_get_string(json, "launch_site", cfg.mission.launch_site, sizeof(cfg.mission.launch_site));
    json_get_string(json, "operator_note", cfg.mission.operator_note, sizeof(cfg.mission.operator_note));
    if (json_update_float_if_present(json, "launch_site_altitude_m", &cfg.mission.launch_site_altitude_m) != ESP_OK) return ESP_ERR_INVALID_ARG;
    if (json_update_float_if_present(json, "launch_site_temperature_c", &cfg.launch_site_temperature_c) != ESP_OK) return ESP_ERR_INVALID_ARG;
    if (json_update_float_if_present(json, "sea_level_pressure_hpa", &cfg.mission.sea_level_pressure_hpa) != ESP_OK) return ESP_ERR_INVALID_ARG;
    if (json_update_float_if_present(json, "main_altitude_threshold_m", &cfg.flight.main_altitude_threshold_m) != ESP_OK) return ESP_ERR_INVALID_ARG;
    if (json_update_float_if_present(json, "liftoff_accel_threshold_mps2", &cfg.flight.liftoff_accel_threshold_mps2) != ESP_OK) return ESP_ERR_INVALID_ARG;
    if (json_update_uint_if_present(json, "liftoff_timeout_ms", &cfg.flight.liftoff_timeout_ms) != ESP_OK) return ESP_ERR_INVALID_ARG;
    if (json_update_uint_if_present(json, "apogee_lockout_ms", &cfg.flight.apogee_lockout_ms) != ESP_OK) return ESP_ERR_INVALID_ARG;
    if (json_update_uint_if_present(json, "drogue_apogee_timeout_ms", &cfg.flight.drogue_apogee_timeout_ms) != ESP_OK) return ESP_ERR_INVALID_ARG;
    if (json_update_uint_if_present(json, "launch_to_ballistic_threshold_ms", &cfg.flight.launch_to_ballistic_threshold_ms) != ESP_OK) return ESP_ERR_INVALID_ARG;
    if (json_update_uint_if_present(json, "launch_to_apogee_threshold_ms", &cfg.flight.launch_to_apogee_threshold_ms) != ESP_OK) return ESP_ERR_INVALID_ARG;
    if (json_update_float_if_present(json, "touchdown_altitude_threshold_m", &cfg.flight.touchdown_altitude_threshold_m) != ESP_OK) return ESP_ERR_INVALID_ARG;
    if (json_update_float_if_present(json, "burnout_velocity_drop_mps", &cfg.flight_transitions.burnout_velocity_drop_mps) != ESP_OK) return ESP_ERR_INVALID_ARG;
    if (json_update_float_if_present(json, "landing_vertical_velocity_threshold", &cfg.flight_transitions.landing_vertical_velocity_threshold) != ESP_OK) return ESP_ERR_INVALID_ARG;
    if (json_update_float_if_present(json, "landing_acceleration_threshold", &cfg.flight_transitions.landing_acceleration_threshold) != ESP_OK) return ESP_ERR_INVALID_ARG;
    if (json_update_uint_if_present(json, "landing_stability_ms", &cfg.flight_transitions.landing_stability_ms) != ESP_OK) return ESP_ERR_INVALID_ARG;
    if (json_update_float_if_present(json, "airbrakes_opening_altitude_m", &cfg.airbrakes.opening_altitude_m) != ESP_OK) return ESP_ERR_INVALID_ARG;
    if (json_update_float_if_present(json, "airbrakes_target_apogee_m", &cfg.airbrakes.target_apogee_m) != ESP_OK) return ESP_ERR_INVALID_ARG;
    if (json_update_float_if_present(json, "airbrakes_dry_mass_kg", &cfg.airbrakes.dry_mass_kg) != ESP_OK) return ESP_ERR_INVALID_ARG;
    if (json_update_float_if_present(json, "airbrakes_reference_area_m2", &cfg.airbrakes.reference_area_m2) != ESP_OK) return ESP_ERR_INVALID_ARG;
    if (json_update_float_if_present(json, "airbrakes_prediction_dt_s", &cfg.airbrakes.prediction_dt_s) != ESP_OK) return ESP_ERR_INVALID_ARG;
    if (json_update_uint_if_present(json, "airbrakes_prediction_max_steps", &cfg.airbrakes.prediction_max_steps) != ESP_OK) return ESP_ERR_INVALID_ARG;
    if (json_update_uint_if_present(json, "altitude_filter_window", &cfg.altitude.filter_window) != ESP_OK) return ESP_ERR_INVALID_ARG;
    if (json_update_float_if_present(json, "altitude_max_pressure_rate_pa_per_s", &cfg.altitude.max_pressure_rate_pa_per_s) != ESP_OK) return ESP_ERR_INVALID_ARG;
    if (json_update_float_if_present(json, "apogee_sample_rate_hz", &cfg.altitude.apogee_sample_rate_hz) != ESP_OK) return ESP_ERR_INVALID_ARG;
    if (json_update_float_if_present(json, "apogee_trigger_velocity_mps", &cfg.altitude.apogee_trigger_velocity_mps) != ESP_OK) return ESP_ERR_INVALID_ARG;
    if (json_update_float_if_present(json, "kalman_sigma_acc", &cfg.kalman.sigma_acc) != ESP_OK) return ESP_ERR_INVALID_ARG;
    if (json_update_float_if_present(json, "kalman_sigma_baro", &cfg.kalman.sigma_baro) != ESP_OK) return ESP_ERR_INVALID_ARG;
    if (json_update_float_if_present(json, "kalman_sigma_bias", &cfg.kalman.sigma_bias) != ESP_OK) return ESP_ERR_INVALID_ARG;
    if (json_update_float_if_present(json, "kalman_p0_h", &cfg.kalman.P0_h) != ESP_OK) return ESP_ERR_INVALID_ARG;
    if (json_update_float_if_present(json, "kalman_p0_v", &cfg.kalman.P0_v) != ESP_OK) return ESP_ERR_INVALID_ARG;
    if (json_update_float_if_present(json, "kalman_p0_bias", &cfg.kalman.P0_bias) != ESP_OK) return ESP_ERR_INVALID_ARG;

    uint32_t apogeeConfirmationWindows = cfg.altitude.apogee_confirmation_windows;
    if (json_update_uint_if_present(json, "apogee_confirmation_windows", &apogeeConfirmationWindows) != ESP_OK || apogeeConfirmationWindows > UINT8_MAX) return ESP_ERR_INVALID_ARG;
    cfg.altitude.apogee_confirmation_windows = static_cast<uint8_t>(apogeeConfirmationWindows);
    uint32_t selectedBarometer = cfg.altitude.selected_barometer;
    if (json_update_uint_if_present(json, "selected_barometer", &selectedBarometer) != ESP_OK || selectedBarometer > UINT8_MAX) return ESP_ERR_INVALID_ARG;
    cfg.altitude.selected_barometer = static_cast<uint8_t>(selectedBarometer);
    if (json_update_recovery_mode_if_present(json, &cfg.recovery.mode) != ESP_OK) return ESP_ERR_INVALID_ARG;
    uint32_t actuatorPulseCount = cfg.actuators.pulse_count;
    if (json_update_uint_if_present(json, "actuator_pulse_count", &actuatorPulseCount) != ESP_OK ||
        actuatorPulseCount > UINT8_MAX) return ESP_ERR_INVALID_ARG;
    cfg.actuators.pulse_count = static_cast<uint8_t>(actuatorPulseCount);
    uint32_t actuatorPulseDurationMs = cfg.actuators.pulse_duration_ms;
    if (json_update_uint_if_present(json, "actuator_pulse_duration_ms", &actuatorPulseDurationMs) != ESP_OK ||
        actuatorPulseDurationMs > UINT16_MAX) return ESP_ERR_INVALID_ARG;
    cfg.actuators.pulse_duration_ms = static_cast<uint16_t>(actuatorPulseDurationMs);
    cfg.config_revision++;

    err = runtime_config_save(&cfg);
    if (err == ESP_OK && updated_out != nullptr) *updated_out = cfg;
    return err;
}

static bool import_string(const cJSON *root, const char *key, char *out, size_t size)
{
    const cJSON *item = cJSON_GetObjectItemCaseSensitive(root, key);
    if (!cJSON_IsString(item) || item->valuestring == nullptr) return false;
    const size_t length = strlen(item->valuestring);
    if (length >= size) return false;
    for (size_t i = 0; i < length; ++i) {
        const unsigned char ch = static_cast<unsigned char>(item->valuestring[i]);
        if (ch < 0x20 && ch != '\n' && ch != '\r' && ch != '\t') return false;
    }
    memcpy(out, item->valuestring, length + 1);
    return true;
}

static bool import_float(const cJSON *root, const char *key, float *out)
{
    const cJSON *item = cJSON_GetObjectItemCaseSensitive(root, key);
    if (!cJSON_IsNumber(item) || !std::isfinite(item->valuedouble) ||
        item->valuedouble < -std::numeric_limits<float>::max() ||
        item->valuedouble > std::numeric_limits<float>::max()) return false;
    *out = static_cast<float>(item->valuedouble);
    return true;
}

template <typename T>
static bool import_uint(const cJSON *root, const char *key, T *out)
{
    const cJSON *item = cJSON_GetObjectItemCaseSensitive(root, key);
    if (!cJSON_IsNumber(item) || !std::isfinite(item->valuedouble) ||
        item->valuedouble < 0 || item->valuedouble > std::numeric_limits<T>::max() ||
        std::trunc(item->valuedouble) != item->valuedouble) return false;
    *out = static_cast<T>(item->valuedouble);
    return true;
}

static bool json_has_nul_escape(const char *json)
{
    bool in_string = false;
    for (const char *p = json; *p != '\0'; ++p) {
        if (*p == '"') in_string = !in_string;
        else if (in_string && *p == '\\') {
            if (p[1] == 'u' && strncmp(p + 2, "0000", 4) == 0) return true;
            if (p[1] != '\0') ++p;
        }
    }
    return false;
}

/** Restore all configurable NVS fields without replaying device-owned flight state. */
esp_err_t runtime_config_import_from_json(const char *json, RuntimeConfig *updated_out)
{
    if (json == nullptr || json_has_nul_escape(json)) return ESP_ERR_INVALID_ARG;
    RuntimeConfig cfg;
    esp_err_t err = runtime_config_get(&cfg);
    if (err != ESP_OK) return err;
    if (cfg.config_locked) return ESP_ERR_INVALID_STATE;

    cJSON *root = cJSON_ParseWithOpts(json, nullptr, true);
    if (root == nullptr) return ESP_ERR_INVALID_ARG;
    const cJSON *mode = cJSON_GetObjectItemCaseSensitive(root, "recovery_mode");
    const char *mode_name = cJSON_IsString(mode) ? mode->valuestring : nullptr;
    // One schema key and 43 persisted values. Reject missing, duplicate, and extra fields.
    bool valid = cJSON_IsObject(root) && cJSON_GetArraySize(root) == 44 &&
        import_uint(root, "schema_version", &cfg.schema_version) &&
        import_string(root, "rocket_name", cfg.mission.rocket_name, sizeof(cfg.mission.rocket_name)) &&
        import_string(root, "launch_site", cfg.mission.launch_site, sizeof(cfg.mission.launch_site)) &&
        import_string(root, "operator_note", cfg.mission.operator_note, sizeof(cfg.mission.operator_note)) &&
        import_float(root, "launch_site_altitude_m", &cfg.mission.launch_site_altitude_m) &&
        import_float(root, "launch_site_temperature_c", &cfg.launch_site_temperature_c) &&
        import_float(root, "sea_level_pressure_hpa", &cfg.mission.sea_level_pressure_hpa) &&
        import_float(root, "liftoff_accel_threshold_mps2", &cfg.flight.liftoff_accel_threshold_mps2) &&
        import_uint(root, "liftoff_timeout_ms", &cfg.flight.liftoff_timeout_ms) &&
        import_uint(root, "apogee_lockout_ms", &cfg.flight.apogee_lockout_ms) &&
        import_uint(root, "drogue_apogee_timeout_ms", &cfg.flight.drogue_apogee_timeout_ms) &&
        import_uint(root, "launch_to_ballistic_threshold_ms", &cfg.flight.launch_to_ballistic_threshold_ms) &&
        import_float(root, "burnout_velocity_drop_mps", &cfg.flight_transitions.burnout_velocity_drop_mps) &&
        import_uint(root, "launch_to_apogee_threshold_ms", &cfg.flight.launch_to_apogee_threshold_ms) &&
        import_float(root, "main_altitude_threshold_m", &cfg.flight.main_altitude_threshold_m) &&
        import_float(root, "touchdown_altitude_threshold_m", &cfg.flight.touchdown_altitude_threshold_m) &&
        import_float(root, "landing_vertical_velocity_threshold", &cfg.flight_transitions.landing_vertical_velocity_threshold) &&
        import_float(root, "landing_acceleration_threshold", &cfg.flight_transitions.landing_acceleration_threshold) &&
        import_uint(root, "landing_stability_ms", &cfg.flight_transitions.landing_stability_ms) &&
        import_uint(root, "telemetry_period_ms", &cfg.telemetry.period_ms) &&
        import_float(root, "airbrakes_opening_altitude_m", &cfg.airbrakes.opening_altitude_m) &&
        import_float(root, "airbrakes_target_apogee_m", &cfg.airbrakes.target_apogee_m) &&
        import_float(root, "airbrakes_dry_mass_kg", &cfg.airbrakes.dry_mass_kg) &&
        import_float(root, "airbrakes_reference_area_m2", &cfg.airbrakes.reference_area_m2) &&
        import_float(root, "airbrakes_prediction_dt_s", &cfg.airbrakes.prediction_dt_s) &&
        import_uint(root, "airbrakes_prediction_max_steps", &cfg.airbrakes.prediction_max_steps) &&
        import_uint(root, "altitude_filter_window", &cfg.altitude.filter_window) &&
        import_float(root, "altitude_max_pressure_rate_pa_per_s", &cfg.altitude.max_pressure_rate_pa_per_s) &&
        import_float(root, "apogee_sample_rate_hz", &cfg.altitude.apogee_sample_rate_hz) &&
        import_float(root, "apogee_trigger_velocity_mps", &cfg.altitude.apogee_trigger_velocity_mps) &&
        import_uint(root, "apogee_confirmation_windows", &cfg.altitude.apogee_confirmation_windows) &&
        import_uint(root, "selected_barometer", &cfg.altitude.selected_barometer) &&
        import_uint(root, "calibration_timeout_ms", &cfg.calibration.timeout_ms) &&
        import_uint(root, "barometer_calibration_samples", &cfg.calibration.barometer_samples) &&
        import_uint(root, "temperature_calibration_samples", &cfg.calibration.temperature_samples) &&
        import_float(root, "kalman_sigma_acc", &cfg.kalman.sigma_acc) &&
        import_float(root, "kalman_sigma_baro", &cfg.kalman.sigma_baro) &&
        import_float(root, "kalman_sigma_bias", &cfg.kalman.sigma_bias) &&
        import_float(root, "kalman_p0_h", &cfg.kalman.P0_h) &&
        import_float(root, "kalman_p0_v", &cfg.kalman.P0_v) &&
        import_float(root, "kalman_p0_bias", &cfg.kalman.P0_bias) &&
        mode_name != nullptr &&
        (strcmp(mode_name, "one_parachute") == 0 || strcmp(mode_name, "two_parachute") == 0) &&
        import_uint(root, "actuator_pulse_count", &cfg.actuators.pulse_count) &&
        import_uint(root, "actuator_pulse_duration_ms", &cfg.actuators.pulse_duration_ms);
    if (valid) {
        cfg.recovery.mode = strcmp(mode_name, "one_parachute") == 0
            ? RecoveryMode::OneParachuteMode : RecoveryMode::TwoParachuteMode;
    }
    cJSON_Delete(root);
    if (!valid || cfg.schema_version != runtime_config_defaults().schema_version) return ESP_ERR_INVALID_ARG;

    cfg.config_revision++;
    err = runtime_config_save(&cfg);
    if (err == ESP_OK && updated_out != nullptr) err = runtime_config_get(updated_out);
    return err;
}

/**
 * @brief Build the dashboard runtime/config response.
 */
esp_err_t runtime_config_to_json(const RuntimeConfig *cfg, char *out, size_t out_size)
{
    if (cfg == nullptr || out == nullptr) return ESP_ERR_INVALID_ARG;

    char rocketNameJson[sizeof(cfg->mission.rocket_name) * 2 + 1];
    char launchSiteJson[sizeof(cfg->mission.launch_site) * 2 + 1];
    char operatorNoteJson[sizeof(cfg->mission.operator_note) * 2 + 1];
    if (!json_escape_string(cfg->mission.rocket_name, rocketNameJson, sizeof(rocketNameJson)) ||
        !json_escape_string(cfg->mission.launch_site, launchSiteJson, sizeof(launchSiteJson)) ||
        !json_escape_string(cfg->mission.operator_note, operatorNoteJson, sizeof(operatorNoteJson))) {
        return ESP_ERR_INVALID_ARG;
    }

    const char *board_name = s_board != nullptr ? s_board->get_board_name() : "unknown";
    const int i2c_sda_pin = s_board != nullptr ? gpio_to_int(s_board->get_i2c_sda_pin()) : -1;
    const int i2c_scl_pin = s_board != nullptr ? gpio_to_int(s_board->get_i2c_scl_pin()) : -1;
    const int spi_mosi_pin = s_board != nullptr ? gpio_to_int(s_board->get_spi_mosi_pin()) : -1;
    const int spi_miso_pin = s_board != nullptr ? gpio_to_int(s_board->get_spi_miso_pin()) : -1;
    const int spi_clk_pin = s_board != nullptr ? gpio_to_int(s_board->get_spi_clk_pin()) : -1;
    const int flash_cs_pin = s_board != nullptr ? gpio_to_int(s_board->get_flash_cs_pin()) : -1;
    const int barometer_cs_pin = s_board != nullptr ? gpio_to_int(s_board->get_barometer_cs_pin()) : -1;
    const int barometer2_cs_pin = s_board != nullptr ? gpio_to_int(s_board->get_barometer2_cs_pin()) : -1;
    const int lora_aux_pin = s_board != nullptr ? gpio_to_int(s_board->get_lora_aux_pin()) : -1;
    const int lora_tx_pin = s_board != nullptr ? gpio_to_int(s_board->get_lora_tx_pin()) : -1;
    const int lora_rx_pin = s_board != nullptr ? gpio_to_int(s_board->get_lora_rx_pin()) : -1;
    const int lora_m0_pin = s_board != nullptr ? gpio_to_int(s_board->get_lora_m0_pin()) : -1;
    const int lora_m1_pin = s_board != nullptr ? gpio_to_int(s_board->get_lora_m1_pin()) : -1;
    const int main_actuator_pin = s_board != nullptr ? gpio_to_int(s_board->get_main_actuator_pin()) : -1;
    const int drogue_actuator_pin = s_board != nullptr ? gpio_to_int(s_board->get_drogue_actuator_pin()) : -1;
    const unsigned bno055_i2c_addr = s_board != nullptr ? static_cast<unsigned>(s_board->get_bno055_i2c_address()) : 0;
    const char *recovery_mode = recovery_mode_to_string(static_cast<RecoveryMode>(cfg->recovery.mode));

    // Read-only summary of the compiled-in Cd table (airbrakes_cd_table.csv).
    // The message text contains no quotes, so it embeds in JSON as is.
    // Room for "INVALID: " plus a full AeroTableLoad::error.
    char aeroSummary[sizeof("INVALID: ") + sizeof(AeroTableLoad::error)];
    const AeroTableLoad &aero = embeddedAeroTable();
    if (aero.ok) {
        const AirbrakesController::AeroTable &t = aero.table;
        snprintf(aeroSummary, sizeof(aeroSummary), "%u openings (%.4g-%.4g %%) x %u Mach (%.4g-%.4g)%s",
                 static_cast<unsigned>(t.opening_count),
                 static_cast<double>(t.opening_bp_pct[0]), static_cast<double>(t.opening_bp_pct[t.opening_count - 1]),
                 static_cast<unsigned>(t.mach_count),
                 static_cast<double>(t.mach_bp[0]), static_cast<double>(t.mach_bp[t.mach_count - 1]),
                 aero.monotonic ? "" : ", Cd decreases with opening somewhere");
    } else {
        snprintf(aeroSummary, sizeof(aeroSummary), "INVALID: %s", aero.error);
    }

    int n = snprintf(out, out_size,
        "{\"ok\":true,\"schema_version\":%lu,\"config_revision\":%lu,\"checksum\":%lu,"
        "\"config_locked\":%s,\"flight_log_filename\":\"%s\",\"last_flight_log_filename\":\"%s\","
        "\"rocket_name\":\"%s\",\"launch_site\":\"%s\",\"operator_note\":\"%s\","
        "\"launch_site_altitude_m\":%.9g,\"launch_site_temperature_c\":%.9g,\"sea_level_pressure_hpa\":%.9g,"
        "\"liftoff_accel_threshold_mps2\":%.9g,\"liftoff_timeout_ms\":%lu,"
        "\"apogee_lockout_ms\":%lu,\"drogue_apogee_timeout_ms\":%lu,"
        "\"main_altitude_threshold_m\":%.9g,"
        "\"launch_to_ballistic_threshold_ms\":%lu,\"launch_to_apogee_threshold_ms\":%lu,"
        "\"touchdown_altitude_threshold_m\":%.9g,"
        "\"burnout_velocity_drop_mps\":%.9g,\"landing_vertical_velocity_threshold\":%.9g,"
        "\"landing_acceleration_threshold\":%.9g,\"landing_stability_ms\":%lu,"
        "\"telemetry_period_ms\":%lu,"
        "\"airbrakes_opening_altitude_m\":%.9g,\"airbrakes_target_apogee_m\":%.9g,"
        "\"airbrakes_dry_mass_kg\":%.9g,\"airbrakes_reference_area_m2\":%.9g,"
        "\"airbrakes_prediction_dt_s\":%.9g,\"airbrakes_prediction_max_steps\":%lu,"
        "\"airbrakes_cd_table\":\"%s\","
        "\"altitude_filter_window\":%lu,\"altitude_max_pressure_rate_pa_per_s\":%.9g,"
        "\"apogee_sample_rate_hz\":%.9g,\"apogee_trigger_velocity_mps\":%.9g,\"apogee_confirmation_windows\":%u,"
        "\"kalman_sigma_acc\":%.9g,\"kalman_sigma_baro\":%.9g,\"kalman_sigma_bias\":%.9g,\"kalman_p0_h\":%.9g,\"kalman_p0_v\":%.9g,\"kalman_p0_bias\":%.9g,"
        "\"selected_barometer\":%u,\"calibration_timeout_ms\":%lu,"
        "\"barometer_calibration_samples\":%lu,\"temperature_calibration_samples\":%lu,"
        "\"ms56_i2c_addr_1\":\"0x%02X\",\"ms56_i2c_addr_2\":\"0x%02X\",\"bno055_i2c_addr\":\"0x%02X\","
        "\"lora_channel\":%u,\"lora_addh\":\"0x%02X\",\"lora_addl\":\"0x%02X\",\"lora_receiver_addh\":\"0x%02X\",\"lora_receiver_addl\":\"0x%02X\","
        "\"recovery_mode\":\"%s\",\"actuator_pulse_count\":%u,\"actuator_pulse_duration_ms\":%u,"
        "\"board_name\":\"%s\",\"i2c_sda_pin\":%d,\"i2c_scl_pin\":%d,"
        "\"spi_mosi_pin\":%d,\"spi_miso_pin\":%d,\"spi_clk_pin\":%d,"
        "\"flash_cs_pin\":%d,\"barometer_cs_pin\":%d,\"barometer2_cs_pin\":%d,"
        "\"lora_aux_pin\":%d,\"lora_tx_pin\":%d,\"lora_rx_pin\":%d,\"lora_m0_pin\":%d,\"lora_m1_pin\":%d,"
        "\"main_actuator_pin\":%d,\"drogue_actuator_pin\":%d}",
        static_cast<unsigned long>(cfg->schema_version),
        static_cast<unsigned long>(cfg->config_revision),
        static_cast<unsigned long>(cfg->checksum),
        cfg->config_locked ? "true" : "false",
        cfg->storage_logging.flight_filename,
        cfg->storage_logging.last_flight_filename,
        rocketNameJson, launchSiteJson, operatorNoteJson,
        static_cast<double>(cfg->mission.launch_site_altitude_m),
        static_cast<double>(cfg->launch_site_temperature_c),
        static_cast<double>(cfg->mission.sea_level_pressure_hpa),
        static_cast<double>(cfg->flight.liftoff_accel_threshold_mps2),
        static_cast<unsigned long>(cfg->flight.liftoff_timeout_ms),
        static_cast<unsigned long>(cfg->flight.apogee_lockout_ms),
        static_cast<unsigned long>(cfg->flight.drogue_apogee_timeout_ms),
        static_cast<double>(cfg->flight.main_altitude_threshold_m),
        static_cast<unsigned long>(cfg->flight.launch_to_ballistic_threshold_ms),
        static_cast<unsigned long>(cfg->flight.launch_to_apogee_threshold_ms),
        static_cast<double>(cfg->flight.touchdown_altitude_threshold_m),
        static_cast<double>(cfg->flight_transitions.burnout_velocity_drop_mps),
        static_cast<double>(cfg->flight_transitions.landing_vertical_velocity_threshold),
        static_cast<double>(cfg->flight_transitions.landing_acceleration_threshold),
        static_cast<unsigned long>(cfg->flight_transitions.landing_stability_ms),
        static_cast<unsigned long>(cfg->telemetry.period_ms),
        static_cast<double>(cfg->airbrakes.opening_altitude_m),
        static_cast<double>(cfg->airbrakes.target_apogee_m),
        static_cast<double>(cfg->airbrakes.dry_mass_kg),
        static_cast<double>(cfg->airbrakes.reference_area_m2),
        static_cast<double>(cfg->airbrakes.prediction_dt_s),
        static_cast<unsigned long>(cfg->airbrakes.prediction_max_steps),
        aeroSummary,
        static_cast<unsigned long>(cfg->altitude.filter_window),
        static_cast<double>(cfg->altitude.max_pressure_rate_pa_per_s),
        static_cast<double>(cfg->altitude.apogee_sample_rate_hz),
        static_cast<double>(cfg->altitude.apogee_trigger_velocity_mps),
        static_cast<unsigned>(cfg->altitude.apogee_confirmation_windows),
        static_cast<double>(cfg->kalman.sigma_acc),
        static_cast<double>(cfg->kalman.sigma_baro),
        static_cast<double>(cfg->kalman.sigma_bias),
        static_cast<double>(cfg->kalman.P0_h),
        static_cast<double>(cfg->kalman.P0_v),
        static_cast<double>(cfg->kalman.P0_bias),
        static_cast<unsigned>(cfg->altitude.selected_barometer),
        static_cast<unsigned long>(cfg->calibration.timeout_ms),
        static_cast<unsigned long>(cfg->calibration.barometer_samples),
        static_cast<unsigned long>(cfg->calibration.temperature_samples),
        MS56_I2C_ADDR_1, MS56_I2C_ADDR_2, bno055_i2c_addr,
        LORA_CHANNEL, LORA_ADDH, LORA_ADDL, LORA_RECEIVER_ADDH, LORA_RECEIVER_ADDL,
        recovery_mode,
        static_cast<unsigned>(cfg->actuators.pulse_count),
        static_cast<unsigned>(cfg->actuators.pulse_duration_ms),
        board_name,
        i2c_sda_pin, i2c_scl_pin,
        spi_mosi_pin, spi_miso_pin, spi_clk_pin,
        flash_cs_pin, barometer_cs_pin, barometer2_cs_pin,
        lora_aux_pin, lora_tx_pin, lora_rx_pin, lora_m0_pin, lora_m1_pin,
        main_actuator_pin, drogue_actuator_pin
    );
    return (n > 0 && static_cast<size_t>(n) < out_size) ? ESP_OK : ESP_ERR_NO_MEM;
}

/**
 * @brief Emit metadata used by Ground Services to render and validate fields.
 *
 * The schema combines editable RuntimeConfig fields, read-only compile-time
 * values from config.h, and read-only board hardware values supplied through
 * IBoardHardware. Only editable RuntimeConfig fields are accepted by
 * runtime_config_update_from_json() and persisted back to NVS.
 */
const char *runtime_config_schema_json()
{
    // A single string kept in flash, the dashboard response is sent
    // straight from here, so adding fields never needs a bigger RAM buffer.
    static const char kSchema[] =
        "{\"ok\":true,\"fields\":["
        "{\"key\":\"rocket_name\",\"label\":\"Rocket name\",\"group\":\"Identity\",\"source\":\"RuntimeConfig / NVS\",\"editable\":true,\"locked_after_ready\":true,\"description\":\"Mission display name.\"},"
        "{\"key\":\"launch_site\",\"label\":\"Launch site\",\"group\":\"Identity\",\"source\":\"RuntimeConfig / NVS\",\"editable\":true,\"locked_after_ready\":true,\"description\":\"Human-readable launch location.\"},"
        "{\"key\":\"operator_note\",\"label\":\"Operator note\",\"group\":\"Identity\",\"source\":\"RuntimeConfig / NVS\",\"editable\":true,\"locked_after_ready\":true,\"description\":\"Short mission note stored with the configuration.\"},"
        "{\"key\":\"launch_site_altitude_m\",\"label\":\"Launch site altitude\",\"group\":\"Environment\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"m ASL\",\"editable\":true,\"locked_after_ready\":true,\"min\":0,\"max\":6000,\"description\":\"Launch site elevation above sea level.\"},"
        "{\"key\":\"launch_site_temperature_c\",\"label\":\"Launch site air temperature\",\"group\":\"Environment\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"C\",\"editable\":true,\"locked_after_ready\":true,\"min\":-40,\"max\":85,\"description\":\"Used for altitude. Filled from the barometer at every boot, which reads warmer than the air: correct it with a thermometer.\"},"
        "{\"key\":\"sea_level_pressure_hpa\",\"label\":\"Sea-level pressure\",\"group\":\"Environment\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"hPa\",\"editable\":true,\"locked_after_ready\":true,\"min\":850,\"max\":1100,\"description\":\"QNH reference for altitude calculations.\"},"
        "{\"key\":\"liftoff_accel_threshold_mps2\",\"label\":\"Liftoff acceleration threshold\",\"group\":\"Mission Flight\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"m/s^2\",\"editable\":true,\"locked_after_ready\":true,\"min\":10,\"max\":150,\"description\":\"Acceleration magnitude required before liftoff timing starts.\"},"
        "{\"key\":\"liftoff_timeout_ms\",\"label\":\"Liftoff debounce\",\"group\":\"Mission Flight\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"ms\",\"editable\":true,\"locked_after_ready\":true,\"min\":20,\"max\":10000,\"description\":\"Time the liftoff acceleration threshold must remain exceeded.\"},"
        "{\"key\":\"apogee_lockout_ms\",\"label\":\"Apogee lockout\",\"group\":\"Mission Flight\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"ms\",\"editable\":true,\"locked_after_ready\":true,\"min\":0,\"max\":120000,\"description\":\"Time after liftoff during which sensor apogee detection is ignored.\"},"
        "{\"key\":\"drogue_apogee_timeout_ms\",\"label\":\"Drogue apogee delay\",\"group\":\"Mission Flight\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"ms\",\"editable\":true,\"locked_after_ready\":true,\"min\":0,\"max\":120000,\"description\":\"Delay before drogue-ready transition after apogee.\"},"
        "{\"key\":\"launch_to_ballistic_threshold_ms\",\"label\":\"Launch-to-ballistic timeout\",\"group\":\"Mission Flight\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"ms\",\"editable\":true,\"locked_after_ready\":true,\"min\":1,\"max\":300000,\"description\":\"Timeout for accelerated-flight exit.\"},"
        "{\"key\":\"burnout_velocity_drop_mps\",\"label\":\"Burnout velocity drop\",\"group\":\"Mission Flight\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"m/s\",\"editable\":true,\"locked_after_ready\":true,\"min\":0.5,\"max\":100,\"description\":\"Velocity decrease from the accelerated-flight peak required to detect burnout.\"},"
        "{\"key\":\"launch_to_apogee_threshold_ms\",\"label\":\"Launch-to-apogee timeout\",\"group\":\"Mission Flight\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"ms\",\"editable\":true,\"locked_after_ready\":true,\"min\":1,\"max\":300000,\"description\":\"Maximum time to apogee detection.\"},"
        "{\"key\":\"main_altitude_threshold_m\",\"label\":\"Main deployment altitude\",\"group\":\"Mission Flight\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"m AGL\",\"editable\":true,\"locked_after_ready\":true,\"min\":50,\"max\":1000,\"description\":\"Altitude below which the main parachute may deploy.\"},"
        "{\"key\":\"touchdown_altitude_threshold_m\",\"label\":\"Touchdown altitude threshold\",\"group\":\"Mission Flight\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"m AGL\",\"editable\":true,\"locked_after_ready\":true,\"min\":0,\"max\":200,\"description\":\"Altitude threshold used by touchdown logic.\"},"
        "{\"key\":\"landing_vertical_velocity_threshold\",\"label\":\"Landing vertical-speed limit (barometer)\",\"group\":\"Mission Flight\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"m/s\",\"editable\":true,\"locked_after_ready\":true,\"min\":0.1,\"max\":20,\"description\":\"Maximum absolute barometric vertical speed; must remain below this limit with IMU stability for the configured duration.\"},"
        "{\"key\":\"landing_acceleration_threshold\",\"label\":\"Landing acceleration tolerance (IMU)\",\"group\":\"Mission Flight\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"m/s^2\",\"editable\":true,\"locked_after_ready\":true,\"min\":0.1,\"max\":20,\"description\":\"Maximum deviation of IMU acceleration magnitude from 9.81 m/s^2; must remain below this limit with barometric stability for the configured duration.\"},"
        "{\"key\":\"landing_stability_ms\",\"label\":\"Landing stability time\",\"group\":\"Mission Flight\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"ms\",\"editable\":true,\"locked_after_ready\":true,\"min\":500,\"max\":30000,\"description\":\"Continuous stable time required before recovery.\"},"
        "{\"key\":\"telemetry_period_ms\",\"label\":\"Telemetry period\",\"group\":\"Telemetry\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"ms\",\"editable\":false,\"min\":100,\"max\":10000,\"description\":\"Telemetry transmit interval.\"},"
        "{\"key\":\"flight_log_filename\",\"label\":\"Incumbent flight file\",\"group\":\"Flight Recorder\",\"source\":\"RuntimeConfig / NVS\",\"editable\":false,\"description\":\"Filename prepared at boot for the next recording.\"},"
        "{\"key\":\"last_flight_log_filename\",\"label\":\"Last flight file\",\"group\":\"Flight Recorder\",\"source\":\"RuntimeConfig / NVS\",\"editable\":false,\"description\":\"Most recent flight file found while preparing the recorder.\"},"
        "{\"key\":\"airbrakes_opening_altitude_m\",\"label\":\"Opening altitude\",\"group\":\"Airbrakes\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"m AGL\",\"editable\":true,\"locked_after_ready\":true,\"min\":0,\"max\":20000,\"description\":\"Below this altitude the airbrake task does nothing; above it the predictive controller runs.\"},"
        "{\"key\":\"airbrakes_target_apogee_m\",\"label\":\"Target apogee\",\"group\":\"Airbrakes\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"m AGL\",\"editable\":true,\"locked_after_ready\":true,\"min\":100,\"max\":20000,\"description\":\"Apogee the predictive controller aims for.\"},"
        "{\"key\":\"airbrakes_dry_mass_kg\",\"label\":\"Dry mass\",\"group\":\"Airbrakes\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"kg\",\"editable\":true,\"locked_after_ready\":true,\"min\":0.1,\"max\":500,\"description\":\"Burnout mass used by the apogee prediction.\"},"
        "{\"key\":\"airbrakes_reference_area_m2\",\"label\":\"Reference area\",\"group\":\"Airbrakes\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"m^2\",\"editable\":true,\"locked_after_ready\":true,\"min\":0.0001,\"max\":1,\"description\":\"Aerodynamic reference area the Cd table is normalized to.\"},"
        "{\"key\":\"airbrakes_prediction_dt_s\",\"label\":\"Prediction step\",\"group\":\"Airbrakes\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"s\",\"editable\":true,\"locked_after_ready\":true,\"min\":0.01,\"max\":0.2,\"description\":\"Euler integration step of the apogee prediction.\"},"
        "{\"key\":\"airbrakes_prediction_max_steps\",\"label\":\"Prediction max steps\",\"group\":\"Airbrakes\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"steps\",\"editable\":true,\"locked_after_ready\":true,\"min\":10,\"max\":10000,\"description\":\"Maximum integration steps per candidate opening.\"},"
        "{\"key\":\"airbrakes_cd_table\",\"label\":\"Cd table\",\"group\":\"Airbrakes\",\"source\":\"airbrakes_cd_table.csv\",\"editable\":false,\"description\":\"Compiled-in drag table; edit the CSV in the airbrakes folder and reflash.\"},"
        "{\"key\":\"altitude_filter_window\",\"label\":\"Pressure median window\",\"group\":\"Altitude & Apogee\",\"source\":\"RuntimeConfig / NVS\",\"editable\":true,\"locked_after_ready\":true},"
        "{\"key\":\"altitude_max_pressure_rate_pa_per_s\",\"label\":\"Pressure slew rate\",\"group\":\"Altitude & Apogee\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"Pa/s\",\"editable\":true,\"locked_after_ready\":true,\"min\":1000,\"max\":200000},"
        "{\"key\":\"apogee_sample_rate_hz\",\"label\":\"Altitude polling rate\",\"group\":\"Altitude & Apogee\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"Hz\",\"editable\":true,\"locked_after_ready\":true,\"description\":\"How often the task checks for new barometer samples; velocity uses sensor timestamps.\"},"
        "{\"key\":\"apogee_trigger_velocity_mps\",\"label\":\"Apogee trigger velocity\",\"group\":\"Altitude & Apogee\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"m/s\",\"editable\":true,\"locked_after_ready\":true,\"min\":-20,\"max\":20,\"description\":\"Apogee fires once the EKF vertical velocity is at or below this value; a positive value fires just before the true apogee.\"},"
        "{\"key\":\"apogee_confirmation_windows\",\"label\":\"Apogee confirmation\",\"group\":\"Altitude & Apogee\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"samples\",\"editable\":true,\"locked_after_ready\":true,\"min\":1,\"max\":10,\"description\":\"Consecutive barometer samples with the EKF vertical velocity at or below the trigger velocity required to confirm apogee.\"},"
        "{\"key\":\"selected_barometer\",\"label\":\"Selected barometer\",\"group\":\"Altitude & Apogee\",\"source\":\"RuntimeConfig / NVS\",\"editable\":true,\"locked_after_ready\":true},"
        "{\"key\":\"kalman_sigma_acc\",\"label\":\"Accelerometer noise\",\"group\":\"Kalman Filter\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"m/s^2\",\"editable\":true,\"locked_after_ready\":true,\"min\":0.01,\"max\":50,\"description\":\"Standard deviation of the vertical acceleration input. Higher values trust the barometer more.\"},"
        "{\"key\":\"kalman_sigma_baro\",\"label\":\"Barometer noise\",\"group\":\"Kalman Filter\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"Pa\",\"editable\":true,\"locked_after_ready\":true,\"min\":0.1,\"max\":500,\"description\":\"Standard deviation of one pressure sample. Higher values trust the accelerometer more.\"},"
        "{\"key\":\"kalman_sigma_bias\",\"label\":\"Accelerometer bias random walk\",\"group\":\"Kalman Filter\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"m/s^2/sqrt(s)\",\"editable\":true,\"locked_after_ready\":true,\"min\":0.0001,\"max\":5,\"description\":\"How fast the accelerometer bias may drift. Too high lets the bias absorb real acceleration.\"},"
        "{\"key\":\"kalman_p0_h\",\"label\":\"Initial altitude variance\",\"group\":\"Kalman Filter\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"m^2\",\"editable\":true,\"locked_after_ready\":true,\"min\":0.000001,\"max\":10000,\"description\":\"Altitude uncertainty when the filter initializes from the first barometer sample.\"},"
        "{\"key\":\"kalman_p0_v\",\"label\":\"Initial velocity variance\",\"group\":\"Kalman Filter\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"(m/s)^2\",\"editable\":true,\"locked_after_ready\":true,\"min\":0.000001,\"max\":10000,\"description\":\"Velocity uncertainty at initialization. The filter starts at rest on the pad.\"},"
        "{\"key\":\"kalman_p0_bias\",\"label\":\"Initial bias variance\",\"group\":\"Kalman Filter\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"(m/s^2)^2\",\"editable\":true,\"locked_after_ready\":true,\"min\":0.000001,\"max\":100,\"description\":\"Accelerometer bias uncertainty at initialization.\"},"
        "{\"key\":\"calibration_timeout_ms\",\"label\":\"Calibration timeout\",\"group\":\"Calibration\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"ms\",\"editable\":false},"
        "{\"key\":\"barometer_calibration_samples\",\"label\":\"Barometer samples\",\"group\":\"Calibration\",\"source\":\"RuntimeConfig / NVS\",\"editable\":false},"
        "{\"key\":\"temperature_calibration_samples\",\"label\":\"Temperature samples\",\"group\":\"Calibration\",\"source\":\"RuntimeConfig / NVS\",\"editable\":false},"
        "{\"key\":\"ms56_i2c_addr_1\",\"label\":\"MS56 address 1\",\"group\":\"Device Addresses\",\"source\":\"config.h\",\"editable\":false,\"description\":\"Primary MS56 I2C address.\"},"
        "{\"key\":\"ms56_i2c_addr_2\",\"label\":\"MS56 address 2\",\"group\":\"Device Addresses\",\"source\":\"config.h\",\"editable\":false,\"description\":\"Secondary MS56 I2C address.\"},"
        "{\"key\":\"bno055_i2c_addr\",\"label\":\"BNO055 address\",\"group\":\"Device Addresses\",\"source\":\"BoardHardware\",\"editable\":false,\"description\":\"BNO055 I2C address from board hardware.\"},"
        "{\"key\":\"lora_channel\",\"label\":\"LoRa channel\",\"group\":\"Telemetry\",\"source\":\"config.h\",\"editable\":false,\"description\":\"Compiled LoRa channel.\"},"
        "{\"key\":\"lora_addh\",\"label\":\"LoRa ADDH\",\"group\":\"Telemetry\",\"source\":\"config.h\",\"editable\":false,\"description\":\"Compiled local LoRa high address.\"},"
        "{\"key\":\"lora_addl\",\"label\":\"LoRa ADDL\",\"group\":\"Telemetry\",\"source\":\"config.h\",\"editable\":false,\"description\":\"Compiled local LoRa low address.\"},"
        "{\"key\":\"lora_receiver_addh\",\"label\":\"LoRa receiver ADDH\",\"group\":\"Telemetry\",\"source\":\"config.h\",\"editable\":false,\"description\":\"Compiled receiver high address.\"},"
        "{\"key\":\"lora_receiver_addl\",\"label\":\"LoRa receiver ADDL\",\"group\":\"Telemetry\",\"source\":\"config.h\",\"editable\":false,\"description\":\"Compiled receiver low address.\"},"
        "{\"key\":\"recovery_mode\",\"label\":\"Recovery mode\",\"group\":\"Mission Flight\",\"source\":\"RuntimeConfig / NVS\",\"editable\":true,\"locked_after_ready\":true},"
        "{\"key\":\"actuator_pulse_count\",\"label\":\"Actuator pulse count\",\"group\":\"Recovery Actuators\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"pulses\",\"editable\":true,\"locked_after_ready\":true,\"min\":1,\"max\":10,\"description\":\"Number of high pulses for each recovery output.\"},"
        "{\"key\":\"actuator_pulse_duration_ms\",\"label\":\"Actuator pulse duration\",\"group\":\"Recovery Actuators\",\"source\":\"RuntimeConfig / NVS\",\"unit\":\"ms\",\"editable\":true,\"locked_after_ready\":true,\"min\":1,\"max\":100,\"description\":\"High duration of each recovery output pulse.\"},"
        "{\"key\":\"board_name\",\"label\":\"Board\",\"group\":\"Board Hardware\",\"source\":\"BoardHardware\",\"editable\":false,\"description\":\"Compiled board target.\"},"
        "{\"key\":\"i2c_sda_pin\",\"label\":\"I2C SDA pin\",\"group\":\"Board Hardware\",\"source\":\"BoardHardware\",\"editable\":false,\"description\":\"Primary I2C SDA GPIO.\"},"
        "{\"key\":\"i2c_scl_pin\",\"label\":\"I2C SCL pin\",\"group\":\"Board Hardware\",\"source\":\"BoardHardware\",\"editable\":false,\"description\":\"Primary I2C SCL GPIO.\"},"
        "{\"key\":\"spi_mosi_pin\",\"label\":\"SPI MOSI pin\",\"group\":\"Board Hardware\",\"source\":\"BoardHardware\",\"editable\":false,\"description\":\"SPI MOSI GPIO.\"},"
        "{\"key\":\"spi_miso_pin\",\"label\":\"SPI MISO pin\",\"group\":\"Board Hardware\",\"source\":\"BoardHardware\",\"editable\":false,\"description\":\"SPI MISO GPIO.\"},"
        "{\"key\":\"spi_clk_pin\",\"label\":\"SPI clock pin\",\"group\":\"Board Hardware\",\"source\":\"BoardHardware\",\"editable\":false,\"description\":\"SPI clock GPIO.\"},"
        "{\"key\":\"flash_cs_pin\",\"label\":\"Flash CS pin\",\"group\":\"Board Hardware\",\"source\":\"BoardHardware\",\"editable\":false,\"description\":\"External flash chip-select GPIO.\"},"
        "{\"key\":\"barometer_cs_pin\",\"label\":\"Barometer CS pin\",\"group\":\"Board Hardware\",\"source\":\"BoardHardware\",\"editable\":false,\"description\":\"Primary barometer chip-select GPIO.\"},"
        "{\"key\":\"barometer2_cs_pin\",\"label\":\"Barometer 2 CS pin\",\"group\":\"Board Hardware\",\"source\":\"BoardHardware\",\"editable\":false,\"description\":\"Secondary barometer chip-select GPIO.\"},"
        "{\"key\":\"lora_aux_pin\",\"label\":\"LoRa AUX pin\",\"group\":\"Board Hardware\",\"source\":\"BoardHardware\",\"editable\":false,\"description\":\"LoRa AUX GPIO.\"},"
        "{\"key\":\"lora_tx_pin\",\"label\":\"LoRa TX pin\",\"group\":\"Board Hardware\",\"source\":\"BoardHardware\",\"editable\":false,\"description\":\"LoRa UART TX GPIO.\"},"
        "{\"key\":\"lora_rx_pin\",\"label\":\"LoRa RX pin\",\"group\":\"Board Hardware\",\"source\":\"BoardHardware\",\"editable\":false,\"description\":\"LoRa UART RX GPIO.\"},"
        "{\"key\":\"lora_m0_pin\",\"label\":\"LoRa M0 pin\",\"group\":\"Board Hardware\",\"source\":\"BoardHardware\",\"editable\":false,\"description\":\"LoRa mode pin M0.\"},"
        "{\"key\":\"lora_m1_pin\",\"label\":\"LoRa M1 pin\",\"group\":\"Board Hardware\",\"source\":\"BoardHardware\",\"editable\":false,\"description\":\"LoRa mode pin M1.\"},"
        "{\"key\":\"main_actuator_pin\",\"label\":\"Main actuator pin\",\"group\":\"Board Hardware\",\"source\":\"BoardHardware\",\"editable\":false,\"description\":\"Main parachute actuator GPIO.\"},"
        "{\"key\":\"drogue_actuator_pin\",\"label\":\"Drogue actuator pin\",\"group\":\"Board Hardware\",\"source\":\"BoardHardware\",\"editable\":false,\"description\":\"Drogue actuator GPIO.\"}"
        "]}";
    return kSchema;
}

struct ValidationJsonContext {
    char *out;
    size_t out_size;
    size_t offset;
    bool first;
    bool overflow;
};

/**
 * @brief Append one validation item to the dashboard JSON response.
 */
static void append_validation_json(const RuntimeConfigValidationItem &item, void *ctx)
{
    auto *json = static_cast<ValidationJsonContext *>(ctx);
    if (json == nullptr || json->overflow) return;
    int n = snprintf(json->out + json->offset,
                     json->out_size > json->offset ? json->out_size - json->offset : 0,
                     "%s{\"field\":\"%s\",\"severity\":\"%s\",\"message\":\"%s\"}",
                     json->first ? "" : ",",
                     item.field,
                     item.severity,
                     item.message);
    if (n < 0 || static_cast<size_t>(n) >= json->out_size - json->offset) {
        json->overflow = true;
        return;
    }
    json->offset += static_cast<size_t>(n);
    json->first = false;
}

esp_err_t runtime_config_validation_json(char *out, size_t out_size)
{
    if (out == nullptr || out_size == 0) return ESP_ERR_INVALID_ARG;
    RuntimeConfig cfg;
    esp_err_t err = runtime_config_get(&cfg);
    if (err != ESP_OK) return err;

    ValidationJsonContext ctx{out, out_size, 0, true, false};
    const esp_err_t validation = runtime_config_validate_each(&cfg, nullptr, nullptr);
    int n = snprintf(out, out_size, "{\"ok\":%s,\"items\":[", validation == ESP_OK ? "true" : "false");
    if (n < 0 || static_cast<size_t>(n) >= out_size) return ESP_ERR_NO_MEM;
    ctx.offset = static_cast<size_t>(n);
    (void)runtime_config_validate_each(&cfg, append_validation_json, &ctx);
    n = snprintf(out + ctx.offset, out_size - ctx.offset, "]}");
    if (ctx.overflow || n < 0 || static_cast<size_t>(n) >= out_size - ctx.offset) return ESP_ERR_NO_MEM;
    return ESP_OK;
}

/**
 * @brief Freeze the current active config for flight task consumption.
 */
esp_err_t runtime_config_lock_for_flight(char *reason, size_t reason_size)
{
    if (!s_loaded) return validation_fail(reason, reason_size, "runtime config is not loaded");
    RuntimeConfig locked;
    if (runtime_config_get(&locked) != ESP_OK) return validation_fail(reason, reason_size, "runtime config is not loaded");
    if (locked.config_locked) return validation_fail(reason, reason_size, "runtime config is already locked");

    esp_err_t err = runtime_config_validate(&locked, reason, reason_size);
    if (err != ESP_OK) return err;

    // Locking persists the active config and captures the immutable flight
    // snapshot. This is the handoff point from editable ground configuration to
    // task-owned flight behavior.
    locked.config_locked = true;
    locked.config_revision++;
    update_checksum(&locked);
    err = runtime_config_save(&locked);
    if (err != ESP_OK) {
        validation_fail(reason, reason_size, "failed to persist locked flight config");
        return err;
    }

    portENTER_CRITICAL(&s_config_mux);
    s_flight_snapshot = locked;
    s_flight_snapshot_valid = true;
    portEXIT_CRITICAL(&s_config_mux);
    if (reason != nullptr && reason_size > 0) snprintf(reason, reason_size, "%s", "ok");
    return ESP_OK;
}

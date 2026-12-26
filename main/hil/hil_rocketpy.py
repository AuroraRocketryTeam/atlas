"""Run a RocketPy hardware-in-the-loop flight simulation.

This launcher loads a rocket HIL config, builds the RocketPy environment,
rocket, sensors, and callbacks, streams calibration, flight, and landed sensor packets
to the flight controller over TCP, accepts controller commands for actuators,
and saves a replayable HIL capture at the end of the run.
"""

import argparse
import copy
import math
import threading
import time
from pathlib import Path
import numpy as np

from rocketpy import Environment, Flight, Rocket, SolidMotor
from rocketpy import Accelerometer
from rocketpy import Barometer
from rocketpy import GnssReceiver
from rocketpy import Gyroscope

import hil_communication
from hil_config import (
    apply_configured_calls,
    load_hil_config,
    prepare_rocketpy_kwargs,
    prepare_sensor_configs,
    require_config_section,
)
from hil_utils import (
    accelerometer_body_to_clean_sensor_matrix as _utils_accelerometer_body_to_clean_sensor_matrix,
    accelerometer_cross_axis_matrix as _utils_accelerometer_cross_axis_matrix,
    matrix_like_to_numpy_3x3 as _matrix_like_to_numpy,
    numeric_array as _numeric_config_array,
    rail_body_to_inertial_matrix as _rail_body_to_inertial_matrix,
    rocketpy_body_to_inertial_matrix as _rocketpy_body_to_inertial_matrix,
    rocketpy_constructor_orientation_from_config as _rocketpy_constructor_orientation_from_config,
    rocketpy_euler313_matrix as _rocketpy_euler313_matrix,
    rotation_matrix_to_rocketpy_quaternion as _rotation_matrix_to_rocketpy_quaternion,
)
from hil_capture import create_capture_file, save_hil_capture, plot_hil_log, rocketpy_apogee_event


class CommandState:
    """Thread-safe actuator/FSM state shared by RocketPy and TCP threads.

    The RocketPy thread produces one simulator packet at a time. The TCP thread
    sends that packet, receives the matching FC command packet, and updates this
    state. ``wait_for_fsm_response`` is the barrier that keeps preflight samples
    in lockstep with the command packets, so calibration/Ground Services code can
    decide from the latest FC FSM state whether the sample belongs in the saved
    capture.
    """

    def __init__(self):
        self.lock = threading.Lock()
        self.fsm_response_condition = threading.Condition(self.lock)
        self.fsm_ready_event = threading.Event()
        self.reset()

    def reset(self):
        with self.lock:
            self.latest_command_sim_time_s = 0.0
            self.latest_fsm_command_sim_time_s = -1.0
            self.latest_fsm_response_id = 0
            self.open_main = False
            self.open_drogue = False
            self.airbrakes_lvl = 0.0
            self.fsm_state = hil_communication.FSM_STATE_INACTIVE
            self.fsm_state_name = hil_communication.fsm_state_name(self.fsm_state)
            self._last_printed_fsm_state = None

        self.fsm_ready_event.clear()

    def get_fsm_response_id(self):
        with self.lock:
            return self.latest_fsm_response_id

    def wait_for_fsm_response(self, previous_response_id, command_sim_time_s, timeout_s=5.0):
        """Wait for the FC command corresponding to this simulated time.

        RocketPy can leave one packet in flight when Flight(...) returns. Check
        the echoed time as well as the response count so a stationary sample
        cannot consume the preceding flight sample's response.
        """
        deadline = time.monotonic() + timeout_s
        with self.fsm_response_condition:
            while (self.latest_fsm_response_id <= previous_response_id or
                   self.latest_fsm_command_sim_time_s + 0.001 < command_sim_time_s):
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError(
                        "Timed out waiting for FC command response at "
                        f"hil_sim_time={command_sim_time_s:.3f}s"
                    )
                self.fsm_response_condition.wait(timeout=remaining)

            return self.fsm_state, self.fsm_state_name


command_state = CommandState()


# ----------------------------------------------------------------------
# PREPARE SHARED STATE AND DATA RECORDERS
# ----------------------------------------------------------------------
hil_events = {
    "open_drogue": [],
    "open_main": [],
    "airbrakes": [],
    "fsm_state": [],
    "time_eclipses": [],
    "rocketpy_apogee": [],
    "fc_estimates": [],
    "airbrakes_telemetry": [],
}

hil_log = {
    # bookkeeping
    "seq": [],
    "sim_time_s": [],

    # truth state from RocketPy
    "x": [],
    "y": [],
    "z": [],
    "vx": [],
    "vy": [],
    "vz": [],
    "e0": [],
    "e1": [],
    "e2": [],
    "e3": [],
    "omega1": [],
    "omega2": [],
    "omega3": [],

    # sensor data sent to the FC
    "accel_x_m_s2": [],
    "accel_y_m_s2": [],
    "accel_z_m_s2": [],
    "gyro_x_rad_s": [],
    "gyro_y_rad_s": [],
    "gyro_z_rad_s": [],
    "pressure_pa": [],
    "true_pressure_pa": [],
    "temperature_k": [],
    "latitude_deg": [],
    "longitude_deg": [],
    "altitude_m": [],

    # actuator state RocketPy actually applied at this sample
    "airbrakes_applied_level": [],

    # free-stream Mach and the airbrake venting disturbance added to pressure_pa
    "mach": [],
    "baro_venting_dp_pa": [],
}


# ----------------------------------------------------------------------
# LOAD CLI ARGUMENTS AND ROCKET CONFIGURATION
# ----------------------------------------------------------------------
try:
    BASE_DIR = Path(__file__).resolve().parent
except NameError:
    # If running in an environment where __file__ does not exist.
    BASE_DIR = Path(".").resolve()


def positive_int(value):
    parsed = int(value)
    if parsed <= 0:
        raise argparse.ArgumentTypeError("must be a positive integer")
    return parsed


def non_negative_float(value):
    parsed = float(value)
    if not math.isfinite(parsed) or parsed < 0.0:
        raise argparse.ArgumentTypeError("must be a finite number >= 0")
    return parsed


parser = argparse.ArgumentParser(description="RocketPy HiL simulation launcher")
parser.add_argument(
    "--rocket",
    required=True,
    help=(
        "Rocket model folder under config/. "
        "Example: --rocket fred loads config/fred/fred_rocketpy_config.json"
    ),
)
parser.add_argument(
    "--sampling-rate",
    type=positive_int,
    default=50,
    help="Sampling rate in Hz for sensors, logger, airbrakes and parachutes. Default: 50 Hz.",
)
parser.add_argument(
    "--sensor-profile",
    required=True,
    help=(
        "Exact sensor profile name from Sensors._profiles in the rocket config. "
        "Every bundled config provides: clean, noisy, very_noisy, realistic_noise "
        "(noise calibrated from real flight data at 50 Hz; keep --sampling-rate 50)."
    ),
)
parser.add_argument(
    "--no-startup-reset",
    action="store_true",
    help="Skip the startup MSG_TYPE_SIM_RESET before calibration.",
)
parser.add_argument(
    "--startup-reset-timeout",
    type=positive_int,
    default=20,
    help="Seconds to wait for the FC TCP server after startup reset. Default: 20.",
)
parser.add_argument(
    "--no-baro-venting",
    action="store_true",
    help=(
        "Do not add the airbrake venting pressure disturbance (CFD deltaP table) "
        "to the barometer pressure sent to the FC."
    ),
)
parser.add_argument(
    "--baro-venting-sigma",
    type=non_negative_float,
    default=0.10,
    help=(
        "Standard deviation of the venting disturbance as a fraction of its table "
        "mean: each sample adds deltaP ~ N(mean, sigma * mean). Default: 0.10."
    ),
)
parser.add_argument(
    "--baro-venting-bias",
    type=float,
    default=None,
    help=(
        "Error of the venting table, constant for the whole run: mean = table * (1 + bias). "
        "Default: random at each run, N(0, 0.05)."
    ),
)
parser.add_argument(
    "--seed",
    type=int,
    default=None,
    help="Seed of all the simulator randomness, to repeat a run. Default: random, saved in the capture.",
)

args = parser.parse_args()

# One seed for everything random: sensor noise, venting noise and venting bias.
seed = args.seed if args.seed is not None else int(np.random.default_rng().integers(2**32))
np.random.seed(seed)
print(f"Random seed... {seed}")

rocket_model = args.rocket.strip().lower()
sampling_rate = args.sampling_rate
requested_sensor_profile_name = args.sensor_profile
startup_reset_enabled = not args.no_startup_reset
startup_reset_timeout_s = args.startup_reset_timeout
baro_venting_enabled = not args.no_baro_venting
baro_venting_sigma_rel = args.baro_venting_sigma
baro_venting_bias = (
    args.baro_venting_bias if args.baro_venting_bias is not None
    else float(np.random.normal(0.0, 0.05))
)

CONFIG_DIR = BASE_DIR / "config" / rocket_model
CONFIG_PATH = CONFIG_DIR / f"{rocket_model}_rocketpy_config.jsonc"

if not CONFIG_PATH.is_file():
    raise FileNotFoundError(f"Rocket config not found: {CONFIG_PATH}")

cfg = load_hil_config(CONFIG_PATH)


# ----------------------------------------------------------------------
# BUILD ROCKETPY ENVIRONMENT
# ----------------------------------------------------------------------
environment_cfg = require_config_section(cfg, "Environment")

if (
    "set_date" in cfg
    or "set_atmospheric_model" in cfg
    or "Environment.set_date" in cfg
    or "Environment.set_atmospheric_model" in cfg
):
    raise ValueError(
        "Environment method calls must be declared inside Environment._calls."
    )

if "set_date" in environment_cfg or "set_atmospheric_model" in environment_cfg:
    raise ValueError(
        "Environment method calls must use Environment._calls, not direct "
        "Environment.set_date or Environment.set_atmospheric_model fields."
    )

environment_calls_cfg = environment_cfg.get("_calls", [])
if not isinstance(environment_calls_cfg, list):
    raise TypeError("Environment._calls must be a JSON array when provided")

environment_set_date_seen = False
for index, call_cfg in enumerate(environment_calls_cfg):
    if not isinstance(call_cfg, dict):
        raise TypeError(f"Environment._calls[{index}] must be a JSON object")

    method_name = call_cfg.get("method")
    if method_name == "set_date":
        environment_set_date_seen = True
    elif method_name == "set_atmospheric_model" and not environment_set_date_seen:
        raise ValueError(
            "Environment._calls must call set_date before set_atmospheric_model"
        )

env_args = prepare_rocketpy_kwargs(environment_cfg, CONFIG_DIR)
env = Environment(**env_args)

environment_applied_calls = apply_configured_calls(
    target=env,
    section=environment_cfg,
    config_dir=CONFIG_DIR,
    section_name="Environment",
)

atmospheric_model_args = next(
    (
        call["kwargs"]
        for call in environment_applied_calls
        if call["method"] == "set_atmospheric_model"
    ),
    None,
)
environment_set_date = next(
    (
        call["kwargs"].get("date", call["args"][0] if call["args"] else None)
        for call in environment_applied_calls
        if call["method"] == "set_date"
    ),
    None,
)

print("Environment... READY")


# ----------------------------------------------------------------------
# DEFINE CONTROLLER-DRIVEN ACTUATOR CALLBACKS
# ----------------------------------------------------------------------
def simulator_check_drogue_opening(pressure, height, state_vector):
    with command_state.lock:
        return command_state.open_drogue


def simulator_check_main_opening(pressure, height, state_vector):
    with command_state.lock:
        return command_state.open_main


PARACHUTE_TRIGGERS = {
    "main": simulator_check_main_opening,
    "drogue": simulator_check_drogue_opening,
}


# ----------------------------------------------------------------------
# MOTOR DATA
# ----------------------------------------------------------------------
motor = SolidMotor(**prepare_rocketpy_kwargs(require_config_section(cfg, "SolidMotor"), CONFIG_DIR))

print("Motor... READY")


# ----------------------------------------------------------------------
# ROCKET STRUCTURE
# ----------------------------------------------------------------------
rocket = Rocket(**prepare_rocketpy_kwargs(require_config_section(cfg, "Rocket"), CONFIG_DIR))

if "set_rail_buttons" in cfg:
    rocket.set_rail_buttons(**prepare_rocketpy_kwargs(cfg["set_rail_buttons"], CONFIG_DIR))

rocket.add_motor(motor, **prepare_rocketpy_kwargs(require_config_section(cfg, "add_motor"), CONFIG_DIR))

if "add_nose" in cfg:
    rocket.add_nose(**prepare_rocketpy_kwargs(cfg["add_nose"], CONFIG_DIR))

if "add_trapezoidal_fins" in cfg:
    rocket.add_trapezoidal_fins(
        **prepare_rocketpy_kwargs(cfg["add_trapezoidal_fins"], CONFIG_DIR)
    )

if "add_tail" in cfg:
    rocket.add_tail(**prepare_rocketpy_kwargs(cfg["add_tail"], CONFIG_DIR))

parachute_configs = cfg.get("add_parachute", [])
if not isinstance(parachute_configs, list):
    raise TypeError("HIL config section 'add_parachute' must be a JSON array when provided")

for parachute_cfg in parachute_configs:
    if not isinstance(parachute_cfg, dict):
        raise TypeError("Each add_parachute entry must be a JSON object")

    parachute_args = prepare_rocketpy_kwargs(parachute_cfg, CONFIG_DIR)
    name = parachute_args.pop("name")

    trigger_name = parachute_cfg.get("_trigger")
    if trigger_name is None:
        raise ValueError(f"Parachute {name!r} is missing required field '_trigger'")

    if trigger_name not in PARACHUTE_TRIGGERS:
        raise ValueError(f"Unknown parachute trigger: {trigger_name!r}")

    rocket.add_parachute(
        name,
        trigger=PARACHUTE_TRIGGERS[trigger_name],
        sampling_rate=sampling_rate,
        **parachute_args,
    )

print("Rocket... READY")


# ----------------------------------------------------------------------
# SENSORS
# ----------------------------------------------------------------------
SENSOR_CLASSES = {
    "Accelerometer": Accelerometer,
    "Gyroscope": Gyroscope,
    "Barometer": Barometer,
    "GnssReceiver": GnssReceiver,
}


selected_sensor_profile_name, prepared_sensor_configs = prepare_sensor_configs(
    config=cfg,
    config_dir=CONFIG_DIR,
    requested_profile_name=requested_sensor_profile_name,
    default_sampling_rate_hz=sampling_rate,
    known_sensor_types=SENSOR_CLASSES.keys(),
)
selected_sensor_metadata = {}
selected_sensor_instances = {}

for prepared_sensor in prepared_sensor_configs:
    sensor_constructor_kwargs = copy.deepcopy(prepared_sensor.constructor_kwargs)
    sensor_metadata = prepared_sensor.metadata()

    # HIL config uses radians for 3-angle inertial-sensor orientations.
    # Some RocketPy versions still apply deg2rad() internally to 3-angle
    # constructor values, so pass an explicit S_clean -> B matrix instead.
    if (
        prepared_sensor.sensor_type in ("Accelerometer", "Gyroscope")
        and "orientation" in sensor_constructor_kwargs
    ):
        effective_orientation_matrix = _rocketpy_constructor_orientation_from_config(
            sensor_constructor_kwargs["orientation"]
        )
        sensor_constructor_kwargs["orientation"] = effective_orientation_matrix
        sensor_metadata["orientation_convention"] = "radians"
        sensor_metadata["effective_orientation_matrix_sensor_to_body"] = (
            effective_orientation_matrix
        )

    # Each sensor has its own generator
    sensor_constructor_kwargs["seed"] = [seed, len(selected_sensor_instances)]
    sensor = SENSOR_CLASSES[prepared_sensor.sensor_type](
        **sensor_constructor_kwargs
    )
    rocket.add_sensor(sensor, position=prepared_sensor.position)

    selected_sensor_instances[prepared_sensor.sensor_type] = sensor
    selected_sensor_metadata[prepared_sensor.sensor_type] = sensor_metadata

barometer_profile = cfg["Sensors"]["_profiles"][selected_sensor_profile_name].get("Barometer", {})
barometer_temperature_noise_k = float(barometer_profile.get("_temperature_noise_k", 0.0))


def barometer_temperature_k(air_temperature_k):
    """Air temperature plus the barometer's temperature noise."""
    return air_temperature_k + float(np.random.normal(0.0, barometer_temperature_noise_k))


print(f"Sensors... READY ({selected_sensor_profile_name})")
if baro_venting_enabled:
    print(f"Barometer airbrake venting... ON (table {baro_venting_bias:+.1%} for this run, "
          f"{baro_venting_sigma_rel:.0%} noise per sample)")
else:
    print("Barometer airbrake venting... OFF (--no-baro-venting)")

# ----------------------------------------------------------------------
# COMMAND HANDLERS AND TELEMETRY STREAMING
# ----------------------------------------------------------------------
def on_open_main(command_sim_time_s):
    with command_state.lock:
        if command_state.latest_command_sim_time_s <= command_sim_time_s:
            command_state.latest_command_sim_time_s = command_sim_time_s
            if command_state.open_main == False:
                print(f"[ESP32_cmd] 'main_deployed' at sim_time={command_sim_time_s:.3f}s")
                hil_events["open_main"].append(compact_hil_time(command_sim_time_s))
            command_state.open_main = True
        else:
            print("[E]: time mismatch, overwriting with old values new stuff.")


def on_open_drogue(command_sim_time_s):
    with command_state.lock:
        if command_state.latest_command_sim_time_s <= command_sim_time_s:
            command_state.latest_command_sim_time_s = command_sim_time_s
            if command_state.open_drogue == False:
                print(f"[ESP32_cmd]: 'drogue_deployed' at sim_time={command_sim_time_s:.3f}s")
                hil_events["open_drogue"].append(compact_hil_time(command_sim_time_s))
            command_state.open_drogue = True
        else:
            print("[E]: time mismatch, overwriting with old values new stuff.")


def on_set_air_brakes(command_sim_time_s, deployment_level):
    with command_state.lock:
        if command_state.latest_command_sim_time_s <= command_sim_time_s:
            command_state.latest_command_sim_time_s = command_sim_time_s
            if command_state.airbrakes_lvl != deployment_level:
                print(
                    f"[ESP32_cmd]: deployment_level={deployment_level} "
                    f"at sim_time={command_sim_time_s:.3f}s"
                )
                hil_events["airbrakes"].append((compact_hil_time(command_sim_time_s), deployment_level))
            command_state.airbrakes_lvl = deployment_level
        else:
            print("[E]: time mismatch, overwriting with old values new stuff.")


_last_fc_estimate_timestamp_ms = 0


def on_fc_estimate(estimate):
    """Record each new FC altitude estimate (replies repeat it until the next baro sample)."""
    global _last_fc_estimate_timestamp_ms

    if estimate.timestamp_ms == 0 or estimate.timestamp_ms == _last_fc_estimate_timestamp_ms:
        return
    _last_fc_estimate_timestamp_ms = estimate.timestamp_ms

    fc_time_s = estimate.timestamp_ms / 1000.0
    if PREFLIGHT_ECLIPSED_DURATION_S > 0.0 and PREFLIGHT_DURATION_S <= fc_time_s < PREFLIGHT_FC_DURATION_S:
        return

    with command_state.lock:
        hil_events["fc_estimates"].append([
            compact_hil_time(fc_time_s),
            float(estimate.filtered_pressure_pa),
            float(estimate.altitude_m),
            float(estimate.vertical_velocity_mps),
        ])


_last_airbrakes_cycle = 0
# Parameters the FC controller reported last (constant for a flight), for the capture metadata.
latest_airbrakes_controller_params = None


def on_airbrakes_telemetry(telemetry):
    """Record each new airbrake control cycle (replies repeat it until the next cycle)."""
    global _last_airbrakes_cycle, latest_airbrakes_controller_params

    if telemetry.cycle == 0 or telemetry.cycle == _last_airbrakes_cycle:
        return
    _last_airbrakes_cycle = telemetry.cycle

    fc_time_s = telemetry.timestamp_ms / 1000.0
    if PREFLIGHT_ECLIPSED_DURATION_S > 0.0 and PREFLIGHT_DURATION_S <= fc_time_s < PREFLIGHT_FC_DURATION_S:
        return

    def finite_or_none(value):
        value = float(value)
        return value if math.isfinite(value) else None

    with command_state.lock:
        latest_airbrakes_controller_params = {
            "target_apogee_m": float(telemetry.target_apogee_m),
            "opening_altitude_m": float(telemetry.opening_altitude_m),
            "dry_mass_kg": float(telemetry.dry_mass_kg),
            "reference_area_m2": float(telemetry.reference_area_m2),
            "launch_site_altitude_m": float(telemetry.launch_site_altitude_m),
            "prediction_dt_s": float(telemetry.prediction_dt_s),
            "prediction_max_steps": int(telemetry.prediction_max_steps),
        }
        hil_events["airbrakes_telemetry"].append({
            "time_s": compact_hil_time(fc_time_s),
            "velocity_time_s": compact_hil_time(telemetry.velocity_timestamp_ms / 1000.0),
            "cycle": int(telemetry.cycle),
            "armed": bool(telemetry.armed),
            "velocity_fresh": bool(telemetry.velocity_fresh),
            "altitude_m": float(telemetry.altitude_m),
            "vertical_velocity_mps": float(telemetry.vertical_velocity_mps),
            "deployment": float(telemetry.deployment),
            "predicted_apogee_m": float(telemetry.predicted_apogee_m),
            "compute_us": int(telemetry.compute_us),
        })


def on_fsm_state(command_sim_time_s, fsm_state):
    name = hil_communication.fsm_state_name(fsm_state)

    with command_state.lock:
        previous = command_state.fsm_state
        command_state.latest_fsm_command_sim_time_s = command_sim_time_s
        command_state.latest_fsm_response_id += 1
        command_state.fsm_state = fsm_state
        command_state.fsm_state_name = name

        if previous != fsm_state:
            print(f"[ESP32_fsm]: {name} at sim_time={command_sim_time_s:.3f}s")
            hil_events["fsm_state"].append((compact_hil_time(command_sim_time_s), name))

        if fsm_state == hil_communication.FSM_STATE_READY_FOR_LAUNCH:
            command_state.fsm_ready_event.set()

        command_state.fsm_response_condition.notify_all()


AIRBRAKES_TABLE_DIR = (
    Path(__file__).resolve().parents[2]
    / "components" / "control" / "src" / "tasks" / "airbrakes"
)
# Airbrake aero table Cd[opening][Mach]
AIRBRAKES_CD_TABLE_CSV = AIRBRAKES_TABLE_DIR / "airbrakes_cd_table.csv"
# Barometer venting disturbance deltaP[opening][Mach] in Pa
AIRBRAKES_BARO_VENTING_CSV = AIRBRAKES_TABLE_DIR / "airbrakes_baro_venting_dp_table.csv"


def load_opening_mach_table(path):
    """Parse an airbrake CSV table: header = label + Mach breakpoints, rows = opening % + one value per Mach."""
    rows = []
    with open(path, encoding="utf-8") as csv_file:
        for line in csv_file:
            line = line.strip()
            if line and not line.startswith("#"):
                rows.append([cell.strip() for cell in line.split(",")])
    mach_bp = np.array([float(cell) for cell in rows[0][1:]])
    opening_bp = np.array([float(row[0]) for row in rows[1:]])
    table = np.array([[float(cell) for cell in row[1:]] for row in rows[1:]])
    if table.shape != (len(opening_bp), len(mach_bp)):
        raise ValueError(f"{path}: every row needs one value per Mach breakpoint")
    if np.any(np.diff(mach_bp) <= 0) or np.any(np.diff(opening_bp) <= 0):
        raise ValueError(f"{path}: Mach and opening breakpoints must be strictly increasing")
    return opening_bp, mach_bp, table


AIRBRAKES_OPENING_BP_PCT, AIRBRAKES_MACH_BP, AIRBRAKES_CD_TABLE = load_opening_mach_table(AIRBRAKES_CD_TABLE_CSV)

VENTING_OPENING_BP_PCT, VENTING_MACH_BP, VENTING_DP_TABLE_PA = load_opening_mach_table(AIRBRAKES_BARO_VENTING_CSV)
if VENTING_MACH_BP[0] > 0.0:
    # The disturbance scales with dynamic pressure, so it vanishes at zero
    # airspeed: below the first breakpoint, fall linearly to 0 at Mach 0.
    VENTING_MACH_BP = np.concatenate(([0.0], VENTING_MACH_BP))
    VENTING_DP_TABLE_PA = np.hstack((np.zeros((VENTING_DP_TABLE_PA.shape[0], 1)), VENTING_DP_TABLE_PA))
_venting_mach_warning_issued = False


def baro_venting_mean_dp_pa(level, mach):
    """Mean venting deltaP [Pa] at this airbrake level (0..1) and free-stream Mach.

    Bilinear in the table; above the last Mach breakpoint the last column is
    held (as in the firmware Cd lookup).
    """
    global _venting_mach_warning_issued
    opening_pct = float(np.clip(level, 0.0, 1.0)) * 100.0
    if opening_pct <= 0.0:
        return 0.0
    if mach > VENTING_MACH_BP[-1] and not _venting_mach_warning_issued:
        _venting_mach_warning_issued = True
        print(f"[VENTING] WARNING: Mach {mach:.3f} above the deltaP table "
              f"(max {VENTING_MACH_BP[-1]:.2f}); holding the last column")
    dp_vs_opening = [np.interp(mach, VENTING_MACH_BP, row) for row in VENTING_DP_TABLE_PA]
    return float(np.interp(opening_pct, VENTING_OPENING_BP_PCT, dp_vs_opening))


def sample_baro_venting_dp_pa(level, mach):
    """One venting deltaP draw [Pa]: N(mean, sigma_rel * mean), with mean = table * (1 + run bias); 0 when closed."""
    mean_dp_pa = baro_venting_mean_dp_pa(level, mach) * (1.0 + baro_venting_bias)
    if mean_dp_pa <= 0.0:
        return 0.0
    return float(np.random.normal(mean_dp_pa, baro_venting_sigma_rel * mean_dp_pa))


def airbrakes_drag_function(level, mach):
    """Drag the airbrakes add on top of the rocket's own (closed-brake) drag.

    RocketPy adds this to the rocket's drag curve, so only the increment over
    the table's closed row is returned. Inputs are clamped to the table, like
    the firmware lookup.
    """
    opening_pct = float(np.clip(level, 0.0, 1.0)) * 100.0
    cd_vs_opening = [np.interp(mach, AIRBRAKES_MACH_BP, row) for row in AIRBRAKES_CD_TABLE]
    cd = np.interp(opening_pct, AIRBRAKES_OPENING_BP_PCT, cd_vs_opening)

    print("USING CD:", cd)
    
    return float(cd - cd_vs_opening[0])


# Deployment level RocketPy is applying right now (after its clamp), logged per sample.
applied_airbrakes_level = 0.0


def airbrakes_controller(controller_time_s, sampling_rate, state_vector, state_history, observed_variables, interactive_objects):
    global applied_airbrakes_level
    airbrake = interactive_objects
    with command_state.lock:
        airbrake.deployment_level = command_state.airbrakes_lvl
    applied_airbrakes_level = float(airbrake.deployment_level)
    return airbrake

seq = 0
last_rocketpy_callback_time_s = None
TIMESTAMP_EPS = 1e-9
PREFLIGHT_DURATION_S = 0.0
PREFLIGHT_FC_DURATION_S = 0.0
PREFLIGHT_SENT_SAMPLES = 0
PREFLIGHT_CAPTURED_CALIBRATION_SAMPLES = 0
PREFLIGHT_ECLIPSED_DURATION_S = 0.0
# The FC has a 60 s LANDING fallback; allow time for it to enter LANDING at impact.
POSTFLIGHT_MAX_DURATION_S = 65


def compact_hil_time(raw_hil_time_s):
    """Map raw FC HIL time into capture time by collapsing omitted intervals."""
    if PREFLIGHT_ECLIPSED_DURATION_S <= 0.0:
        return raw_hil_time_s

    eclipse_start_s = PREFLIGHT_DURATION_S
    eclipse_end_s = PREFLIGHT_FC_DURATION_S
    if raw_hil_time_s >= eclipse_end_s:
        return raw_hil_time_s - PREFLIGHT_ECLIPSED_DURATION_S
    if raw_hil_time_s >= eclipse_start_s:
        return eclipse_start_s
    return raw_hil_time_s

def require_callback_float(mapping, key, source):
    """Read a mandatory numeric field from a RocketPy callback mapping."""
    try:
        value = mapping[key]
    except Exception as exc:
        available = ", ".join(sorted(str(item) for item in mapping.keys()))
        raise KeyError(
            f"RocketPy {source} callback is missing required field {key!r}. "
            f"Available fields: {available}"
        ) from exc

    try:
        return float(value)
    except (TypeError, ValueError) as exc:
        raise TypeError(
            f"RocketPy {source} callback field {key!r} must be numeric, got {value!r}"
        ) from exc

def append_hil_log_sample(
    *,
    seq_value,
    hil_sim_time_s,
    accel_x_m_s2,
    accel_y_m_s2,
    accel_z_m_s2,
    gyro_x_rad_s,
    gyro_y_rad_s,
    gyro_z_rad_s,
    pressure_pa,
    temperature_k,
    latitude_deg,
    longitude_deg,
    altitude_m,
    x=0.0,
    y=0.0,
    z=0.0,
    vx=0.0,
    vy=0.0,
    vz=0.0,
    e0=1.0,
    e1=0.0,
    e2=0.0,
    e3=0.0,
    omega1=0.0,
    omega2=0.0,
    omega3=0.0,
    airbrakes_applied_level=0.0,
    mach=0.0,
    baro_venting_dp_pa=0.0,
):
    """
    Log one HIL packet that was actually queued/sent to the FC.

    Truth state is stored in RocketPy inertial/body attitude variables.
    Accelerometer and gyroscope channels are stored exactly as payload
    output: ``S_out``.

    During calibration there is no RocketPy Flight state yet, so we log a
    stationary synthetic truth state. During flight, enqueue_data(...) passes
    the real RocketPy state values.
    """
    hil_log["seq"].append(seq_value)
    hil_log["sim_time_s"].append(hil_sim_time_s)

    hil_log["x"].append(x)
    hil_log["y"].append(y)
    hil_log["z"].append(z)

    hil_log["vx"].append(vx)
    hil_log["vy"].append(vy)
    hil_log["vz"].append(vz)

    hil_log["e0"].append(e0)
    hil_log["e1"].append(e1)
    hil_log["e2"].append(e2)
    hil_log["e3"].append(e3)

    hil_log["omega1"].append(omega1)
    hil_log["omega2"].append(omega2)
    hil_log["omega3"].append(omega3)

    hil_log["accel_x_m_s2"].append(accel_x_m_s2)
    hil_log["accel_y_m_s2"].append(accel_y_m_s2)
    hil_log["accel_z_m_s2"].append(accel_z_m_s2)

    hil_log["gyro_x_rad_s"].append(gyro_x_rad_s)
    hil_log["gyro_y_rad_s"].append(gyro_y_rad_s)
    hil_log["gyro_z_rad_s"].append(gyro_z_rad_s)

    hil_log["pressure_pa"].append(pressure_pa)
    hil_log["true_pressure_pa"].append(environment_pressure_at_asl_m(z))
    hil_log["temperature_k"].append(temperature_k)

    hil_log["latitude_deg"].append(latitude_deg)
    hil_log["longitude_deg"].append(longitude_deg)
    hil_log["altitude_m"].append(altitude_m)

    hil_log["airbrakes_applied_level"].append(airbrakes_applied_level)
    hil_log["mach"].append(mach)
    hil_log["baro_venting_dp_pa"].append(baro_venting_dp_pa)

def enqueue_data(rocketpy_time_s, state, sensors):
    global seq
    global last_rocketpy_callback_time_s

    # Drop duplicated RocketPy callbacks at the same simulated time.
    # The packet timestamp sent to the FC is offset by the calibration duration,
    # but duplicate detection must stay on RocketPy's raw callback time.
    if (
        last_rocketpy_callback_time_s is not None
        and abs(rocketpy_time_s - last_rocketpy_callback_time_s) < TIMESTAMP_EPS
    ):
        return

    fc_hil_sim_time_s = PREFLIGHT_FC_DURATION_S + rocketpy_time_s
    capture_hil_sim_time_s = PREFLIGHT_DURATION_S + rocketpy_time_s

    if seq % sampling_rate == 0:
        print(
            f"hil_sim_time={fc_hil_sim_time_s:.6f}s | "
            f"capture_time={capture_hil_sim_time_s:.6f}s | "
            f"rocketpy_time={rocketpy_time_s:.6f}s | seq={seq}"
        )

    # Extract RocketPy truth state: inertial position/velocity + body attitude.
    x = require_callback_float(state, "x", "state")
    y = require_callback_float(state, "y", "state")
    z = require_callback_float(state, "z", "state")

    vx = require_callback_float(state, "vx", "state")
    vy = require_callback_float(state, "vy", "state")
    vz = require_callback_float(state, "vz", "state")

    e0 = require_callback_float(state, "e0", "state")
    e1 = require_callback_float(state, "e1", "state")
    e2 = require_callback_float(state, "e2", "state")
    e3 = require_callback_float(state, "e3", "state")

    omega1 = require_callback_float(state, "omega1", "state")
    omega2 = require_callback_float(state, "omega2", "state")
    omega3 = require_callback_float(state, "omega3", "state")

    # Extract sensor payload sent to the FC. Accelerometer and gyroscope are
    # already S_out.
    accel_x_m_s2 = require_callback_float(sensors, "ax", "sensors")
    accel_y_m_s2 = require_callback_float(sensors, "ay", "sensors")
    accel_z_m_s2 = require_callback_float(sensors, "az", "sensors")
    gyro_x_rad_s = require_callback_float(sensors, "gx", "sensors")
    gyro_y_rad_s = require_callback_float(sensors, "gy", "sensors")
    gyro_z_rad_s = require_callback_float(sensors, "gz", "sensors")
    pressure_pa = require_callback_float(sensors, "p", "sensors")
    latitude_deg = require_callback_float(sensors, "lat", "sensors")
    longitude_deg = require_callback_float(sensors, "lon", "sensors")
    altitude_m = require_callback_float(sensors, "alt", "sensors")

    # RocketPy's state-and-sensors logger does not expose barometer temperature in the
    # state-and-sensors callback. If the callback provides it, use it. Otherwise
    # derive it explicitly from the configured Environment at current altitude.
    if "temperature" in sensors:
        temperature_k = require_callback_float(sensors, "temperature", "sensors")
    else:
        temperature_k = environment_temperature_at_asl_m(altitude_m) # since altitude_m could be noisy, also the temperature will be noisy.
    temperature_k = barometer_temperature_k(temperature_k)

    # Airbrake venting: open brakes raise the pressure at the barometer vent holes
    mach = freestream_mach(z, vx, vy, vz)
    baro_venting_dp_pa = 0.0
    if baro_venting_enabled:
        baro_venting_dp_pa = sample_baro_venting_dp_pa(applied_airbrakes_level, mach)
        pressure_pa += baro_venting_dp_pa

    # Build and send the payload to the FC
    payload = hil_communication.build_sim_input_payload(
        sequence_number=seq,
        hil_sim_time_s=fc_hil_sim_time_s,
        ax_m_s2=accel_x_m_s2,
        ay_m_s2=accel_y_m_s2,
        az_m_s2=accel_z_m_s2,
        gx_rad_s=gyro_x_rad_s,
        gy_rad_s=gyro_y_rad_s,
        gz_rad_s=gyro_z_rad_s,
        quaternion_w=e0,
        quaternion_x=e1,
        quaternion_y=e2,
        quaternion_z=e3,
        pressure_pa=pressure_pa,
        temperature_k=temperature_k,
        latitude_deg=latitude_deg,
        longitude_deg=longitude_deg,
        altitude_m=altitude_m,
    )
    mailbox.put(payload)

    # Log only packets that were actually queued
    append_hil_log_sample(
        seq_value=seq, hil_sim_time_s=capture_hil_sim_time_s,
        accel_x_m_s2=accel_x_m_s2,
        accel_y_m_s2=accel_y_m_s2,
        accel_z_m_s2=accel_z_m_s2,
        gyro_x_rad_s=gyro_x_rad_s,
        gyro_y_rad_s=gyro_y_rad_s,
        gyro_z_rad_s=gyro_z_rad_s,
        pressure_pa=pressure_pa,
        temperature_k=temperature_k,
        latitude_deg=latitude_deg,
        longitude_deg=longitude_deg,
        altitude_m=altitude_m,
        x=x, y=y, z=z, 
        vx=vx, vy=vy, vz=vz, 
        e0=e0, e1=e1, e2=e2, e3=e3,
        omega1=omega1, omega2=omega2, omega3=omega3,
        airbrakes_applied_level=applied_airbrakes_level,
        mach=mach,
        baro_venting_dp_pa=baro_venting_dp_pa,
    )

    # Update only after the packet has actually been queued and logged.
    last_rocketpy_callback_time_s = rocketpy_time_s
    seq += 1


# ----------------------------------------------------------------------
# PRE-FLIGHT CALIBRATION STREAM
# ----------------------------------------------------------------------
def require_environment_float(attribute_name):
    """Read a mandatory numeric Environment attribute with context."""
    if not hasattr(env, attribute_name):
        raise AttributeError(f"RocketPy Environment is missing required attribute {attribute_name!r}")

    value = getattr(env, attribute_name)
    try:
        return float(value)
    except (TypeError, ValueError) as exc:
        raise TypeError(
            f"RocketPy Environment.{attribute_name} must be numeric, got {value!r}"
        ) from exc


def environment_pressure_at_asl_m(altitude_asl_m):
    try:
        return float(env.pressure(altitude_asl_m))
    except Exception as exc:
        raise RuntimeError(
            f"RocketPy Environment.pressure failed at altitude_asl_m={altitude_asl_m!r}"
        ) from exc


def freestream_mach(z_asl_m, vx, vy, vz):
    """Free-stream Mach from the RocketPy truth state, wind included (as Flight.u_dot does)."""
    try:
        airspeed_x = float(env.wind_velocity_x(z_asl_m)) - vx
        airspeed_y = float(env.wind_velocity_y(z_asl_m)) - vy
        speed_of_sound = float(env.speed_of_sound(z_asl_m))
    except Exception as exc:
        raise RuntimeError(
            f"RocketPy Environment wind/speed of sound failed at altitude_asl_m={z_asl_m!r}"
        ) from exc
    return math.sqrt(airspeed_x ** 2 + airspeed_y ** 2 + vz ** 2) / speed_of_sound


def environment_temperature_at_asl_m(altitude_asl_m):
    try:
        return float(env.temperature(altitude_asl_m))
    except Exception as exc:
        raise RuntimeError(
            f"RocketPy Environment.temperature failed at altitude_asl_m={altitude_asl_m!r}"
        ) from exc


def environment_gravity_at_asl_m(altitude_asl_m):
    """Return RocketPy/Environment gravity magnitude at altitude ASL.

    Environment.gravity is a positive magnitude; the physical gravity vector in
    the inertial frame is therefore ``[0, 0, -g]``. For a stationary rocket on
    the rail, the accelerometer measures the opposite support force
    ``[0, 0, +g]``.
    """
    try:
        gravity_model = env.gravity
        if hasattr(gravity_model, "get_value_opt"):
            return float(gravity_model.get_value_opt(altitude_asl_m))
        return float(gravity_model(altitude_asl_m))
    except Exception as exc:
        raise RuntimeError(
            f"RocketPy Environment.gravity failed at altitude_asl_m={altitude_asl_m!r}"
        ) from exc


def get_launch_site_conditions():
    elevation_m = require_environment_float("elevation")

    return {
        "elevation_m": elevation_m,
        "latitude": require_environment_float("latitude"),
        "longitude": require_environment_float("longitude"),
        "pressure_pa": environment_pressure_at_asl_m(elevation_m),
        "temperature_k": environment_temperature_at_asl_m(elevation_m),
        "gravity_m_s2": environment_gravity_at_asl_m(elevation_m),
    }


# ----------------------------------------------------------------------
# CALIBRATION ATTITUDE / ACCELEROMETER GEOMETRY
# ----------------------------------------------------------------------
# Shared frame/sensor transform helpers live in hil_utils.py.
def _accelerometer_sensor_to_body_matrix():
    """Return the accelerometer mounting matrix: ``S_clean -> body``.

    Prefer RocketPy's public pure geometry matrix when available, otherwise use
    the resolved orientation metadata stored when the sensor was constructed.
    """
    accel_sensor = selected_sensor_instances.get("Accelerometer")

    if accel_sensor is not None and hasattr(accel_sensor, "rotation_sensor_to_body"):
        return _matrix_like_to_numpy(accel_sensor.rotation_sensor_to_body)

    sensor_metadata = selected_sensor_metadata.get("Accelerometer", {})

    effective_orientation_matrix = sensor_metadata.get(
        "effective_orientation_matrix_sensor_to_body"
    )
    if effective_orientation_matrix is not None:
        return _matrix_like_to_numpy(effective_orientation_matrix)

    sensor_args = sensor_metadata.get("args", {})
    orientation = sensor_args.get("orientation", [0.0, 0.0, 0.0])

    orientation_array = _numeric_config_array(orientation)
    if orientation_array.shape == (3, 3):
        return orientation_array
    if orientation_array.shape == (3,):
        return _rocketpy_euler313_matrix(orientation_array)

    raise ValueError(
        "Accelerometer orientation must be 3 Euler angles or a 3x3 matrix"
    )


def _accelerometer_cross_axis_matrix():
    """Return RocketPy-style cross-axis mixing: ``S_clean -> S_out``."""
    sensor_metadata = selected_sensor_metadata.get("Accelerometer", {})
    sensor_args = sensor_metadata.get("args", {})
    return _utils_accelerometer_cross_axis_matrix(
        sensor_args.get("cross_axis_sensitivity", 0.0)
    )


def _accelerometer_body_to_clean_sensor_matrix():
    """Return the geometric projection: ``body -> S_clean``."""
    return _utils_accelerometer_body_to_clean_sensor_matrix(
        _accelerometer_sensor_to_body_matrix()
    )


def _stationary_acceleration_sensor_frame(
    *,
    gravity_m_s2,
    body_to_inertial,
):
    """Return stationary accelerometer output for a fixed rocket attitude.

    A supported rocket measures upward specific force ``[0, 0, +g]`` in
    inertial axes, both on the rail and after landing.

    The stationary payload follows this frame chain:

        I(+Z support) -> B -> S_clean -> S_out
    """
    body_to_clean_sensor = _accelerometer_body_to_clean_sensor_matrix()
    clean_sensor_to_output = _accelerometer_cross_axis_matrix()

    specific_force_inertial = np.asarray([0.0, 0.0, gravity_m_s2], dtype=float)
    specific_force_body = body_to_inertial.T @ specific_force_inertial  # I -> B
    specific_force_sensor_clean = body_to_clean_sensor @ specific_force_body  # B -> S_clean
    specific_force_sensor_output = clean_sensor_to_output @ specific_force_sensor_clean  # S_clean -> S_out

    # Replay check: S_out -> S_clean -> B -> I.
    reconstructed_inertial = (
        body_to_inertial
        @ _accelerometer_sensor_to_body_matrix()
        @ np.linalg.inv(clean_sensor_to_output)
        @ specific_force_sensor_output
    )

    if reconstructed_inertial[2] <= 0.0:
        raise RuntimeError(
            "Synthetic stationary accelerometer vector is not pointing upward in "
            "the inertial frame. Check attitude and sensor orientation transforms."
        )

    e0, e1, e2, e3 = _rotation_matrix_to_rocketpy_quaternion(body_to_inertial)

    return {
        "sensor_output_m_s2": tuple(float(component) for component in specific_force_sensor_output),
        "sensor_clean_m_s2": tuple(float(component) for component in specific_force_sensor_clean),
        "body_m_s2": tuple(float(component) for component in specific_force_body),
        "inertial_m_s2": tuple(float(component) for component in specific_force_inertial),
        "reconstructed_inertial_m_s2": tuple(float(component) for component in reconstructed_inertial),
        "attitude_quaternion": (e0, e1, e2, e3),
        "body_to_inertial": body_to_inertial,
    }


# ----------------------------------------------------------------------
# CALIBRATION SENSOR MODEL REUSE
# ----------------------------------------------------------------------
def _apply_scalar_sensor_pipeline(sensor, value):
    """
    Apply the same scalar sensor post-processing used by RocketPy sensors:
    noise/random walk/bias -> temperature drift -> quantization.

    This intentionally calls the sensor object's own methods instead of
    duplicating the noise model in HIL code.
    """
    value = float(value)
    value = sensor.apply_noise(value)
    value = sensor.apply_temperature_drift(value)
    value = sensor.quantize(value)
    return float(value)


def _apply_vector_sensor_pipeline(sensor, values):
    """
    Apply the same vector sensor post-processing used by RocketPy inertial
    sensors: temperature drift -> noise/random walk/bias -> quantization.

    Returns a plain tuple so it can be packed into the HIL protocol.
    """
    from rocketpy.mathutils.vector_matrix import Vector

    value = Vector(values)
    value = sensor.apply_temperature_drift(value)
    value = sensor.apply_noise(value)
    value = sensor.quantize(value)

    return float(value.x), float(value.y), float(value.z)


def _offset_lat_lon(latitude_deg, longitude_deg, east_m, north_m):
    """Convert local GNSS meter offsets into latitude/longitude coordinates.

    RocketPy's GNSS receiver perturbs local east/north position in meters,
    computes drift and bearing from that local vector, then projects the result
    from the launch-site latitude/longitude over the configured earth radius.
    """
    earth_radius_m = float(env.earth_radius)

    # Match RocketPy's local-vector convention: x is east, y is north. Bearing
    # is clockwise from north and then used for the great-circle projection.
    drift_m = (east_m**2 + north_m**2) ** 0.5
    bearing_rad = 2 * math.pi - math.atan2(-east_m, north_m)

    latitude_rad = math.radians(float(latitude_deg))
    longitude_rad = math.radians(float(longitude_deg))
    angular_distance = drift_m / earth_radius_m

    offset_latitude_rad = math.asin(
        math.sin(latitude_rad) * math.cos(angular_distance)
        + math.cos(latitude_rad) * math.sin(angular_distance) * math.cos(bearing_rad)
    )
    offset_longitude_rad = longitude_rad + math.atan2(
        math.sin(bearing_rad) * math.sin(angular_distance) * math.cos(latitude_rad),
        math.cos(angular_distance)
        - math.sin(latitude_rad) * math.sin(offset_latitude_rad),
    )

    offset_longitude_deg = (math.degrees(offset_longitude_rad) + 540.0) % 360.0 - 180.0

    return math.degrees(offset_latitude_rad), offset_longitude_deg


def _apply_gnss_sensor_pipeline(sensor, latitude_deg, longitude_deg, altitude_m):
    """Apply RocketPy's GNSS accuracy model to stationary calibration data."""
    # NOTE: Mirror RocketPy GnssReceiver.measure(): position_accuracy is applied to
    # local east/north meter coordinates, altitude_accuracy is applied directly
    # to altitude, then the noisy local horizontal vector is converted to GPS.
    east_m = np.random.normal(0.0, sensor.position_accuracy)
    north_m = np.random.normal(0.0, sensor.position_accuracy)
    altitude_m = np.random.normal(float(altitude_m), sensor.altitude_accuracy)
    latitude_deg, longitude_deg = _offset_lat_lon(
        latitude_deg,
        longitude_deg,
        east_m,
        north_m,
    )

    return latitude_deg, longitude_deg, altitude_m


def _apply_stationary_sensor_models(
    accel_x_m_s2,
    accel_y_m_s2,
    accel_z_m_s2,
    pressure_pa,
    temperature_k,
    latitude_deg,
    longitude_deg,
    altitude_m,
):
    """
    Pass stationary preflight or postflight values through the selected RocketPy
    sensor objects used during Flight(...).
    
    ``sensor.measure()`` requires a RocketPy Flight state, which these synthetic
    samples do not have. Use the sensor objects' own noise, drift and
    quantization methods, preserving the selected profile and sensor state.

    Clean profile:
        the same methods are called, but the clean sensor configuration should
        have zero noise/bias/drift and zero resolution, so values stay clean.

    Noisy profile:
        the exact configured sensor noise, bias, random walk, temperature drift
        and quantization are applied by the RocketPy sensor objects.

    Temperature is currently not a RocketPy barometer measurement in the state
    logger's callback path. The temperature is derived from the current altitude and the 
    configured Environment, so it is already noisy if the altitude is noisy.
    """
    try:
        accel_sensor = selected_sensor_instances["Accelerometer"]
        barometer_sensor = selected_sensor_instances["Barometer"]
        gnss_sensor = selected_sensor_instances["GnssReceiver"]
    except KeyError as exc:
        raise KeyError(
            "Stationary HIL samples require Accelerometer, Barometer, and GnssReceiver profiles"
        ) from exc

    noisy_accel_x_m_s2, noisy_accel_y_m_s2, noisy_accel_z_m_s2 = _apply_vector_sensor_pipeline(
        accel_sensor,
        (accel_x_m_s2, accel_y_m_s2, accel_z_m_s2),
    )

    noisy_gyro_x_rad_s, noisy_gyro_y_rad_s, noisy_gyro_z_rad_s = \
        _apply_vector_sensor_pipeline(
            selected_sensor_instances["Gyroscope"],
            (0.0, 0.0, 0.0),
        )

    noisy_pressure_pa = _apply_scalar_sensor_pipeline(barometer_sensor, pressure_pa)
    
    # GNSS noise in RocketPy doesn't follow the same pipeline of the others.
    # It is NOT: temperature_drift -> noise -> quantize
    noisy_latitude_deg, noisy_longitude_deg, noisy_altitude_m = _apply_gnss_sensor_pipeline(
        gnss_sensor,
        latitude_deg,
        longitude_deg,
        altitude_m,
    )

    # NOTE: this is a fallback for RocketPy versions that do not provide temperature in the callback.
    noisy_temperature_k = barometer_temperature_k(environment_temperature_at_asl_m(noisy_altitude_m))

    return (
        float(noisy_accel_x_m_s2),
        float(noisy_accel_y_m_s2),
        float(noisy_accel_z_m_s2),
        float(noisy_gyro_x_rad_s),
        float(noisy_gyro_y_rad_s),
        float(noisy_gyro_z_rad_s),
        float(noisy_pressure_pa),
        float(noisy_temperature_k),
        float(noisy_latitude_deg),
        float(noisy_longitude_deg),
        float(noisy_altitude_m)
    )


def run_preflight_calibration(mailbox, rate_hz):
    """Send stationary pad samples before Flight(...) is created.

    Samples returned while the FC is ``INACTIVE`` or ``CALIBRATING`` are saved
    in the capture as physical calibration time. Samples returned during
    ``GROUND_SERVICES`` are still sent to the FC, but are omitted from the saved
    time axis. The omitted span is recorded as a ``time_eclipses`` event so plots
    can show where capture time was collapsed.

    This lets the FC stay in CALIBRATING and then GROUND_SERVICES while filling
    its own calibration/filter buffers using the normal MSG_TYPE_SIM_INPUT path.
    The stream stops only after the FC reports READY_FOR_LAUNCH, which normally
    happens after the operator acts through Ground Services.

    Calibration accelerometer, barometer, and GPS values are passed through the
    same RocketPy sensor objects configured for Flight(...), so clean/noisy
    behavior comes from the selected Sensors profile and is not duplicated here.
    """
    global seq
    global PREFLIGHT_DURATION_S
    global PREFLIGHT_FC_DURATION_S
    global PREFLIGHT_SENT_SAMPLES
    global PREFLIGHT_CAPTURED_CALIBRATION_SAMPLES
    global PREFLIGHT_ECLIPSED_DURATION_S

    sample_period_s = 1.0 / float(rate_hz)
    conditions = get_launch_site_conditions()

    launch_site_pressure_pa = conditions["pressure_pa"]
    launch_site_temperature_k = conditions["temperature_k"]
    launch_site_latitude_deg = conditions["latitude"]
    launch_site_longitude_deg = conditions["longitude"]
    launch_site_elevation_m = conditions["elevation_m"]
    launch_site_gravity_m_s2 = conditions["gravity_m_s2"]

    flight_args = prepare_rocketpy_kwargs(require_config_section(cfg, "Flight"), CONFIG_DIR)
    rail_inclination_deg = float(flight_args["inclination"])
    rail_heading_deg = float(flight_args["heading"])

    calibration_geometry = _stationary_acceleration_sensor_frame(
        gravity_m_s2=launch_site_gravity_m_s2,
        body_to_inertial=_rail_body_to_inertial_matrix(
            rail_inclination_deg, rail_heading_deg
        ),
    )

    stationary_acceleration_sensor_output_m_s2 = calibration_geometry[
        "sensor_output_m_s2"
    ]
    stationary_acceleration_sensor_clean_m_s2 = calibration_geometry[
        "sensor_clean_m_s2"
    ]
    stationary_acceleration_body_m_s2 = calibration_geometry["body_m_s2"]
    stationary_acceleration_inertial_m_s2 = calibration_geometry["inertial_m_s2"]
    reconstructed_acceleration_inertial_m_s2 = calibration_geometry[
        "reconstructed_inertial_m_s2"
    ]
    initial_attitude_quaternion = calibration_geometry["attitude_quaternion"]

    (
        stationary_accel_x_m_s2,
        stationary_accel_y_m_s2,
        stationary_accel_z_m_s2,
    ) = stationary_acceleration_sensor_output_m_s2
    initial_e0, initial_e1, initial_e2, initial_e3 = initial_attitude_quaternion

    print(
        "[PREFLIGHT] Sending stationary samples at "
        f"{rate_hz} Hz until the FC reports READY_FOR_LAUNCH "
        f"(pressure={launch_site_pressure_pa:.2f} Pa, "
        f"temperature={launch_site_temperature_k:.2f} K, "
        f"g={launch_site_gravity_m_s2:.5f} m/s^2, "
        f"lat={launch_site_latitude_deg:.7f}, "
        f"lon={launch_site_longitude_deg:.7f}, "
        f"alt={launch_site_elevation_m:.2f} m, "
        f"rail_inclination={rail_inclination_deg:.2f} deg, "
        f"rail_heading={rail_heading_deg:.2f} deg, "
        f"sensor_profile={selected_sensor_profile_name})"
    )
    print(
        "[CALIBRATION] ideal stationary accelerometer clean sensor components "
        f"aS_clean=({stationary_acceleration_sensor_clean_m_s2[0]:.6f}, "
        f"{stationary_acceleration_sensor_clean_m_s2[1]:.6f}, "
        f"{stationary_acceleration_sensor_clean_m_s2[2]:.6f}) m/s^2 "
        f"|a|={np.linalg.norm(stationary_acceleration_sensor_clean_m_s2):.6f} m/s^2"
    )
    print(
        "[CALIBRATION] ideal stationary accelerometer payload output "
        f"aS_out=({stationary_accel_x_m_s2:.6f}, "
        f"{stationary_accel_y_m_s2:.6f}, "
        f"{stationary_accel_z_m_s2:.6f}) m/s^2 "
        f"|a|={np.linalg.norm(stationary_acceleration_sensor_output_m_s2):.6f} m/s^2"
    )
    print(
        "[CALIBRATION] stationary specific force check "
        f"body=({stationary_acceleration_body_m_s2[0]:.6f}, "
        f"{stationary_acceleration_body_m_s2[1]:.6f}, "
        f"{stationary_acceleration_body_m_s2[2]:.6f}) m/s^2, "
        f"inertial=({stationary_acceleration_inertial_m_s2[0]:.6f}, "
        f"{stationary_acceleration_inertial_m_s2[1]:.6f}, "
        f"{stationary_acceleration_inertial_m_s2[2]:.6f}) m/s^2, "
        f"replay_check=({reconstructed_acceleration_inertial_m_s2[0]:.6f}, "
        f"{reconstructed_acceleration_inertial_m_s2[1]:.6f}, "
        f"{reconstructed_acceleration_inertial_m_s2[2]:.6f}) m/s^2"
    )
    print(
        "[CALIBRATION] synthetic rail attitude quaternion "
        f"e=({initial_e0:.9f}, {initial_e1:.9f}, "
        f"{initial_e2:.9f}, {initial_e3:.9f})"
    )

    sent_samples = 0
    captured_calibration_samples = 0
    last_reported_phase = None
    consecutive_response_timeouts = 0
    max_consecutive_response_timeouts = 5

    sample_index = 0
    while not command_state.fsm_ready_event.is_set():
        preflight_fc_time_s = sample_index * sample_period_s
        preflight_capture_time_s = captured_calibration_samples * sample_period_s

        (
            sample_accel_x_m_s2,
            sample_accel_y_m_s2,
            sample_accel_z_m_s2,
            sample_gyro_x_rad_s,
            sample_gyro_y_rad_s,
            sample_gyro_z_rad_s,
            sample_pressure_pa,
            sample_temperature_k,
            sample_latitude_deg,
            sample_longitude_deg,
            sample_altitude_m,
        ) = (
            _apply_stationary_sensor_models(
                accel_x_m_s2=stationary_accel_x_m_s2,
                accel_y_m_s2=stationary_accel_y_m_s2,
                accel_z_m_s2=stationary_accel_z_m_s2,
                pressure_pa=launch_site_pressure_pa,
                temperature_k=launch_site_temperature_k,
                latitude_deg=launch_site_latitude_deg,
                longitude_deg=launch_site_longitude_deg,
                altitude_m=launch_site_elevation_m,
            )
        )

        payload = hil_communication.build_sim_input_payload(
            sequence_number=seq,
            hil_sim_time_s=preflight_fc_time_s,
            ax_m_s2=sample_accel_x_m_s2,
            ay_m_s2=sample_accel_y_m_s2,
            az_m_s2=sample_accel_z_m_s2,
            gx_rad_s=sample_gyro_x_rad_s,
            gy_rad_s=sample_gyro_y_rad_s,
            gz_rad_s=sample_gyro_z_rad_s,
            quaternion_w=initial_e0,
            quaternion_x=initial_e1,
            quaternion_y=initial_e2,
            quaternion_z=initial_e3,
            pressure_pa=sample_pressure_pa,
            temperature_k=sample_temperature_k,
            latitude_deg=sample_latitude_deg,
            longitude_deg=sample_longitude_deg,
            altitude_m=sample_altitude_m,
        )
        previous_response_id = command_state.get_fsm_response_id()
        mailbox.put(payload)

        try:
            fsm_state, fsm_name = command_state.wait_for_fsm_response(
                previous_response_id,
                preflight_fc_time_s,
            )
        except TimeoutError as exc:
            mailbox.clear()
            consecutive_response_timeouts += 1
            print(
                "[PREFLIGHT] no FC response for sample "
                f"{sample_index + 1} response "
                f"({consecutive_response_timeouts}/"
                f"{max_consecutive_response_timeouts}): {exc}"
            )
            if consecutive_response_timeouts >= max_consecutive_response_timeouts:
                raise
            continue

        consecutive_response_timeouts = 0
        sent_samples += 1
        capture_sample = fsm_state in (
            hil_communication.FSM_STATE_INACTIVE,
            hil_communication.FSM_STATE_CALIBRATING,
        )

        if capture_sample:
            append_hil_log_sample(
                seq_value=seq,
                hil_sim_time_s=preflight_capture_time_s,
                accel_x_m_s2=sample_accel_x_m_s2,
                accel_y_m_s2=sample_accel_y_m_s2,
                accel_z_m_s2=sample_accel_z_m_s2,
                gyro_x_rad_s=sample_gyro_x_rad_s,
                gyro_y_rad_s=sample_gyro_y_rad_s,
                gyro_z_rad_s=sample_gyro_z_rad_s,
                pressure_pa=sample_pressure_pa,
                temperature_k=sample_temperature_k,
                latitude_deg=sample_latitude_deg,
                longitude_deg=sample_longitude_deg,
                altitude_m=sample_altitude_m,

                # Synthetic stationary truth state for pre-Flight calibration.
                # Use the same rail attitude used to create the synthetic
                # accelerometer samples so the 3D replay is physically consistent.
                x=0.0, y=0.0, z=launch_site_elevation_m,
                vx=0.0, vy=0.0, vz=0.0,
                e0=initial_e0, e1=initial_e1, e2=initial_e2, e3=initial_e3,
                omega1=0.0, omega2=0.0, omega3=0.0,
            )
            captured_calibration_samples += 1

        if (
            sample_index == 0
            or (sample_index + 1) % max(1, rate_hz) == 0
            or fsm_name != last_reported_phase
        ):
            last_reported_phase = fsm_name
            print(
                f"[PREFLIGHT] sample {sample_index + 1} "
                f"hil_sim_time={preflight_fc_time_s:.3f}s "
                f"capture_time={preflight_capture_time_s:.3f}s "
                f"seq={seq} fsm={fsm_name} "
                f"capture={'yes' if capture_sample else 'no'} "
                f"p={sample_pressure_pa:.2f}Pa T={sample_temperature_k:.2f}K "
                f"a=({sample_accel_x_m_s2:.3f},"
                f"{sample_accel_y_m_s2:.3f},"
                f"{sample_accel_z_m_s2:.3f}) "
                f"w=({sample_gyro_x_rad_s:.4f},"
                f"{sample_gyro_y_rad_s:.4f},"
                f"{sample_gyro_z_rad_s:.4f}) "
                f"gps=({sample_latitude_deg:.7f},"
                f"{sample_longitude_deg:.7f},"
                f"{sample_altitude_m:.2f})"
            )

        seq += 1
        sample_index += 1

    PREFLIGHT_DURATION_S = captured_calibration_samples * sample_period_s
    PREFLIGHT_FC_DURATION_S = sent_samples * sample_period_s
    PREFLIGHT_SENT_SAMPLES = sent_samples
    PREFLIGHT_CAPTURED_CALIBRATION_SAMPLES = captured_calibration_samples
    PREFLIGHT_ECLIPSED_DURATION_S = max(
        0.0,
        (sent_samples - captured_calibration_samples) * sample_period_s,
    )
    if PREFLIGHT_ECLIPSED_DURATION_S > 0.0:
        hil_events["time_eclipses"].append(
            {
                "label": "GROUND_SERVICES",
                "time_s": PREFLIGHT_DURATION_S,
                "omitted_duration_s": PREFLIGHT_ECLIPSED_DURATION_S,
                "omitted_samples": sent_samples - captured_calibration_samples,
            }
        )
        hil_events["fsm_state"] = [
            (compact_hil_time(event_time_s), state)
            for event_time_s, state in hil_events["fsm_state"]
        ]
        # Estimates recorded so far still carry raw FC time (the eclipse length
        # was unknown until now): drop the Ground Services ones, compact the rest.
        with command_state.lock:
            hil_events["fc_estimates"] = [
                [compact_hil_time(event_time_s), *values]
                for event_time_s, *values in hil_events["fc_estimates"]
                if not (PREFLIGHT_DURATION_S <= event_time_s < PREFLIGHT_FC_DURATION_S)
            ]
            hil_events["airbrakes_telemetry"] = [
                {**row,
                 "time_s": compact_hil_time(row["time_s"]),
                 "velocity_time_s": compact_hil_time(row["velocity_time_s"])}
                for row in hil_events["airbrakes_telemetry"]
                if not (PREFLIGHT_DURATION_S <= row["time_s"] < PREFLIGHT_FC_DURATION_S)
            ]

    print(
        "[PREFLIGHT] FC reported READY_FOR_LAUNCH after "
        f"{sent_samples} stationary samples "
        f"({captured_calibration_samples} calibration samples captured, "
        f"{PREFLIGHT_ECLIPSED_DURATION_S:.3f}s Ground Services eclipsed). "
        "Flight samples will start at "
        f"hil_sim_time={PREFLIGHT_FC_DURATION_S:.3f}s "
        f"(capture_time={PREFLIGHT_DURATION_S:.3f}s)"
    )


def run_postflight_recovery(mailbox, rate_hz):
    """Keep sending stationary samples after impact until the FC recovers."""
    global seq

    if last_rocketpy_callback_time_s is None:
        raise RuntimeError("RocketPy Flight produced no HIL samples")

    sample_period_s = 1.0 / float(rate_hz)
    last_flight_fc_time_s = PREFLIGHT_FC_DURATION_S + last_rocketpy_callback_time_s
    fsm_state, _ = command_state.wait_for_fsm_response(-1, last_flight_fc_time_s)
    if fsm_state == hil_communication.FSM_STATE_RECOVERED:
        return 0

    conditions = get_launch_site_conditions()
    landing_x = hil_log["x"][-1]
    landing_y = hil_log["y"][-1]
    landing_latitude, landing_longitude = _offset_lat_lon(
        conditions["latitude"], conditions["longitude"], landing_x, landing_y
    )
    landing_attitude = tuple(hil_log[key][-1] for key in ("e0", "e1", "e2", "e3"))
    stationary_geometry = _stationary_acceleration_sensor_frame(
        gravity_m_s2=conditions["gravity_m_s2"],
        body_to_inertial=_rocketpy_body_to_inertial_matrix(*landing_attitude),
    )
    stationary_acceleration = stationary_geometry["sensor_output_m_s2"]
    landing_attitude = stationary_geometry["attitude_quaternion"]

    print(f"[POSTFLIGHT] Sending stationary {selected_sensor_profile_name} samples "
          f"at {rate_hz} Hz until RECOVERED")
    for sample_index in range(POSTFLIGHT_MAX_DURATION_S * rate_hz):
        fc_time_s = last_flight_fc_time_s + (sample_index + 1) * sample_period_s
        (
            ax, ay, az, gx, gy, gz, pressure_pa, temperature_k,
            latitude, longitude, altitude_m,
        ) = _apply_stationary_sensor_models(
            accel_x_m_s2=stationary_acceleration[0],
            accel_y_m_s2=stationary_acceleration[1],
            accel_z_m_s2=stationary_acceleration[2],
            pressure_pa=conditions["pressure_pa"],
            temperature_k=conditions["temperature_k"],
            latitude_deg=landing_latitude,
            longitude_deg=landing_longitude,
            altitude_m=conditions["elevation_m"],
        )
        payload = hil_communication.build_sim_input_payload(
            sequence_number=seq,
            hil_sim_time_s=fc_time_s,
            ax_m_s2=ax, ay_m_s2=ay, az_m_s2=az,
            gx_rad_s=gx, gy_rad_s=gy, gz_rad_s=gz,
            quaternion_w=landing_attitude[0],
            quaternion_x=landing_attitude[1],
            quaternion_y=landing_attitude[2],
            quaternion_z=landing_attitude[3],
            pressure_pa=pressure_pa,
            temperature_k=temperature_k,
            latitude_deg=latitude,
            longitude_deg=longitude,
            altitude_m=altitude_m,
        )
        previous_response_id = command_state.get_fsm_response_id()
        mailbox.put(payload)
        try:
            fsm_state, fsm_name = command_state.wait_for_fsm_response(
                previous_response_id, fc_time_s
            )
        except TimeoutError:
            # If the FC RECOVERED replay is lost, keeps the capture instead of aborting the whole run
            with command_state.lock:
                last_state = command_state.fsm_state
            if last_state != hil_communication.FSM_STATE_LANDING:
                raise
            print(f"[POSTFLIGHT] Warning: FC stopped responding in LANDING at "
                  f"hil_sim_time={fc_time_s:.3f}s; its final RECOVERED reply was "
                  "probably lost when it rebooted. Ending the run without it.")
            return sample_index

        append_hil_log_sample(
            seq_value=seq,
            hil_sim_time_s=compact_hil_time(fc_time_s),
            accel_x_m_s2=ax, accel_y_m_s2=ay, accel_z_m_s2=az,
            gyro_x_rad_s=gx, gyro_y_rad_s=gy, gyro_z_rad_s=gz,
            pressure_pa=pressure_pa, temperature_k=temperature_k,
            latitude_deg=latitude, longitude_deg=longitude, altitude_m=altitude_m,
            x=landing_x, y=landing_y, z=conditions["elevation_m"],
            e0=landing_attitude[0], e1=landing_attitude[1],
            e2=landing_attitude[2], e3=landing_attitude[3],
        )
        seq += 1
        if fsm_state == hil_communication.FSM_STATE_RECOVERED:
            print(f"[POSTFLIGHT] RECOVERED after {(sample_index + 1) * sample_period_s:.2f}s "
                  f"of stationary samples")
            return sample_index + 1

    # Keep the capture, it shows why the FC did not recover
    print(f"[POSTFLIGHT] WARNING: FC remained in {fsm_name} after {POSTFLIGHT_MAX_DURATION_S}s")
    return POSTFLIGHT_MAX_DURATION_S * rate_hz


mailbox = hil_communication.OneSlotMailbox()
handlers_dict = {
    "on_open_drogue": on_open_drogue,
    "on_open_main": on_open_main,
    "on_set_air_brakes": on_set_air_brakes,
    "on_fsm_state": on_fsm_state,
    "on_fc_estimate": on_fc_estimate,
    "on_airbrakes_telemetry": on_airbrakes_telemetry,
}
handlers = hil_communication.CommandHandlers(**handlers_dict)

# Connect RocketPy's state/sensor callback to the HIL packet queue.
state_ctrl = rocket.add_state_and_sensors_logger(callback=enqueue_data, sampling_rate=sampling_rate)
print("State Logger... READY")

# Let FC commands set the RocketPy airbrake deployment level in real time.
rocket.add_air_brakes(
    drag_coefficient_curve=airbrakes_drag_function,
    controller_function=airbrakes_controller,
    sampling_rate=sampling_rate,
    clamp=True,
)

esp_connected = threading.Semaphore(0)
esp_reconnected = threading.Semaphore(0)

th = hil_communication.tcp_client_thread_start(
    esp_connected,
    mailbox,
    handlers,
    esp_reconnected,
)

# The simulation waits here until the flight controller TCP server is reachable.
print("Wait for ESP connection...", end="")
esp_connected.acquire()
print("READY")

# Optional startup reset gives the FC a clean state before calibration begins.
if startup_reset_enabled:
    print("[RESET] Sending startup reset to flight controller...")
    command_state.reset()
    mailbox.put(hil_communication.RESET_SIMULATION)

    print("[RESET] Waiting for flight controller to restart HIL TCP server...")
    if not esp_reconnected.acquire(timeout=startup_reset_timeout_s):
        mailbox.put(hil_communication.STOP_COMMUNICATION)
        th.join(timeout=5.0)
        raise TimeoutError(
            "Flight controller did not reconnect after startup reset "
            f"within {startup_reset_timeout_s} s"
        )
    print("[RESET] Flight controller reconnected after startup reset")
else:
    print("[RESET] Startup reset skipped by CLI")

# ----------------------------------------------------------------------
# BUILD CAPTURE METADATA
# ----------------------------------------------------------------------
def build_airbrakes_truth_model(flight):
    """Tables of what RocketPy simulates during the coast (atmosphere, wind,
    drag, mass), so the airbrake controller analysis can run its reference
    predictor from a saved capture without RocketPy."""
    elevation_m = require_environment_float("elevation")
    apogee_agl_m = float(flight.apogee) - elevation_m
    top_m = elevation_m + max(2.0 * apogee_agl_m, 1000.0)
    altitude_asl_m = np.arange(elevation_m, top_m + 10.0, 10.0)

    def sample(function, xs):
        return [float(function.get_value_opt(float(x))) for x in xs]

    mach_grid = np.round(np.arange(0.0, 2.0001, 0.01), 4)
    burn_out_time_s = float(motor.burn_out_time)
    airbrakes_reference_area_m2 = next(
        (float(brake.reference_area) for brake in getattr(rocket, "air_brakes", [])),
        float(rocket.area),
    )
    return {
        "elevation_m": elevation_m,
        "altitude_asl_m": altitude_asl_m.tolist(),
        "density_kg_m3": sample(env.density, altitude_asl_m),
        "speed_of_sound_m_s": sample(env.speed_of_sound, altitude_asl_m),
        "wind_x_m_s": sample(env.wind_velocity_x, altitude_asl_m),
        "wind_y_m_s": sample(env.wind_velocity_y, altitude_asl_m),
        "gravity_m_s2": sample(env.gravity, altitude_asl_m),
        "mach_grid": mach_grid.tolist(),
        "body_cd_power_off": sample(rocket.power_off_drag, mach_grid),
        "burnout_mass_kg": float(rocket.total_mass.get_value_opt(burn_out_time_s + 0.1)),
        "reference_area_m2": float(rocket.area),
        "airbrakes_reference_area_m2": airbrakes_reference_area_m2,
        "burn_out_rocketpy_time_s": burn_out_time_s,
        "burn_out_capture_time_s": PREFLIGHT_DURATION_S + burn_out_time_s,
        "airbrakes_opening_bp_pct": AIRBRAKES_OPENING_BP_PCT.tolist(),
        "airbrakes_mach_bp": AIRBRAKES_MACH_BP.tolist(),
        "airbrakes_cd_table": AIRBRAKES_CD_TABLE.tolist(),
        "notes": (
            "Coast physics RocketPy simulates: drag = 0.5 rho |V_air|^2 (A Cd_body(M) "
            "+ A_brake (Cd_table(level, M) - Cd_table(0, M))), mass constant after burnout. "
            "Altitudes ASL; wind/density/speed of sound from the configured Environment."
        ),
    }


def build_capture_metadata():
    flight_args = prepare_rocketpy_kwargs(require_config_section(cfg, "Flight"), CONFIG_DIR)

    metadata = {
        "seed": seed,
        "rocket": rocket_model,
        "config_path": str(CONFIG_PATH),
        "sampling_rate_hz": sampling_rate,
        "environment": env_args,
        "atmospheric_model": atmospheric_model_args,
        "flight": flight_args,
        "environment_latitude": require_environment_float("latitude"),
        "environment_longitude": require_environment_float("longitude"),
        "environment_elevation_m": require_environment_float("elevation"),
        "rail_length_m": flight_args["rail_length"],
        "inclination_deg": flight_args["inclination"],
        "heading_deg": flight_args["heading"],
        "simulation_start_date_utc": environment_set_date,
        "environment_calls": environment_applied_calls,
        "sensor_profile": selected_sensor_profile_name,
        "barometer_temperature_noise_k": barometer_temperature_noise_k,
        "sensors": selected_sensor_metadata,
        "startup_reset_enabled": startup_reset_enabled,
        "startup_reset_timeout_s": startup_reset_timeout_s,
        "preflight_rate_hz": sampling_rate,
        "preflight_duration_s": PREFLIGHT_DURATION_S,
        "preflight_fc_duration_s": PREFLIGHT_FC_DURATION_S,
        "preflight_sent_samples": PREFLIGHT_SENT_SAMPLES,
        "preflight_captured_calibration_samples": PREFLIGHT_CAPTURED_CALIBRATION_SAMPLES,
        "ground_services_eclipsed_duration_s": PREFLIGHT_ECLIPSED_DURATION_S,
        "postflight_stationary_samples": postflight_samples,
        "postflight_stationary_duration_s": postflight_samples / sampling_rate,
        "airbrakes_controller_params": latest_airbrakes_controller_params,
        "airbrakes_truth_model": airbrakes_truth_model,
        "baro_venting": {
            "enabled": baro_venting_enabled,
            "sigma_rel": baro_venting_sigma_rel,
            "run_bias_rel": baro_venting_bias,
            "model": "pressure_pa += N(m, sigma_rel * m) per sample, m = dp_table(level, mach) * (1 + run_bias_rel)",
            "table_csv": str(AIRBRAKES_BARO_VENTING_CSV),
            "opening_bp_pct": VENTING_OPENING_BP_PCT.tolist(),
            "mach_bp": VENTING_MACH_BP.tolist(),
            "dp_table_pa": VENTING_DP_TABLE_PA.tolist(),
        },
        "notes": (
            "HIL payload stream sent to ESP32 flight controller. "
            "A startup reset is sent before calibration unless disabled. "
            "Preflight stationary samples are sent before Flight(...) is created, "
            "covering calibration and Ground Services until READY_FOR_LAUNCH. "
            "Calibration accelerometer/gyroscope/barometer samples reuse the selected "
            "RocketPy sensor objects for noise, drift, bias and quantization. "
            "In flight the gyroscope payload is the Gyroscope sensor attached to the "
            "rocket, measured by the HilRocketPy Gyroscope.measure(): "
            "body rates omega1..3 go through B -> S_clean -> S_out (same mounting as "
            "the accelerometer) and the Gyroscope object's drift, noise and quantization; "
            "it is sent in rad/s and the FC stores it in deg/s like the BNO055. "
            "While RocketPy's attitude is frozen (rail, and the 3-DOF parachute phase "
            "where omega1..3 keep a stale value) the gyroscope measures a zero rate; "
            "omega1..3 in hil_log stay RocketPy's raw state. "
            "After RocketPy impact, stationary samples at the landing location continue "
            "through the same sensor objects until the FC reports RECOVERED. "
            "The TCP link is closed locally at the end; no final FC reset is sent. "
            "Reference frames: I(+X east,+Y north,+Z up), B(body,+Z nose), "
            "S_clean(orthogonal sensor), S_out(payload after cross-axis mixing)."
        ),
    }

    return metadata


# ----------------------------------------------------------------------
# RUN CALIBRATION, FLIGHT, CLEANUP, AND CAPTURE OUTPUT
# ----------------------------------------------------------------------
capture_file = create_capture_file(BASE_DIR / "hil_captures")
postflight_samples = 0
airbrakes_truth_model = None

try:
    run_preflight_calibration(
        mailbox=mailbox,
        rate_hz=sampling_rate,
    )

    print("Setup completed. Starting Flight...")

    flight_args = prepare_rocketpy_kwargs(require_config_section(cfg, "Flight"), CONFIG_DIR)
    test_flight = Flight(
        rocket=rocket,
        environment=env,
        **flight_args,
    )

    hil_events["rocketpy_apogee"] = [
        rocketpy_apogee_event(test_flight, PREFLIGHT_DURATION_S)
    ]
    apogee_event = hil_events["rocketpy_apogee"][0]
    print(
        "[RocketPy] Authoritative apogee at "
        f"rocketpy_time={apogee_event['rocketpy_time_s']:.3f}s, "
        f"capture_time={apogee_event['time_s']:.3f}s, "
        f"altitude={apogee_event['z']:.2f}m"
    )

    try:
        airbrakes_truth_model = build_airbrakes_truth_model(test_flight)
    except Exception as exc:  # analysis aid only: never lose the capture over it
        print(f"[WARN] Airbrakes truth model not captured: {exc}")

    print("Flight... COMPLETED; waiting for FC recovery")
    postflight_samples = run_postflight_recovery(mailbox, sampling_rate)

finally:
    # End of Python run: do not send MSG_TYPE_SIM_RESET.
    # Just stop producing data and close the TCP socket cleanly.
    mailbox.put(hil_communication.STOP_COMMUNICATION)
    th.join(timeout=5.0)
    if th.is_alive():
        print("[TCP] Warning: communication thread did not stop within timeout")

capture_metadata = build_capture_metadata()
save_hil_capture(
    filename=capture_file,
    hil_log=hil_log,
    hil_events=hil_events,
    metadata=capture_metadata,
)

plot_hil_log(
    hil_log,
    hil_events,
    metadata=capture_metadata,
)

# Keep RocketPy's built-in trajectory plot available for manual debugging.
# test_flight.plots.trajectory_3d()

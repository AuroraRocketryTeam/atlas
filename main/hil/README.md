# RocketPy HIL Simulation

This document is the single technical reference for the current RocketPy hardware-in-the-loop simulation used to drive the ESP32 flight-controller HIL TCP interface.

## Current scope

The current HIL system provides:

- a RocketPy-based simulator launcher;
- JSON/JSONC rocket configuration with formula support;
- explicit sensor profiles selected from the CLI;
- pre-flight stationary calibration before RocketPy `Flight(...)` starts;
- postflight stationary samples until the FC reports `RECOVERED`;
- a lockstep TCP protocol between simulator and flight controller;
- JSON capture files with replay, plots, and run summaries;
- a local mock Manny/FC TCP server for development without hardware;
- shared reference-frame helpers for calibration and 3D replay.

Main files:

| File | Current role |
|---|---|
| `hil_rocketpy.py` | Builds RocketPy objects, streams calibration, flight, and landed samples, waits for FC recovery, then saves and plots the run. |
| `hil_config.py` | Loads JSON/JSONC config, resolves formulas, filters metadata keys, normalizes paths/tuples/pair-lists, applies ordered `_calls`, and resolves sensor profiles. |
| `hil_communication.py` | Implements TCP framing, packet encode/decode, lockstep mailbox, reset handling, and FC command handling. |
| `hil_capture.py` | Saves/loads captures, prints summaries, plots telemetry, and replays 3D attitude/reference-frame data. |
| `hil_utils.py` | Shared rotation, rail-attitude, accelerometer mounting, and cross-axis helpers. |
| `mock_manny_fc_server.py` | Local deterministic FC emulator for protocol and FSM tests. |
| `config/<rocket>/<rocket>_rocketpy_config.jsonc` | Rocket-specific RocketPy/HIL configuration. |

## Installation

### 1. Clone RocketPy
```bash
git clone --depth=1 https://github.com/RocketPy-Team/RocketPy.git
cd RocketPy
```

### 2. Python Environment
```bash
python3 -m venv venv_dev_rocketpy
source venv_dev_rocketpy/bin/activate
```

> [!NOTE] This version is still using the modified version of the RocketPy simulator with the RocketV2 class that exposes "add_state_and_sensors_logger()" method. Consider changing it to the wrapper in order to not depend on the internal code structure of RocketPy.
### 3. Modify RocketPy
1. add ```rocket_v2.py``` in ```RocketPy/rocketpy/rocket/```,
2. modify the ```__init__.py``` in ```RocketPy/rocketpy``` and expose ```RocketV2``` class:
```python
from .rocket import (
    AeroSurface,
    AirBrakes,
    Components,
    EllipticalFins,
    Fins,
    FreeFormFins,
    GenericSurface,
    LinearGenericSurface,
    NoseCone,
    Parachute,
    PointMassRocket,
    RailButtons,
    RocketV2, # modify this line
    Tail,
    TrapezoidalFins)
```
3. modify the ```__init__.py``` in ```RocketPy/rocketpy/rocket``` and expose ```RocketV2``` class:
```python
from rocketpy.rocket.rocket_v2 import RocketV2   # modify this line
```

Bugs:
1. [THIS HAS BEEN FIXED] ~~~change ```RocketPy/rocketpy/simulation/flight.py#L3746```, comment ```tmp_dict[time]._controllers += node._controllers``` (duplicated, adding twice the controllers).~~~
2. Controllers callback are called twice: 
   - [self.__process_sensors_and_controllers_at_current_node(node, phase)](https://github.com/RocketPy-Team/RocketPy/blob/cb15a393ee2d9430cc21c57c98768dc1890a198a/rocketpy/simulation/flight.py#L699-L700)
   - COMMENT THIS ONE OUT in `flight.py#L701`: [for controller in node._controllers:](https://github.com/RocketPy-Team/RocketPy/blob/cb15a393ee2d9430cc21c57c98768dc1890a198a/rocketpy/simulation/flight.py#L701)
3. `accelerometer.py` measure method gives weird values. Instead of -1g+1g=0g, it was giving -1g-1g=-2g and also there was a mix in the reference frames.
   - Modify the Accelerometer class in `rocketpy/sensors/accelerometer.py`. Patch the `measure()` method with the code present in the `accelerometer_patch.py`.
   - Modify the Sensor class in `rocketpy/sensors/sensor.py`. Make the `cross_axis_matrix` an attribute in order to make it visible outside the `init()` method:
      ```python
      self.cross_axis_matrix =  [...] # add self.

      self._total_rotation_sensor_to_body = (
          self.rotation_sensor_to_body @ self.cross_axis_matrix # add self.
      )
      ```
4. `gyroscope.py` measure method projects the body rates with the sensor->body matrix instead of body->sensor, keeps measuring RocketPy's stale omega under a parachute, and applies acceleration sensitivity to the inertial, gravity-free acceleration.
   - Modify the Gyroscope class in `rocketpy/sensors/gyroscope.py`. Patch the `measure()` method with the code present in the `gyroscope_patch.py`, and import `Matrix` next to `Vector` at the top of the file:
      ```python
      from ..mathutils.vector_matrix import Matrix, Vector
      ```
   - `hil_rocketpy.py` checks the installed `Gyroscope.measure()` at startup and refuses to run on an unpatched RocketPy.

### 4. Install RocketPy from source
```bash
pip install -r requirements.txt
pip install .
```

### 5. Run the simulation
- enable the HIL firmware profile as described below, then build and flash `atlas-esp-idf`.
- connect to the board WiFi SoftAP, for example `Aurora AP` at `192.168.4.1`.
- ```bash
  cd main/hil
  python3 hil_rocketpy.py --rocket=fred --sensor-profile=clean
  python3 hil_rocketpy.py --rocket=nemesis --sensor-profile=clean
  ```

The launcher requires an explicit rocket and sensor profile:

```bash
python hil_rocketpy.py --rocket fred --sensor-profile clean
python hil_rocketpy.py --rocket fred --sensor-profile noisy
python hil_rocketpy.py --rocket fred --sensor-profile very_noisy
python hil_rocketpy.py --rocket fred --sensor-profile realistic_noise
python hil_rocketpy.py --rocket fred_ami --sensor-profile realistic_noise
python hil_rocketpy.py --rocket nemesis --sensor-profile realistic_noise
```

Every bundled config (`fred`, `fred_ami`, `nemesis`) defines the same four
profiles: `clean`, `noisy`, `very_noisy` and `realistic_noise`. The last one
uses BNO055/MS5611 noise levels calibrated from water-rocket flight data
(no bias, drift or GNSS noise, which could not be identified reliably).

The FRED and FRED_AMI configs currently use the same offline ICON-D2 forecast
for 14:30 Rome time (13:30 UTC). To fetch a new forecast while online, run:

```bash
python data_analysis/export_fred_icon_d2_atmosphere.py --output main/hil/config/weather/forecast_now.jsonc
python data_analysis/export_fred_icon_d2_atmosphere.py --launch-time 14:30 --output main/hil/config/weather/forecast_1430.jsonc
python data_analysis/export_fred_icon_d2_atmosphere.py --launch-time 17:00 --output main/hil/config/weather/forecast_1700.jsonc
```

Without `--launch-time`, the exporter uses the current minute in Rome. `HH:MM`
uses today's Rome date; use `YYYY-MM-DDTHH:MM` for another date. It interpolates
the surrounding ICON-D2 hourly records, including wind vectors. Replace the
entire `Environment._calls` array in the chosen FRED config with the generated
array before connecting to Manny's Wi-Fi, so `set_date` matches the atmosphere.
The matching `.source.json` file in `config/weather/` stores the raw
Open-Meteo response and request URL. Choose a new output filename when
refreshing a forecast; the exporter does not overwrite existing files.
Both configs use a 70° rail inclination.

Useful options:

```bash
python hil_rocketpy.py --rocket fred --sensor-profile clean --sampling-rate 50
python hil_rocketpy.py --rocket fred --sensor-profile clean --no-startup-reset
python hil_rocketpy.py --rocket fred --sensor-profile clean --startup-reset-timeout 30
python hil_rocketpy.py --rocket nemesis --sensor-profile clean --baro-venting-sigma 0.2
python hil_rocketpy.py --rocket nemesis --sensor-profile clean --no-baro-venting
```

### Airbrake venting disturbance on the barometer

CFD shows that open airbrakes create a high-pressure region that reaches the
barometer vent holes, so the barometer reads above the free-stream static
pressure (`Aurora_Rocketry_Airbrakes_Venting_Barometer.pdf`). The simulator
reproduces this by default. On every flight sample it adds

```
deltaP ~ N(table(level, Mach), sigma * table(level, Mach))
```

to the barometer pressure sent to the FC, drawn fresh for each sample:

- **The table** is
  `components/control/src/tasks/airbrakes/airbrakes_baro_venting_dp_table.csv`
  (Pa; rows are opening %, columns are Mach 0.1–0.9).
- **The inputs** are the airbrake level RocketPy is applying and the
  free-stream Mach, wind included.
- **Outside the table:**
  - below Mach 0.1, deltaP falls linearly to 0 at Mach 0;
  - above Mach 0.9, the last column is held and a warning is printed once.
- **With the brakes closed**, deltaP is exactly 0, so calibration and landed
  samples are unaffected.

`--baro-venting-sigma` sets sigma (a fraction of the table value; default 0.10)
and `--no-baro-venting` turns the effect off. Captures log `mach` and
`baro_venting_dp_pa` per sample plus a `baro_venting` metadata block. The
estimator plot draws "real + airbrake venting ΔP" in the pressure panel.

`hil_capture.py` also opens an *Altitude AGL: clean vs filtered vs
compensated* figure covering the coast from just before the brakes first open
to just after apogee. It shows four series:

- clean altitude, the simulator truth;
- the raw sent pressure, venting included, converted to altitude;
- the FC median filter replayed offline on the sent pressure, uncompensated;
- the same replay with the venting removed exactly (ideal compensation);
- the FC's own compensated estimate.

The replay recovers the FC's median window and its pressure-to-altitude
reference from the FC's own output, so the replayed series are exact. Below
them, an error panel against the clean altitude and the airbrake level with
the ΔP the simulator added. Judge the compensation against the ideal-
compensation curve, not against zero: the ideal curve keeps the median filter's
lag, which no compensation can remove.

The firmware's `HilSimulationTask` accepts fresh readings for both barometers at
18 Hz in simulated time (`HIL_BAROMETER_RATE_HZ`), for every sensor profile and
during both calibration and flight. Between updates it retains the previous
pressure, temperature and timestamp, so altitude processing and HIL calibration
do not consume a held reading twice. Each accepted barometer reading is queued
for recording once.

Keep `--sampling-rate 50` with `realistic_noise`: its coefficients are calibrated
for noise generation at 50 Hz. The receiver selects individual noisy samples
without averaging them. On the 20 ms packet grid, accepted barometer readings
have 40/60 ms spacing, averaging 18 Hz; missed time slots are not replayed.
This approximates the observed rate, without modelling individual SPI stalls.
IMU, accelerometer and GPS still update on every packet and are queued for
recording every second packet (25 Hz by default). Python captures retain the
full input stream; firmware barometer records contain the accepted samples.

The FC endpoint is configured with environment variables:

```bash
HIL_FC_HOST=192.168.4.1 HIL_FC_PORT=5000 python hil_rocketpy.py --rocket fred --sensor-profile clean
```

Local mock run:

```bash
python mock_manny_fc_server.py
HIL_FC_HOST=127.0.0.1 python hil_rocketpy.py --rocket fred --sensor-profile clean
```

## Firmware build profile

The root [`CMakeLists.txt`](../../CMakeLists.txt) has one switch:

```cmake
set(AURORA_HIL_ENABLED ON)
```

`ON` builds the HIL sources and starts the simulator firmware. `OFF` excludes
the HIL sources and builds the normal flight firmware. There is no separate
"support" mode: a firmware either runs HIL or contains no HIL code.

Change this value and build normally from the same ESP-IDF build directory.
CMake reconfigures the affected targets; do not use `menuconfig` or edit
`sdkconfig` to select HIL.

## Configuration model

The config is intentionally close to RocketPy naming. Sections such as `Environment`, `SolidMotor`, `RocketV2`, `add_motor`, and `Flight` map to RocketPy constructors or methods.

Rules:

- non-underscore keys are forwarded to RocketPy after mechanical JSON-to-Python conversion;
- keys starting with `_` are local HIL/config metadata and are not forwarded;
- relative paths are resolved from the selected rocket config folder;
- tuple-like fields are converted from JSON lists to tuples;
- atmospheric pair-list fields such as `pressure`, `temperature`, `wind_u`, and `wind_v` are converted from lists to tuple pairs;
- mandatory sections fail immediately if missing;
- optional rocket components are applied only when their section exists.

Mandatory sections:

```text
Environment
SolidMotor
RocketV2
add_motor
Flight
Sensors
```

### Ordered RocketPy calls

Object setup that cannot be represented as constructor kwargs uses `_calls`. The main case is `Environment`, where `set_date` must run before atmospheric model loading.

```jsonc
"Environment": {
  "latitude": 44.290583,
  "longitude": 12.027111,
  "elevation": 18,
  "max_expected_height": 4500,
  "_calls": [
    {
      "method": "set_date",
      "kwargs": {
        "date": [2025, 5, 9, 12]
      }
    },
    {
      "method": "set_atmospheric_model",
      "kwargs": {
        "type": "Ensemble",
        "file": "Villafranca_ensemble_5to11may2020to2026.nc"
      }
    }
  ]
}
```

The launcher:

1. passes non-underscore keys to `Environment(**kwargs)`;
2. applies `Environment._calls` in list order;
3. rejects direct `set_date`, direct `set_atmospheric_model`, dotted aliases, and top-level environment calls.

### Formulas

Formulas are strings starting with `=` and must evaluate to numbers.

Examples:

```jsonc
"mass": "= $RocketV2._dry_mass + $RocketV2._ballast"
"position": "= $add_tail.position + $add_tail.length"
"cd_s": "= $_cd * $_area"
"_wind_u_ground": "= $_wind_magnitude_ground_m_s * sin(radians($_wind_heading_deg))"
```

Reference rules:

- `$Section.key` reads from the root config;
- `$_local_key` reads from the current object first;
- only whitelisted numeric functions are available;
- cyclic references fail during config loading.

## Sensor profiles

Sensor profiles live under `Sensors._profiles`. The CLI profile name must match the profile key exactly.

Current supported sensor types:

```text
Accelerometer
Gyroscope      (BNO055; requires the patched Gyroscope.measure() from gyroscope_patch.py)
Barometer
GnssReceiver
```

Gyroscope values are in RocketPy units (rad/s); formulas such as
`"=radians(0.014)"` keep the BNO055 datasheet numbers (deg/s) readable.
The `noisy` profiles use the datasheet typical values (rev 1.8, Table 0-2):
range 2000 deg/s, 1/16 deg/s resolution, 0.014 deg/s/sqrt(Hz) noise
(0.1 deg/s rms), +/-1 deg/s zero-rate offset, 1 % cross-axis. `very_noisy`
uses the maximum (3 sigma) values. The bias random walk is not in the
datasheet and is an assumed value.

Rules:

- `clean` is required;
- `clean` starts from zero-noise defaults and may override fields;
- non-clean profiles inherit `clean` by default;
- `_inherits` may point to another profile;
- `"_inherits": null` disables inheritance;
- unknown sensor types fail fast;
- `sampling_rate` is not allowed inside a profile because the launcher injects the CLI sampling rate into all sensors;
- per-sensor `_position` overrides `Sensors._default_position`.

Typical structure:

```jsonc
"Sensors": {
  "_default_position": 0,
  "_profiles": {
    "clean": {
      "Accelerometer": {
        "name": "Clean Accelerometer",
        "consider_gravity": true,
        "orientation": [0, 0, 0]
      },
      "Gyroscope": {
        "name": "Clean Gyroscope",
        "orientation": [0, 0, 0]
      },
      "Barometer": { "name": "Clean Barometer" },
      "GnssReceiver": { "name": "Clean GPS" }
    },
    "noisy": {
      "_inherits": "clean",
      "Accelerometer": {
        "name": "Noisy Accelerometer",
        "measurement_range": 160.0,
        "resolution": 0.005,
        "noise_density": 0.18,
        "noise_variance": 1.0,
        "random_walk_density": 0.02,
        "random_walk_variance": 1.0,
        "constant_bias": 0.35,
        "operating_temperature": 298.15,
        "temperature_bias": 0.002,
        "temperature_scale_factor": 0.003,
        "cross_axis_sensitivity": 0.3
      }
    },
    "very_noisy": {
      "_inherits": "noisy",
      "Accelerometer": {
        "name": "Very Noisy Accelerometer",
        "noise_density": 0.35,
        "random_walk_density": 0.05,
        "constant_bias": 0.75,
        "temperature_bias": 0.006,
        "cross_axis_sensitivity": 1.0
      }
    }
  }
}
```

## Reference frames

![reference frames](reference_frames.png "Ref")

Frame convention:

| Symbol | Meaning | Axes |
|---|---|---|
| `I` | RocketPy inertial frame | `+X` east, `+Y` north, `+Z` up |
| `B` | RocketPy body frame | `+Z` points toward the nose |
| `S_clean` | ideal accelerometer frame | orthogonal sensor axes before cross-axis mixing |
| `S_out` | accelerometer payload frame | values after cross-axis mixing, exactly what is sent/logged |

Accelerometer orientation in config is stored in radians:

```text
orientation = [roll, pitch, roll2]  # intrinsic 3-1-3, radians
```

To avoid RocketPy version ambiguity around degree/radian handling, HIL converts a 3-angle radian orientation into an explicit `S_clean -> B` matrix before constructing the RocketPy accelerometer. Capture metadata stores both the original config and the effective matrix.

Calibration path:

```text
I -> B -> S_clean -> S_out
```

Replay path:

```text
S_out -> S_clean -> B -> I
```

Stationary sign convention:

```text
accel_I.z ~= +1 g
```

A stationary accelerometer measures upward specific force, opposite gravity. If replay reconstructs a downward vector, check `sensor->body`, `body->inertial`, and `S_out->S_clean` transforms.

## Calibration and flight timing

RocketPy launches when `Flight(...)` is instantiated, but the FC needs calibration before launch. The launcher therefore sends manual stationary-pad samples before creating the RocketPy `Flight` object.

Calibration samples contain:

- launch-site latitude, longitude, and elevation;
- environment pressure and temperature;
- synthetic stationary accelerometer data;
- selected sensor-profile noise, drift, bias, and quantization.

The stationary preflight stream continues through calibration and Ground Services,
then ends when the FC reports `READY_FOR_LAUNCH`.

Ground Services time is intentionally eclipsed in captures. The FC still receives
stationary samples during `GROUND_SERVICES`, but those samples are not saved in
`hil_log`. Instead the saved time axis collapses the interval into a
`hil_events.time_eclipses` marker, so plots show the launch-ready transition
without spending many seconds on a flat pre-launch section.

Timing names:

| Name | Meaning |
|---|---|
| `rocketpy_time_s` | raw RocketPy callback time, starts at launch |
| `calibration_sim_time_s` | synthetic time for pre-flight calibration |
| `hil_sim_time_s` | raw monotonic time sent to the FC |
| `capture_time_s` | compact time stored in captures after eclipses are applied |
| `command_sim_time_s` | FC command timestamp returned to Python |

Flight samples sent to the FC are offset by all preflight samples. Flight samples
stored in captures are offset only by captured calibration samples, so
`GROUND_SERVICES` is collapsed out of the saved timeline.

Example:

```text
sampling_rate = 20 Hz
60 samples reported INACTIVE/CALIBRATING     -> 3.0 s captured
240 samples reported GROUND_SERVICES         -> 12.0 s sent but omitted
READY_FOR_LAUNCH returned at FC time         -> 15.0 s
first flight sample sent to FC at            -> 15.0 s
first flight sample stored in capture at     -> 3.0 s
time_eclipses entry:
  {"label": "GROUND_SERVICES", "time_s": 3.0,
   "omitted_duration_s": 12.0, "omitted_samples": 240}
```

## TCP protocol

The simulator and FC use framed binary messages over TCP.

Header:

```text
format: !IHH
fields: magic, payload_length, message_type
```

Message types:

```text
1 MSG_TYPE_SIM_INPUT
2 MSG_TYPE_FC_COMMAND
3 MSG_TYPE_SIM_RESET
4 MSG_TYPE_SIM_RECOVERED_ACK
```

`MSG_TYPE_SIM_RECOVERED_ACK` (empty payload) closes the run: the communication
thread sends it right after handling the FC command that reports `RECOVERED`.
The FC holds its post-recovery reboot until the ACK arrives (or the connection
ends), so the final `RECOVERED` reply is never lost to the restart.

The communication thread uses a one-slot mailbox:

```text
queue one simulator sample -> send -> wait for one FC command -> update state -> send next sample
```

This prevents the simulator from running ahead of the FC.

During preflight and postflight, `hil_rocketpy.py` also waits on
`wait_for_fsm_response()` after queueing each sample. The producer needs the FSM
state from the command packet that corresponds to the sample it just sent:
`INACTIVE`/`CALIBRATING` samples are logged, `GROUND_SERVICES` samples are
eclipsed, `READY_FOR_LAUNCH` stops preflight, and `RECOVERED` stops postflight.
After RocketPy lands, stationary samples use the final landing position and
attitude and the same RocketPy sensor noise models as calibration and flight.
The FC still receives 50 Hz packets and samples the barometer at 18 Hz.
If `RECOVERED` is not reported within 65 seconds of stationary samples, the
launcher raises a timeout instead of marking the flight recovered.

### Simulator input packet

Every simulator sample is sent as `MSG_TYPE_SIM_INPUT`.

```text
format: <IfIfffffffffffffff   ("<IfI" + "f" * 15)
size:   72 bytes (sim_packet_t in HilSimulationTask.cpp)
fields: sequence_number, hil_sim_time_s, host_unix_time_s,
        ax_m_s2, ay_m_s2, az_m_s2,
        gx_rad_s, gy_rad_s, gz_rad_s,
        quaternion_w, quaternion_x, quaternion_y, quaternion_z,
        pressure_pa, temperature_k,
        latitude_deg, longitude_deg, altitude_m
```

The gyroscope (`gx..gz`) is the BNO055 angular rate in the same sensor frame
as `ax..az`. It is sent in rad/s; the FC stores it in `IMUData` in deg/s,
like the real BNO055 driver. The quaternion is RocketPy's truth attitude.

The gyroscope is attached to the RocketPy rocket like the other sensors and
measured by the patched `Gyroscope.measure()` (`gyroscope_patch.py`).
`RocketV2`'s state logger finds the sensors by type and forwards the reading
as `gx..gz`. The body rates `omega1..3` go through `B -> S_clean -> S_out`
with the Accelerometer mounting, then the `Gyroscope` profile object's
temperature drift, noise, bias random walk, constant bias, range clamp and
quantization. While RocketPy's attitude is frozen (rail, and the 3-DOF
parachute phase where `omega1..3` keep a stale value) the patch measures a
zero rate. Pad and landed samples have no RocketPy Flight state, so
`hil_rocketpy.py` passes a zero rate through the same `Gyroscope` object;
they still carry the bias and noise. The `Gyroscope` profile must use the
same orientation as the `Accelerometer` (same BNO055 die) and
`acceleration_sensitivity` 0, because the stationary samples do not model
it; the launcher refuses anything else.

### FC command packet

The FC replies with `MSG_TYPE_FC_COMMAND`.

```text
format: <fBBfB
size:   11 bytes
fields: command_sim_time_s,
        open_main,
        open_drogue,
        airbrakes_deployment,
        fsm_state
```

Known FSM values:

```text
0  INACTIVE
1  CALIBRATING
2  GROUND_SERVICES
3  READY_FOR_LAUNCH
4  LAUNCH
5  ACCELERATED_FLIGHT
6  BALLISTIC_FLIGHT
7  APOGEE
8  STABILIZATION
9  DECELERATION
10 LANDING
11 RECOVERED
```

## Reset behavior

Default startup reset:

1. connect to FC HIL TCP server;
2. send `MSG_TYPE_SIM_RESET`;
3. close the socket;
4. wait for the FC server to restart;
5. reconnect and start calibration.

At the end of a Python run, the launcher does not send another FC reset. It only stops the local TCP thread cleanly.

## Captures, plots, and replay

Each run is saved under `hil_captures/` as JSON.

Capture content:

| Key | Content |
|---|---|
| `metadata` | rocket/config/rate/reset/calibration/environment/flight/sensor-profile summary |
| `hil_log` | every simulator packet queued for the FC |
| `hil_events` | FC commands and FSM transitions |

Current `hil_log` fields:

```text
seq
sim_time_s
x, y, z
vx, vy, vz
e0, e1, e2, e3
omega1, omega2, omega3
accel_x_m_s2, accel_y_m_s2, accel_z_m_s2
gyro_x_rad_s, gyro_y_rad_s, gyro_z_rad_s
pressure_pa, temperature_k
latitude_deg, longitude_deg, altitude_m
```

Current `hil_events` fields:

```text
open_drogue
open_main
airbrakes
fsm_state
time_eclipses
```

`time_eclipses` entries have this shape:

```json
{
  "label": "GROUND_SERVICES",
  "time_s": 3.0,
  "omitted_duration_s": 12.0,
  "omitted_samples": 240
}
```

`time_s` is the compact capture timestamp where the omitted interval appears in
plots. `omitted_duration_s` and `omitted_samples` describe how much raw FC HIL
time was sent but not stored in `hil_log`.

Replot a capture:

```bash
python hil_capture.py hil_captures/<capture>.json
python hil_capture.py hil_captures/<capture>.json --no-show
python hil_capture.py "hil_captures/$(ls hil_captures/ -t | head -n 1)" --replay-only --replay-speed 5
```

Current plots include:

- 3D trajectory and attitude replay;
- altitude and pressure;
- GPS ground track;
- acceleration components and norm;
- temperature;
- FSM timeline;
- airbrakes deployment.
- time eclipse markers on time-series plots.

For FRED and FRED_AMI at Villafranca, the GPS ground track uses
`Villafranca_satellite.jpg` as a background. The Mission Analysis image extent
`(-1043.10, 657.12, -407.15, 593.24)` is relative to the earlier launch point
(44.290583° N, 12.027111° E).
The plot shifts that extent to the 25 Oct launch point (44.2901999° N,
12.0278684° E) for new captures. This is approximate, not a surveyed
georeference. Keep the JPEG beside `hil_capture.py` when replaying captures
elsewhere.

The 3D replay uses RocketPy state and saved accelerometer payloads to reconstruct:

```text
S_out -> S_clean -> B -> I
```

The first stationary sample is used as a diagnostic for the accelerometer sign convention.

The replay window includes a time slider. Moving it jumps the 3D attitude view
and synchronized telemetry cursors to the nearest saved capture sample; pressing
Space pauses/resumes playback and `R` restarts from the first sample.

## Mock Manny server

`mock_manny_fc_server.py` emulates the FC HIL TCP server for local testing.

Currently present behavior:

- starts in calibration;
- reports `READY_FOR_LAUNCH` after a configured number of samples;
- derives pad altitude and pressure references from calibration medians;
- arms launch detection only after readiness;
- detects launch from accelerometer magnitude;
- median-filters altitude and pressure before apogee detection;
- requires consecutive apogee confirmations;
- commands airbrakes during ascent inside a configured AGL band;
- supports `single_main_at_apogee` and `drogue_then_main` recovery modes;
- progresses through `APOGEE -> STABILIZATION -> DECELERATION -> LANDING -> RECOVERED`;
- treats `RECOVERED` as terminal until reset;
- resets and closes the connection on `MSG_TYPE_SIM_RESET`;
- closes the connection on `MSG_TYPE_SIM_RECOVERED_ACK`, emulating the FC reboot.

## Fail-fast policy

The current implementation should fail rather than silently invent plausible data.

Examples:

- missing mandatory config sections fail;
- unknown sensor profiles fail;
- profile names must match exactly;
- unknown sensor types fail;
- environment method calls must use `_calls`;
- `set_date` must precede `set_atmospheric_model` when both are used;
- missing RocketPy callback fields fail with the missing field name;
- environment pressure/temperature lookup failures propagate;
- calibration timeout is fatal;
- protocol size/type mismatches are protocol errors.

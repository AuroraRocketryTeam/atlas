from __future__ import annotations

import numbers
from dataclasses import dataclass
from typing import Any, Callable, Optional, Sequence, List

# Rocket base class
from rocketpy.rocket.rocket import Rocket
from rocketpy.environment.environment import Environment
from rocketpy.control.controller import _Controller
from rocketpy.sensors import Accelerometer, Barometer, GnssReceiver, Gyroscope

# Sensors the state logger forwards, by RocketPy class. They are looked up by
# type, so the order in which they were added to the rocket does not matter.
_LOGGED_SENSOR_TYPES = {
    "accelerometer": Accelerometer,
    "gyroscope": Gyroscope,
    "barometer": Barometer,
    "gnss": GnssReceiver,
}


def _logged_sensors_by_type(sensors):
    """Return the one sensor of each logged type, keyed like _LOGGED_SENSOR_TYPES."""
    found = {}
    for sensor in sensors:
        for key, sensor_class in _LOGGED_SENSOR_TYPES.items():
            if isinstance(sensor, sensor_class):
                if key in found:
                    raise ValueError(f"State logger expects one {key}, got more than one")
                found[key] = sensor

    missing = [key for key in _LOGGED_SENSOR_TYPES if key not in found]
    if missing:
        raise ValueError(
            "State logger requires an accelerometer, gyroscope, barometer and GNSS "
            f"attached to the rocket; missing: {', '.join(missing)}"
        )
    return found

class RocketV2(Rocket):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)

    def add_state_and_sensors_logger(
        self,
        callback,
        sampling_rate,
        controller_name="State Logger"
    ):
        # a collection of objects that the controller function can access and potentially modify.
        _interactive_objects = None
        
        # a list of the initial values of the variables that the controller function returns.
        _initial_observed_variables = None

        # define custom controller
        def _controller_function(
            _sim_time,              # current simulation time in seconds
            _sampling_rate,         # rate at which the controller function is called
            _state,                 # [x, y, z, vx, vy, vz, e0, e1, e2, e3, wx, wy, wz]
            _state_history,         # a record of the rocket's state at each step throughout the simulation
            _observed_variables,    # a list containing the variables that the controller function returns.
            _interactive_objects,   # a list containing the objects that the controller function can interact with
            _sensors,               # list of sensors that are attached to the rocket
            # _flight = None          # flight
        ):
            if _sensors is None:
                print("_sensors is None. Skip.")
                return

            # The most recent measurements of the sensors are provided with the ``sensor.measurement`` attribute.
            # Sensors are found by type, not by the order they were added to the rocket.
            logged_sensors = _logged_sensors_by_type(_sensors)

            accel_clean     = logged_sensors["accelerometer"].measurement
            gyro_clean      = logged_sensors["gyroscope"].measurement
            barometer_clean = logged_sensors["barometer"].measurement
            gnss_clean      = logged_sensors["gnss"].measurement

            if accel_clean is None:
                print("accel_clean is None. Skip.")
                return

            if gyro_clean is None:
                print("gyro_clean is None. Skip.")
                return

            if barometer_clean is None:
                print("barometer_clean is None. Skip.")
                return
            
            if gnss_clean is None:
                print("gnss_clean is None. Skip.")
                return

            if len(accel_clean) != 3:
                raise ValueError(
                    f"Accelerometer measurement must have 3 components, "
                    f"got {len(accel_clean)}: {accel_clean}"
                )

            if len(gyro_clean) != 3:
                raise ValueError(
                    f"Gyroscope measurement must have 3 components, "
                    f"got {len(gyro_clean)}: {gyro_clean}"
                )

            # RocketPy's Barometer.measurement is a scalar pressure in Pa.
            if not isinstance(barometer_clean, numbers.Real):
                raise ValueError(
                    f"Barometer measurement must be a scalar pressure, "
                    f"got {type(barometer_clean).__name__}: {barometer_clean}"
                )

            if len(gnss_clean) != 3:
                raise ValueError(
                    f"GNSS measurement must have 3 components, "
                    f"got {len(gnss_clean)}: {gnss_clean}"
                )
                

            t = _sim_time
            x, y, z = _state[0], _state[1], _state[2]
            vx, vy, vz = _state[3], _state[4], _state[5]
            e0, e1, e2, e3 = _state[6], _state[7], _state[8], _state[9]
            omega1, omega2, omega3 = _state[10], _state[11], _state[12]

            state = {
                "x": x,
                "y": y,
                "z": z,
                "vx": vx,
                "vy": vy,
                "vz": vz,
                "e0": e0,
                "e1": e1,
                "e2": e2,
                "e3": e3,
                "omega1": omega1,
                "omega2": omega2,
                "omega3": omega3
            }

            ax = accel_clean[0]
            ay = accel_clean[1]
            az = accel_clean[2]
            gx = gyro_clean[0]
            gy = gyro_clean[1]
            gz = gyro_clean[2]
            p = barometer_clean
            lat = gnss_clean[0]
            lon = gnss_clean[1]
            alt = gnss_clean[2]

            sensors = {
                "ax": ax,
                "ay": ay,
                "az": az,
                "gx": gx,
                "gy": gy,
                "gz": gz,
                "p": p,
                "lat": lat,
                "lon": lon,
                "alt": alt,
            }

            callback(t, state, sensors)

        _controller = _Controller(
            interactive_objects=_interactive_objects,
            controller_function=_controller_function,
            sampling_rate=sampling_rate,
            initial_observed_variables=_initial_observed_variables,
            name=controller_name
        )

        self._add_controllers(_controller)

        return _controller
    

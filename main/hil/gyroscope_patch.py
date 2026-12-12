# Corrected Gyroscope.measure() for RocketPy (rocketpy/sensors/gyroscope.py).
#
# Replace the measure() method of the Gyroscope class with the method below and
# import Matrix next to Vector at the top of gyroscope.py:
#
#     from ..mathutils.vector_matrix import Matrix, Vector
#
# Differences from the stock method:
# 1. Body rates are projected onto the sensor axes with the body->sensor
#    rotation. The stock method used the sensor->body matrix, which turns the
#    axes the wrong way for any mounting other than the identity.
# 2. Cross-axis sensitivity is output-space mixing applied after that
#    projection, the same chain as the accelerometer patch:
#    B -> S_clean (mounting) -> S_out (cross-axis mixing).
# 3. On the rail and under a parachute RocketPy integrates no rotation (the
#    attitude derivative is zero) but keeps the last omega in the state. The
#    gyroscope measures the rate that actually turns the rocket, so zero.
# 4. Acceleration sensitivity responds to the specific force at the sensor,
#    expressed in the sensor frame. The stock method used the inertial,
#    gravity-free acceleration.
# 5. Temperature drift is applied before the noise, the same order the HIL uses
#    for its stationary pad and landed samples.

    def measure(self, time, **kwargs):
        """Measure the angular velocity of the rocket

        Parameters
        ----------
        time : float
            Current time in seconds.
        kwargs : dict
            Keyword arguments dictionary containing the following keys:

            - u : np.array
                State vector of the rocket.
            - u_dot : np.array
                Derivative of the state vector of the rocket.
            - relative_position : np.array
                Position of the sensor relative to the rocket center of mass.
            - environment : Environment
                Environment object containing the atmospheric conditions.
        """
        u = kwargs["u"]
        u_dot = kwargs["u_dot"]

        # The attitude e0..e3 only changes in RocketPy's 6-DOF phases. On the
        # rail and in the 3-DOF parachute phase its derivative is zero while
        # u[10:13] keeps the last omega: the rocket is not turning.
        attitude_frozen = all(component == 0 for component in u_dot[6:10])

        # Angular velocity of the rocket, in the body frame.
        omega_body = Vector.zeros() if attitude_frozen else Vector(u[10:13])

        # Transform from body axes to ideal orthogonal sensor axes.
        body_to_sensor_rotation = self.rotation_sensor_to_body.transpose
        omega_sensor_clean = body_to_sensor_rotation @ omega_body

        # Apply cross-axis sensitivity as output-space mixing.
        omega_sensor = self._cross_axis_matrix @ omega_sensor_clean

        # Apply the configured sensor imperfections.
        omega_sensor = self.apply_temperature_drift(omega_sensor)
        omega_sensor = self.apply_noise(omega_sensor)

        if self.acceleration_sensitivity != Vector.zeros():
            environment = kwargs["environment"]

            # Position of the sensor relative to the rocket CDM, in the body frame.
            r_body = Vector(kwargs["relative_position"])

            # Specific force of the CDM, f = a - g, in the inertial frame.
            gravity_magnitude = environment.gravity.get_value_opt(u[2])
            gravity_inertial = Vector([0, 0, -gravity_magnitude])
            specific_force_inertial = Vector(u_dot[3:6]) - gravity_inertial

            # Specific force at the sensor, in the body frame.
            inertial_to_body = Matrix.transformation(u[6:10]).transpose
            omega_dot_body = Vector(u_dot[10:13])
            specific_force_body = (
                inertial_to_body @ specific_force_inertial
                + Vector.cross(omega_dot_body, r_body)
                + Vector.cross(omega_body, Vector.cross(omega_body, r_body))
            )

            # g-sensitivity: each sensor axis responds to the specific force
            # along the same axis.
            specific_force_sensor = body_to_sensor_rotation @ specific_force_body
            omega_sensor += self.acceleration_sensitivity & specific_force_sensor

        omega_sensor = self.quantize(omega_sensor)

        self.measurement = tuple(omega_sensor)
        self._save_data((time, *omega_sensor))

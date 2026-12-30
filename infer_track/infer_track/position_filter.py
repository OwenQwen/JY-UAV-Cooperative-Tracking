"""ROS-independent position filter."""

import math

import numpy as np


EARTH_R = 6378137.0


class TargetPositionFilter:
    def __init__(self, measurement_std, acceleration_std, max_speed):
        self.measurement_variance = measurement_std ** 2
        self.acceleration_variance = acceleration_std ** 2
        self.max_speed = max_speed
        self.reference_latitude = None
        self.reference_longitude = None
        self.state = np.zeros((4, 1))
        self.covariance = self._initial_covariance()
        self.stamp = None
        self.last_measurement_stamp = None

    def _initial_covariance(self):
        return np.diag([
            self.measurement_variance,
            self.measurement_variance,
            self.max_speed ** 2,
            self.max_speed ** 2,
        ])

    def _initialize(self, latitude, longitude, stamp):
        self.reference_latitude = latitude
        self.reference_longitude = longitude
        self.state = np.zeros((4, 1))
        self.covariance = self._initial_covariance()
        self.stamp = stamp
        self.last_measurement_stamp = stamp

    def _gps_to_xy(self, latitude, longitude):
        latitude_scale = math.pi * EARTH_R / 180.0
        longitude_scale = math.cos(math.radians(self.reference_latitude)) * latitude_scale
        return (
            (longitude - self.reference_longitude) * longitude_scale,
            (latitude - self.reference_latitude) * latitude_scale,
        )

    def _xy_to_gps(self, x, y):
        latitude_scale = math.pi * EARTH_R / 180.0
        longitude_scale = math.cos(math.radians(self.reference_latitude)) * latitude_scale
        return (
            self.reference_latitude + y / latitude_scale,
            self.reference_longitude + x / longitude_scale,
        )

    def _predict(self, dt):
        transition = np.array([
            [1.0, 0.0, dt, 0.0],
            [0.0, 1.0, 0.0, dt],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ])
        dt2 = dt * dt
        dt3 = dt2 * dt
        dt4 = dt2 * dt2
        process_noise = self.acceleration_variance * np.array([
            [dt4 / 4.0, 0.0, dt3 / 2.0, 0.0],
            [0.0, dt4 / 4.0, 0.0, dt3 / 2.0],
            [dt3 / 2.0, 0.0, dt2, 0.0],
            [0.0, dt3 / 2.0, 0.0, dt2],
        ])
        self.state = transition @ self.state
        self.covariance = transition @ self.covariance @ transition.T + process_noise

    def update(self, latitude, longitude, stamp):
        if not all(math.isfinite(value) for value in (latitude, longitude, stamp)):
            return None
        if self.reference_latitude is None:
            self._initialize(latitude, longitude, stamp)
            return self.result()

        dt = stamp - self.stamp
        if stamp - self.last_measurement_stamp > 3.0:
            self._initialize(latitude, longitude, stamp)
            return self.result()
        if dt <= 0.0:
            return None
        self._predict(dt)
        self.stamp = stamp

        measured_x, measured_y = self._gps_to_xy(latitude, longitude)
        measurement = np.array([[measured_x], [measured_y]])
        observation = np.array([
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
        ])
        measurement_noise = np.eye(2) * self.measurement_variance
        innovation = measurement - observation @ self.state
        innovation_covariance = observation @ self.covariance @ observation.T + measurement_noise
        mahalanobis_squared = (innovation.T @ np.linalg.solve(innovation_covariance, innovation)).item()
        if mahalanobis_squared > 9.21:
            return None
        gain = self.covariance @ observation.T @ np.linalg.inv(innovation_covariance)
        self.state = self.state + gain @ innovation
        identity = np.eye(4)
        self.covariance = (identity - gain @ observation) @ self.covariance

        speed = math.hypot(self.state[2, 0], self.state[3, 0])
        if speed > self.max_speed:
            scale = self.max_speed / speed
            self.state[2, 0] *= scale
            self.state[3, 0] *= scale
        self.last_measurement_stamp = stamp
        return self.result()

    def result(self):
        latitude, longitude = self._xy_to_gps(self.state[0, 0], self.state[1, 0])
        return {
            "target_latitude": float(latitude),
            "target_longitude": float(longitude),
            "target_velocity_x": float(self.state[2, 0]),
            "target_velocity_y": float(self.state[3, 0]),
        }

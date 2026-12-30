"""ROS-independent tracking gate."""

import math


class TrackingGate:
    """保存跟踪开关，并只放行指定车辆的有效偏移."""

    def __init__(self, prediction_lead=0.1, prediction_start_delay=0.2,
                 prediction_stop_delay=3.0):
        self.prediction_lead = prediction_lead
        self.prediction_start_delay = prediction_start_delay
        self.prediction_stop_delay = prediction_stop_delay
        self.requested_enable = False
        self.active_target_id = None
        self.last_target_time = None
        self.last_target = None
        self.control_active = False
        self.uav_velocity_x = 0.0
        self.uav_velocity_y = 0.0
        self.has_direct_uav_velocity = False
        self.uav_displacement_x = 0.0
        self.uav_displacement_y = 0.0
        self.uav_integration_time = None

    @staticmethod
    def stop_message(target_id, now):
        return {
            "enable": False,
            "target_id": target_id,
            "offset_x": 0.0,
            "offset_y": 0.0,
            "stamp": now,
        }

    def predicted_message(self, target, now):
        target_stamp = float(target["stamp"])
        prediction_time = min(
            now + self.prediction_lead,
            target_stamp + self.prediction_stop_delay,
        )
        target_dt = prediction_time - target_stamp
        uav_dt = prediction_time - self.uav_integration_time
        uav_displacement_x = (
            self.uav_displacement_x + self.uav_velocity_x * uav_dt
        )
        uav_displacement_y = (
            self.uav_displacement_y + self.uav_velocity_y * uav_dt
        )
        return {
            "enable": True,
            "target_id": self.active_target_id,
            "offset_x": (
                float(target["offset_x"])
                + float(target.get("target_velocity_x", 0.0)) * target_dt
                - uav_displacement_x
            ),
            "offset_y": (
                float(target["offset_y"])
                + float(target.get("target_velocity_y", 0.0)) * target_dt
                - uav_displacement_y
            ),
            "stamp": prediction_time,
        }

    def update_uav_velocity(self, velocity_x, velocity_y, now):
        if not all(math.isfinite(float(value)) for value in (
            velocity_x, velocity_y, now,
        )):
            return
        if self.uav_integration_time is not None:
            dt = now - self.uav_integration_time
            if dt > 0.0:
                self.uav_displacement_x += self.uav_velocity_x * dt
                self.uav_displacement_y += self.uav_velocity_y * dt
                self.uav_integration_time = now
        self.uav_velocity_x = float(velocity_x)
        self.uav_velocity_y = float(velocity_y)
        self.has_direct_uav_velocity = True

    def _timeout_stop(self, now):
        target_id = self.active_target_id
        self.requested_enable = False
        self.control_active = False
        self.last_target_time = None
        self.last_target = None
        self.uav_integration_time = None
        return self.stop_message(target_id, now)

    def command(self, command, now):
        enable = bool(command["enable"])
        target_id = int(command["target_id"])
        messages = []

        if enable:
            if self.control_active and self.active_target_id != target_id:
                messages.append(self.stop_message(self.active_target_id, now))
            if self.active_target_id != target_id:
                self.last_target_time = None
                self.last_target = None
                self.control_active = False
                self.uav_integration_time = None
            self.requested_enable = True
            self.active_target_id = target_id
            return messages

        if self.control_active:
            messages.append(self.stop_message(self.active_target_id, now))
        self.requested_enable = False
        self.active_target_id = None
        self.last_target_time = None
        self.last_target = None
        self.control_active = False
        self.uav_integration_time = None
        return messages

    def target(self, target, now):
        if not self.requested_enable or int(target["target_id"]) != self.active_target_id:
            return None
        target_stamp = float(target["stamp"])
        if (self.control_active and self.last_target_time is not None
                and target_stamp - self.last_target_time > self.prediction_stop_delay):
            return self._timeout_stop(now)
        self.last_target_time = target_stamp
        self.last_target = dict(target)
        source_uav_velocity_x = float(target.get("uav_velocity_x", 0.0))
        source_uav_velocity_y = float(target.get("uav_velocity_y", 0.0))
        receive_delay = now - self.last_target_time
        self.uav_displacement_x = source_uav_velocity_x * receive_delay
        self.uav_displacement_y = source_uav_velocity_y * receive_delay
        self.uav_integration_time = now
        if not self.has_direct_uav_velocity:
            self.uav_velocity_x = source_uav_velocity_x
            self.uav_velocity_y = source_uav_velocity_y
        self.control_active = True
        return self.predicted_message(target, now)

    def update(self, now):
        if not self.requested_enable or not self.control_active or self.last_target is None:
            return None
        lost_duration = now - self.last_target_time
        if lost_duration + 1e-9 < self.prediction_start_delay:
            return None
        if lost_duration <= self.prediction_stop_delay:
            return self.predicted_message(self.last_target, now)
        return self._timeout_stop(now)

    def stop(self, now):
        if not self.control_active:
            return None
        self.control_active = False
        return self.stop_message(self.active_target_id, now)

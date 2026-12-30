
#!/usr/bin/env python3
"""把当前目标的定位偏移转发给飞行控制节点."""

import json

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from px4_msgs.msg import VehicleLocalPosition

from .tracking_gate import TrackingGate


def json_message(data):
    return String(data=json.dumps(data, allow_nan=False, separators=(",", ":")))


class TrackingNode(Node):
    def __init__(self):
        super().__init__("tracking_node")
        defaults = {
            "update_period": 0.1,
            "prediction_lead": 0.1,
            "prediction_start_delay": 0.2,
            "prediction_stop_delay": 3.0,
            "tracking_command_topic": "/tracking_command",
            "target_positions_topic": "/target_positions",
            "control_offset_topic": "/control_target_offset",
            "uav_velocity_topic": "/fmu/out/vehicle_local_position",
        }
        values = {}
        for name, default in defaults.items():
            self.declare_parameter(name, default)
            values[name] = self.get_parameter(name).value

        reliable_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        sensor_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)

        self.control_pub = self.create_publisher(
            String, values["control_offset_topic"], reliable_qos)
        self.command_sub = self.create_subscription(
            String, values["tracking_command_topic"], self.command_callback, reliable_qos)
        self.target_sub = self.create_subscription(
            String, values["target_positions_topic"], self.target_callback, sensor_qos)
        self.gate = TrackingGate(
            values["prediction_lead"],
            values["prediction_start_delay"],
            values["prediction_stop_delay"],
        )
        self.velocity_sub = self.create_subscription(
            VehicleLocalPosition,
            values["uav_velocity_topic"],
            self.velocity_callback,
            sensor_qos,
        )
        self.timer = self.create_timer(values["update_period"], self.update)
        self.get_logger().info("tracking_node started")

    def now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def publish_commands(self, commands):
        for command in commands:
            self.control_pub.publish(json_message(command))

    def command_callback(self, msg):
        try:
            data = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError) as exc:
            self.get_logger().warning(
                f"Ignoring invalid JSON on tracking command: {exc}")
            return
        commands = self.gate.command(data, self.now_sec())
        self.publish_commands(commands)

    def target_callback(self, msg):
        try:
            data = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError) as exc:
            self.get_logger().warning(
                f"Ignoring invalid JSON on target positions: {exc}")
            return
        command = self.gate.target(data, self.now_sec())
        if command is not None:
            self.control_pub.publish(json_message(command))

    def velocity_callback(self, msg):
        self.gate.update_uav_velocity(
            msg.vy,   # east
            msg.vx,   # north
            self.now_sec(),
        )

    def update(self):
        command = self.gate.update(self.now_sec())
        if command is not None:
            self.control_pub.publish(json_message(command))

    def stop(self):
        command = self.gate.stop(self.now_sec())
        if command is not None:
            self.control_pub.publish(json_message(command))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TrackingNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.stop()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

import rclpy
from rclpy.node import Node
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleLocalPosition, VehicleStatus, VehicleAttitude
import time
import math
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

class PX4Gateway(Node):
    def __init__(self, config):
        super().__init__('px4_gateway')
        self.config = config
        topics = config['topics']

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.offboard_mode_pub = self.create_publisher(
            OffboardControlMode, topics['fmu_in']['offboard_control_mode'], 10)
        self.trajectory_pub = self.create_publisher(
            TrajectorySetpoint, topics['fmu_in']['trajectory_setpoint'], 10)
        self.vehicle_command_pub = self.create_publisher(
            VehicleCommand, topics['fmu_in']['vehicle_command'], 10)

        self.local_pos_sub = self.create_subscription(
            VehicleLocalPosition, topics['fmu_out']['vehicle_local_position'],
            self.local_pos_callback, qos_profile)
        self.status_sub = self.create_subscription(
            VehicleStatus, topics['fmu_out']['vehicle_status'],
            self.status_callback, qos_profile)
        self.attitude_sub = self.create_subscription(
            VehicleAttitude, topics['fmu_out']['vehicle_attitude'],
            self.attitude_callback, qos_profile)

        self.local_pos = None
        self.status = None
        # A stopped session can only be replaced by starting a new node.
        self.stop_reason = None
        self.arm_requested_at = None
        self.timeout = config.get('lost_connection_timeout', 3.0)
        self.yaw = 0.0
        self.last_pos_time = time.monotonic()
        self.last_status_time = time.monotonic()

        self.create_timer(0.1, self.check_connection)

    def local_pos_callback(self, msg):
        self.local_pos = msg
        self.last_pos_time = time.monotonic()

    def is_armed(self):
        return (self.status is not None and
                self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED)

    def status_callback(self, msg):
        # Observe every delivered transition, including two messages arriving
        # between successive mission ticks. Keep telemetry live after a stop.
        was_armed = self.is_armed()
        was_offboard = self.is_offboard()
        self.status = msg
        self.last_status_time = time.monotonic()
        if was_armed and not self.is_armed():
            if msg.arming_state == VehicleStatus.ARMING_STATE_DISARMED:
                self.stop_reason = "DISARMED"
            else:
                self.stop_reason = "ARMING_UNKNOWN"
        elif self.stop_reason is None and self.is_armed() and not self.is_offboard():
            # A confirmed handoff must not resume an old return timer or
            # queued task if another controller later enters Offboard.
            if msg.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_RTL:
                self.stop_reason = "RTL_ACTIVE"
            elif msg.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LAND:
                self.stop_reason = "LANDING"
            elif was_armed and was_offboard:
                self.stop_reason = "OFFBOARD_EXIT"

    def status_is_fresh(self):
        return (self.status is not None and
                time.monotonic() - self.last_status_time <= self.timeout)

    def attitude_callback(self, msg):
        q = msg.q  # 四元数数组 [w, x, y, z]
        siny_cosp = 2.0 * (q[0] * q[3] + q[1] * q[2])
        cosy_cosp = 1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2])
        # 此代码由cjlu的oyld编写于2025
        self.yaw = math.atan2(siny_cosp, cosy_cosp)

    def check_connection(self):
        if self.stop_reason is not None or not self.is_armed() or not self.is_offboard():
            return
        if not self.status_is_fresh() or time.monotonic() - self.last_pos_time > self.timeout:
            self.get_logger().error("Lost connection to PX4! Requesting RTL.")
            self.request_rtl()
            self.stop_reason = "CONNECTION_LOST"

    def is_offboard(self):
        if self.status is None:
            return False
        return self.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD

    def publish_offboard_heartbeat(self):
        if self.stop_reason is not None:
            return
        msg = OffboardControlMode()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = int(time.time() * 1e6)
        self.offboard_mode_pub.publish(msg)

    def publish_trajectory_setpoint(self, north, east, down, yaw=float('nan')):
        if self.stop_reason is not None:
            return
        msg = TrajectorySetpoint()
        msg.position = [north, east, down]
        msg.yaw = yaw
        msg.timestamp = int(time.time() * 1e6)
        self.trajectory_pub.publish(msg)

    def send_command(self, command, param1=0.0, param2=0.0):
        if self.stop_reason is not None:
            return
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = param1
        msg.param2 = param2
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(time.time() * 1e6)
        self.vehicle_command_pub.publish(msg)

    def request_takeoff_once(self):
        # A missed ARMED sample must not cause an automatic second ARM.
        if (self.stop_reason is not None or self.arm_requested_at is not None
                or not self.status_is_fresh()
                or self.status.arming_state != VehicleStatus.ARMING_STATE_DISARMED):
            return
        self.arm_requested_at = time.monotonic()
        self.request_offboard_mode()
        self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)

    def disarm(self):
        self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0)

    def request_offboard_mode(self):
        self.send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)

    def request_rtl(self):
        # 使用 RTL 命令（NAV_RETURN_TO_LAUNCH）而不是模式切换
        self.send_command(VehicleCommand.VEHICLE_CMD_NAV_RETURN_TO_LAUNCH, 0.0, 0.0)
        self.get_logger().info("RTL command sent via NAV_RETURN_TO_LAUNCH.")

    def request_land(self):
        self.send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND, 0.0, 0.0)
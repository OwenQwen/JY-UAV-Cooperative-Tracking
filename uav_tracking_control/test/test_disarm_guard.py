"""Exercise the real gateway callbacks and mission loop without a ROS transport."""
import json
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest
import yaml


class FakeNode:
    def __init__(self, name):
        self.get_logger = Mock()
        self.create_publisher = Mock(side_effect=lambda *args: Mock())
        self.create_subscription = Mock()
        self.create_timer = Mock()


class Status(SimpleNamespace):
    ARMING_STATE_DISARMED = 1
    ARMING_STATE_ARMED = 2
    NAVIGATION_STATE_AUTO_LOITER = 4
    NAVIGATION_STATE_AUTO_RTL = 5
    NAVIGATION_STATE_OFFBOARD = 14
    NAVIGATION_STATE_AUTO_LAND = 18


class Command(SimpleNamespace):
    VEHICLE_CMD_COMPONENT_ARM_DISARM = 400
    VEHICLE_CMD_DO_SET_MODE = 176
    VEHICLE_CMD_NAV_LAND = 21
    VEHICLE_CMD_NAV_RETURN_TO_LAUNCH = 20


@pytest.fixture
def mission():
    # Use the pinned message classes when the ROS overlay is available.
    modules = {
        'rclpy': Mock(),
        'rclpy.node': SimpleNamespace(Node=FakeNode),
        'rclpy.executors': Mock(),
        'rclpy.qos': Mock(),
        'std_msgs.msg': SimpleNamespace(String=SimpleNamespace),
    }
    try:
        import px4_msgs.msg  # noqa: F401
    except ModuleNotFoundError as exc:
        if exc.name != 'px4_msgs':
            raise
        modules['px4_msgs.msg'] = SimpleNamespace(
            OffboardControlMode=SimpleNamespace, TrajectorySetpoint=SimpleNamespace,
            VehicleCommand=Command, VehicleStatus=Status,
            VehicleLocalPosition=SimpleNamespace, VehicleAttitude=SimpleNamespace,
        )
    config = Path(__file__).resolve().parents[1] / 'config' / 'mission.yaml'
    with patch.dict(sys.modules, modules):
        from uav_tracking_control.mission_node import MissionNode
        node = MissionNode(yaml.safe_load(config.read_text(encoding='utf-8')))
        node.gateway.local_pos_callback(SimpleNamespace(x=0.0, y=0.0, z=0.0))
        yield node


def report(node, arm, nav=14):
    node.gateway.status_callback(Status(arming_state=arm, nav_state=nav))


def outputs(node):
    gw = node.gateway
    return tuple(pub.publish.call_count for pub in (
        gw.offboard_mode_pub, gw.trajectory_pub, gw.vehicle_command_pub))


def test_startup_and_normal_takeoff(mission):
    mission.control_loop()
    assert outputs(mission) == (0, 0, 0)
    report(mission, 1, 2)
    mission.control_loop()
    assert outputs(mission) == (1, 1, 0)
    mission.prestream_start -= 3
    report(mission, 1, 2)
    mission.control_loop()
    assert mission.gateway.vehicle_command_pub.publish.call_args.args[0].command == 400
    report(mission, 2)
    mission.gateway.local_pos.z = mission.takeoff_altitude
    mission.control_loop()
    assert mission.takeoff_complete and mission.task_mode == 'IDLE'
    assert outputs(mission)[2] == 2


@pytest.mark.parametrize('phase', ['takeoff', 'waypoint', 'tracking', 'before_offboard'])
def test_disarm_blocks_commands_and_automatic_rearm(mission, phase):
    report(mission, 2, 2 if phase == 'before_offboard' else 14)
    if phase == 'waypoint':
        mission.takeoff_complete = True
        mission.waypoints = [{'type': 'takeoff', 'altitude': 6.0}]
        mission.nav_cmd = {'command': 'start_waypoint_mission'}
    elif phase == 'tracking':
        mission.takeoff_complete = True
        mission.task_mode = 'TRACKING'
        mission.offset_cmd = {'enable': True, 'offset_x': 1.0, 'offset_y': 1.0}
    mission.control_loop()
    before = outputs(mission)
    assert before[2] == 0
    if phase != 'before_offboard':
        assert before[:2] == (1, 1)

    mission.nav_cmd = {'command': 'return_home'}
    report(mission, 1)
    # Exercise the other timer and direct sends before the next mission tick.
    mission.gateway.last_pos_time = 0
    mission.gateway.check_connection()
    mission.gateway.request_takeoff_once()
    mission.control_loop()
    mission.nav_callback(SimpleNamespace(data='{"command":"return_home"}'))
    mission.offset_callback(SimpleNamespace(data=json.dumps({
        'enable': True, 'target_id': 1, 'offset_x': 2, 'offset_y': 2})))
    mission.control_loop()
    assert mission.task_mode == 'DISARMED'
    assert mission.nav_cmd is None and mission.offset_cmd is None
    assert not mission.takeoff_complete
    assert outputs(mission) == before


@pytest.mark.parametrize('loss, reason', [(1, 'DISARMED'), (0, 'ARMING_UNKNOWN')])
def test_loss_between_timer_ticks_is_not_erased(mission, loss, reason):
    report(mission, 2)
    report(mission, loss)
    report(mission, 2)
    assert mission.gateway.is_armed()
    mission.control_loop()
    mission.control_loop()
    assert mission.task_mode == reason
    assert outputs(mission) == (0, 0, 0)


@pytest.mark.parametrize('kind, nav, state', [('rtl', 5, 'RTL_ACTIVE'), ('land', 18, 'LANDING')])
def test_waypoint_handoff_does_not_restart_after_disarm(mission, kind, nav, state):
    report(mission, 2)
    mission.takeoff_complete = True
    mission.waypoints = [{'type': kind}, {'type': 'takeoff'}]
    mission.nav_cmd = {'command': 'start_waypoint_mission'}
    mission.control_loop()
    report(mission, 2, nav)
    mission.control_loop()
    assert mission.mission_state_pub.publish.call_args.args[0].data == state
    report(mission, 1, nav)
    mission.control_loop()
    assert mission.task_mode == 'DISARMED'
    assert outputs(mission) == (0, 0, 1)


def test_stale_disarmed_status_cannot_trigger_arm(mission):
    report(mission, 1)
    mission.control_loop()
    mission.prestream_start -= 4
    mission.gateway.last_status_time -= 4
    mission.control_loop()
    mission.gateway.check_connection()
    assert mission.prestream_start is None
    assert outputs(mission) == (1, 1, 0)
    report(mission, 1)
    mission.control_loop()
    assert outputs(mission) == (2, 2, 0)


def test_no_second_arm_if_confirmation_is_lost(mission):
    report(mission, 1)
    mission.control_loop()
    mission.prestream_start -= 3
    for _ in range(4):
        report(mission, 1)
        mission.control_loop()
    assert outputs(mission)[2] == 2  # one mode request and one ARM
    mission.gateway.arm_requested_at -= 4
    before = outputs(mission)
    mission.control_loop()
    assert mission.task_mode == 'ARM_TIMEOUT'
    report(mission, 2)
    mission.control_loop()
    assert outputs(mission) == before


@pytest.mark.parametrize('nav, state', [(5, 'RTL_ACTIVE'), (4, 'OFFBOARD_EXIT'),
                                        (2, 'OFFBOARD_EXIT')])
def test_offboard_return_cannot_revive_an_old_rtl_timer(mission, nav, state):
    report(mission, 2)
    mission.takeoff_complete = True
    mission.nav_cmd = {'command': 'return_home'}
    mission.control_loop()
    report(mission, 2, nav)
    mission.control_loop()
    assert mission.task_mode == state
    mission._rtl_start_time -= 15
    report(mission, 2)
    mission.control_loop()
    assert outputs(mission) == (1, 1, 1)


def test_active_connection_loss_requests_rtl_once(mission):
    report(mission, 2)
    mission.gateway.last_status_time -= 4
    mission.gateway.check_connection()
    mission.gateway.check_connection()
    mission.control_loop()
    assert mission.task_mode == 'CONNECTION_LOST'
    assert outputs(mission) == (0, 0, 1)
    assert mission.gateway.vehicle_command_pub.publish.call_args.args[0].command == 20

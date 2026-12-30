from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition

def generate_launch_description():
    use_sim_arg = DeclareLaunchArgument('use_target_sim', default_value='true')
    use_target_sim = LaunchConfiguration('use_target_sim')

    control_arg = DeclareLaunchArgument(
        'control', default_value='false', description='SITL only: enable automatic takeoff'
    )

    mission_node = Node(
        package='uav_tracking_control',
        executable='mission_node.py',
        output='screen',
        condition=IfCondition(LaunchConfiguration('control'))
    )

    target_sim_node = Node(
        package='uav_tracking_control',
        executable='target_simulator.py',
        output='screen',
        condition=IfCondition(use_target_sim)
    )

    return LaunchDescription([control_arg, use_sim_arg, mission_node, target_sim_node])

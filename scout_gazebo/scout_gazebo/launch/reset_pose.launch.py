from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {'entity_name': 'scout', 'x': '0.0', 'y': '0.0', 'z': '0.3', 'yaw': '0.0'}
    parameters = {
        name: ParameterValue(LaunchConfiguration(name), value_type=str if name == 'entity_name' else float)
        for name in defaults
    }
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()],
        Node(package='scout_gazebo', executable='reset_pose.py', parameters=[parameters], output='screen'),
    ])

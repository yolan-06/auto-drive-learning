from launch import LaunchDescription
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('scout_gazebo')
    model = PathJoinSubstitution([share, 'urdf', 'base.xacro'])
    description = ParameterValue(Command([FindExecutable(name='xacro'), ' ', model]), value_type=str)
    return LaunchDescription([
        Node(package='joint_state_publisher', executable='joint_state_publisher'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}]),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', PathJoinSubstitution([share, 'config', 'show_robot.rviz'])]),
    ])

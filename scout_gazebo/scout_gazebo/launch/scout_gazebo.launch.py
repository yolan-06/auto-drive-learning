import csv
import math
from pathlib import Path
from xml.etree import ElementTree

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.parameter_descriptions import ParameterValue


def setup(context, share, trackers):
    path = LaunchConfiguration('waypoints_file').perform(context)
    with open(path, newline='') as source:
        row = next(csv.DictReader(source))
    x, y, z, yaw = (float(row[key]) for key in ('x', 'y', 'z', 'yaw'))
    offset = float(LaunchConfiguration('start_lateral_offset').perform(context))
    if not all(map(math.isfinite, (x, y, z, yaw, offset))):
        raise ValueError(f'Invalid initial pose for {path}')

    controller = LaunchConfiguration('controller').perform(context)
    launch = trackers / 'launch' / f'{controller}.launch.xml'
    arguments = {'waypoints_file': path, 'use_sim_time': 'true'}
    if controller == 'pure_pursuit':
        speed = float(LaunchConfiguration('pure_pursuit_speed_kmh').perform(context))
        if not math.isfinite(speed) or speed < 0:
            raise ValueError('pure_pursuit_speed_kmh must be finite and nonnegative')
        if speed > 0:
            arguments.update(velocity_source='1', const_velocity=str(speed))
        arguments['const_lookahead_distance'] = LaunchConfiguration('pure_pursuit_lookahead')
    elif controller == 'mpc_tracker':
        launch = Path(get_package_share_directory('mpc_tracker')) / 'launch' / 'mpc_tracker.launch.xml'
        arguments['speed_in_kmh'] = 'true'

    description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', str(share / 'urdf' / 'base.xacro'),
                 ' robot_namespace:=/scout_sim']),
        value_type=str,
    )
    gazebo = Path(get_package_share_directory('gazebo_ros'))
    world = LaunchConfiguration('world').perform(context)
    use_gnss_imu = LaunchConfiguration('pose_source').perform(context) == 'gnss_imu'
    pose_topic = 'ground_truth_pose' if use_gnss_imu else 'gnss_pose'
    localization = []
    if use_gnss_imu:
        origin = ElementTree.parse(world).find('./world/spherical_coordinates')
        fields = ('latitude_deg', 'longitude_deg', 'elevation', 'heading_deg')
        latitude, longitude, altitude, heading = (
            float(origin.findtext(field, '0.0')) if origin is not None else 0.0 for field in fields
        )
        if heading != 0.0:
            raise ValueError('GNSS/IMU localization expects the Gazebo world frame to align with ENU')
        localization.append(Node(
            package='gnss_localizer', executable='gnss_localizer_fused', name='gnss_localizer',
            parameters=[{
                'use_sim_time': True, 'load_origin': True, 'ori_lat': latitude,
                'ori_lon': longitude, 'ori_alt': altitude,
                'gnss_topic': '/scout_sim/gps/fix', 'imu_topic': '/scout_sim/imu/data',
            }],
            remappings=[('/tf', 'gnss_tf'), ('nav_path', 'gnss_path')],
            arguments=['--ros-args', '--log-level', 'warn'],
        ))

    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo / 'launch' / 'gazebo.launch.py')),
            launch_arguments={'world': world,
                              'gui': LaunchConfiguration('gui'),
                              'verbose': LaunchConfiguration('verbose')}.items(),
        ),
        GroupAction(actions=[
            PushRosNamespace('scout_sim'),
            Node(package='robot_state_publisher', executable='robot_state_publisher',
                 parameters=[{'robot_description': description, 'use_sim_time': True}]),
            Node(package='gazebo_ros', executable='spawn_entity.py',
                 arguments=['-entity', 'scout', '-topic', 'robot_description',
                            '-x', str(x - offset * math.sin(yaw)),
                            '-y', str(y + offset * math.cos(yaw)), '-z', str(z + 0.3),
                            '-Y', str(yaw)], output='screen'),
            Node(package='scout_gazebo', executable='tracking_bridge.py',
                 parameters=[{'use_sim_time': True, 'pose_topic': pose_topic}]),
            *localization,
            GroupAction(condition=IfCondition(LaunchConfiguration('run_tracking')), actions=[
                IncludeLaunchDescription(AnyLaunchDescriptionSource(str(launch)),
                                         launch_arguments=arguments.items()),
                IncludeLaunchDescription(
                    AnyLaunchDescriptionSource(str(trackers / 'launch' / 'frenet_test.launch.xml')),
                    launch_arguments={'waypoints_file': path, 'record_on_start': 'true',
                                      'pose_topic': pose_topic, 'track_progress': 'true',
                                      'output_dir': LaunchConfiguration('output_dir')}.items(),
                ),
            ]),
            Node(package='rviz2', executable='rviz2',
                 arguments=['-d', str(share / 'config' / 'show_car.rviz')],
                 parameters=[{'use_sim_time': True}],
                 condition=IfCondition(LaunchConfiguration('rviz'))),
        ]),
    ]


def generate_launch_description():
    share = Path(get_package_share_directory('scout_gazebo'))
    trackers = Path(get_package_share_directory('pure_pursuit'))
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=str(share / 'worlds' / 'tracking.world')),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('verbose', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('run_tracking', default_value='true'),
        DeclareLaunchArgument('pose_source', default_value='odom', choices=['odom', 'gnss_imu'],
                              description='Controller pose from Gazebo odometry or the GNSS/IMU localizer'),
        DeclareLaunchArgument('pure_pursuit_speed_kmh', default_value='2.0',
                              description='Constant speed override, or 0 to use the CSV speeds'),
        DeclareLaunchArgument('pure_pursuit_lookahead', default_value='2.6'),
        DeclareLaunchArgument('waypoints_file', default_value=str(trackers / 'paths' / 'simulation_path.csv')),
        DeclareLaunchArgument('start_lateral_offset', default_value='0.35'),
        DeclareLaunchArgument('output_dir', default_value='output/scout_gazebo'),
        DeclareLaunchArgument('controller', default_value='pure_pursuit',
                              choices=['pure_pursuit', 'stanley', 'LQR', 'LQR_raw', 'mpc_tracker']),
        OpaqueFunction(function=setup, args=[share, trackers]),
    ])

#!/usr/bin/env bash
# Source this file before building or launching the ROS 2 workspace.
auto_drive_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
auto_drive_humble="${ROS2_HUMBLE_PREFIX:-/opt/ros/humble}"
if [[ ! -r "$auto_drive_humble/setup.bash" ]]; then
    echo "ROS 2 Humble setup is missing: $auto_drive_humble/setup.bash" >&2
    return 1
fi
source "$auto_drive_humble/setup.bash"

auto_drive_deps="${AUTO_DRIVE_ROS2_DEPENDENCIES:-$auto_drive_root/../.ros2_dependencies}"
if [[ -d "$auto_drive_deps/lib/cmake" ]]; then
    export CMAKE_PREFIX_PATH="$auto_drive_deps${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
fi
auto_drive_gazebo="$auto_drive_deps/gazebo"
if [[ -x "$auto_drive_gazebo/usr/bin/gzserver" ]]; then
    auto_drive_gz_ros="$auto_drive_gazebo/opt/ros/humble"
    auto_drive_gz_system="$auto_drive_gazebo/usr/lib/$(gcc -dumpmachine)"
    export PATH="$auto_drive_gazebo/usr/bin:$PATH"
    export AMENT_PREFIX_PATH="$auto_drive_gz_ros${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
    export CMAKE_PREFIX_PATH="$auto_drive_gz_ros:$auto_drive_gazebo/usr${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
    export PYTHONPATH="$auto_drive_gz_ros/local/lib/python3.10/dist-packages${PYTHONPATH:+:$PYTHONPATH}"
    export LD_LIBRARY_PATH="$auto_drive_gz_ros/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}:$auto_drive_gz_system:$auto_drive_gz_system/gazebo-11/plugins"
    export GAZEBO_PLUGIN_PATH="$auto_drive_gz_ros/lib:$auto_drive_gz_system/gazebo-11/plugins${GAZEBO_PLUGIN_PATH:+:$GAZEBO_PLUGIN_PATH}"
    export GAZEBO_MODEL_PATH="$auto_drive_gazebo/usr/share/gazebo-11/models${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"
    export GAZEBO_RESOURCE_PATH="$auto_drive_gazebo/usr/share/gazebo-11${GAZEBO_RESOURCE_PATH:+:$GAZEBO_RESOURCE_PATH}"
    export OGRE_RESOURCE_PATH="$auto_drive_gz_system/OGRE-1.9.0${OGRE_RESOURCE_PATH:+:$OGRE_RESOURCE_PATH}"
    export SDF_PATH="$auto_drive_gazebo/usr/share/sdformat9/sdf${SDF_PATH:+:$SDF_PATH}"
    unset auto_drive_gz_ros auto_drive_gz_system
fi
unset auto_drive_root auto_drive_humble auto_drive_deps auto_drive_gazebo

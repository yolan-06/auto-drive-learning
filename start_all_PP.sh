#!/usr/bin/env bash
set -e

repo_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
setup_file="${AUTO_DRIVE_ROS2_INSTALL:-$repo_dir/install}/setup.bash"
if [[ ! -r "$setup_file" ]]; then
    echo "Build the ROS 2 workspace before launching. Setup file missing: $setup_file" >&2
    exit 1
fi
source "$repo_dir/ros2_env.sh"
source "$setup_file"
exec ros2 launch pure_pursuit simulation.launch.xml "$@"

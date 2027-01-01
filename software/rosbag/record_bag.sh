#!/usr/bin/env bash
set -euo pipefail

usage() {
    echo "Usage: $0 [--costmap] [--camera] <short-name> \"<what is being tested>\""
    exit 1
}

extra=()
while true; do
    case "${1:-}" in
        --costmap) extra+=(/mapping/local_costmap) ;;
        --camera) extra+=(/sensing/camera/image_raw/compressed) ;;
        *) break ;;
    esac
    shift
done
[ $# -eq 2 ] || usage

software="$(cd "$(dirname "$0")/.." && pwd)"
name="$(date +%F_%H%M)_$1"
description="$2"
commit="$(ssh -o BatchMode=yes -o ConnectTimeout=3 raspberrypi 'git -C ~/self-driving-ferrari rev-parse --short HEAD' 2>/dev/null || echo unknown)"

if ! command -v ros2 >/dev/null; then
    echo "Source the ROS setup first"
    exit 1
fi
set +u
source "$software/install/setup.bash"
set -u

topics=(
    /control/mode /goal_pose /control/joypad_cmd /control/mpc_cmd /control/longitudinal_pid_cmd
    /vehicle/ackermann_cmd /vehicle/odom /vehicle/imu_raw /vehicle/status
    /control/tracking_error /localization/odom /localization/filter_state /mapping/map
    /planning/global_path /planning/local_path /planning/local_trajectory
    /sensing/lidar/scan /tf /tf_static /rosout
)

trap : INT
ros2 bag record -o "$software/rosbag/$name" \
    --storage-preset-profile zstd_fast \
    --custom-data "description=$description" "commit=$commit" \
    --topics "${topics[@]}" "${extra[@]}" || true

if [ -f "$software/rosbag/$name/metadata.yaml" ]; then
    echo "| $name | $commit | $description | |" >> "$software/rosbag/README.md"
    echo "Saved in $software/rosbag/$name"
fi

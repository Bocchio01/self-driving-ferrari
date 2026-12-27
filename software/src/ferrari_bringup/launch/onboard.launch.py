import os
import sys

from ament_index_python import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

sys.path.insert(
    0,
    os.path.join(get_package_share_directory("ferrari_bringup"), "launch"),
)
from utils import include_package_launches  # noqa: E402

PACKAGES = [
    "ferrari_control",
    "ferrari_description",
    "ferrari_localization",
    "ferrari_mapping",
    "ferrari_planning",
    "ferrari_sensing",
    "ferrari_vehicle",
]


def generate_launch_description():
    launch_actions = include_package_launches(
        PACKAGES,
        "onboard",
        extra_arguments=[
            ("filter", LaunchConfiguration("filter")),
            ("slam_mode", LaunchConfiguration("slam_mode")),
            ("map_file", LaunchConfiguration("map_file")),
        ],
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("filter", default_value="ekf"),
            DeclareLaunchArgument("slam_mode", default_value="mapping"),
            DeclareLaunchArgument("map_file", default_value=""),
            *launch_actions,
        ]
    )

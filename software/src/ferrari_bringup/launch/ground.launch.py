import os
import sys

from ament_index_python import get_package_share_directory
from launch import LaunchDescription

sys.path.insert(
    0,
    os.path.join(get_package_share_directory("ferrari_bringup"), "launch"),
)
from utils import include_package_launches  # noqa: E402

PACKAGES = [
    "ferrari_control",
    "ferrari_dashboard",
    "ferrari_description",
    "ferrari_planning",
]


def generate_launch_description():
    launch_actions = include_package_launches(PACKAGES, "ground")
    return LaunchDescription([*launch_actions])

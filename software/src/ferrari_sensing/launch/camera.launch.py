import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

CAMERA_CONFIG_FILES = [
    "camera_info_windshield.yaml",
    "camera_info.yaml",
]


def generate_launch_description():

    config_params = os.path.join(
        get_package_share_directory("ferrari_sensing"), "config", CAMERA_CONFIG_FILES[1]
    )

    tuning_file = os.path.join(get_package_share_directory("ferrari_sensing"), "config", "imx219_driving.json")

    camera_node = Node(
        package="ferrari_sensing",
        executable="camera_node",
        name="camera_node",
        namespace="sensing/camera",
        parameters=[
            config_params,
            {
                "image_width": 820,
                "image_height": 616,
                "jpeg_quality": 50,
                "publish_rate": 15,
            },
        ],
        additional_env={"LIBCAMERA_RPI_TUNING_FILE": tuning_file},
    )

    image_proc_node = Node(
        package="image_proc",
        executable="rectify_node",
        name="rectify_node",
        namespace="sensing/camera",
        remappings=[
            ("image", "image_raw"),
            ("image_rect", "image_rect"),
        ],
        parameters=[{"image_transport": "compressed"}],
    )

    return LaunchDescription(
        [
            camera_node,
            image_proc_node,
        ]
    )

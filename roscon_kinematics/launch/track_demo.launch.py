"""The 7-DOF comparison demo: the original arm plus a linear track."""

from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    launch = (
        Path(get_package_share_directory("roscon_kinematics")) / "launch/demo.launch.py"
    )
    return LaunchDescription(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(launch)),
                launch_arguments={"track": "true"}.items(),
            )
        ]
    )

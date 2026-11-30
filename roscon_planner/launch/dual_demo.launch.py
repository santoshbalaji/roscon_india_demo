"""Two IRB1300 arms with individual or coordinated 12-DOF planning."""

from pathlib import Path
import sys

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def nodes(context):
    share = Path(get_package_share_directory("roscon_planner"))
    sys.path.insert(
        0, str(Path(get_package_prefix("roscon_planner")) / "lib/roscon_planner")
    )
    from dual_robot_model import visual_model

    xml = Path(LaunchConfiguration("urdf_file").perform(context)).read_text()
    parameters = {
        key: LaunchConfiguration(key).perform(context)
        for key in (
            "urdf_file",
            "environment_file",
            "planner_parameters",
            "collision_device",
            "mdn_device",
            "surface_ik_method",
            "learned_model",
        )
    }
    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[
                {"robot_description": ParameterValue(visual_model(xml), value_type=str)}
            ],
        ),
        Node(
            package="roscon_planner",
            executable="dual_robot_demo.py",
            output="screen",
            parameters=[parameters],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            output="screen",
            arguments=["-d", str(share / "config/dual.rviz")],
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ]


def generate_launch_description():
    share = Path(get_package_share_directory("roscon_planner"))
    description = Path(get_package_share_directory("roscon_description"))
    kinematics = Path(get_package_share_directory("roscon_kinematics"))
    return LaunchDescription(
        [
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument(
                "urdf_file", default_value=str(description / "urdf/irb1300.urdf")
            ),
            DeclareLaunchArgument(
                "environment_file",
                default_value=str(share / "config/dual_environment.yaml"),
            ),
            DeclareLaunchArgument(
                "planner_parameters",
                default_value=str(share / "config/point_to_point.yaml"),
            ),
            DeclareLaunchArgument(
                "collision_device", default_value="cuda", choices=["cuda", "cpu"]
            ),
            DeclareLaunchArgument(
                "mdn_device", default_value="cuda", choices=["cuda", "cpu"]
            ),
            DeclareLaunchArgument(
                "surface_ik_method", default_value="ipopt", choices=["ipopt", "mdn"]
            ),
            DeclareLaunchArgument(
                "learned_model", default_value=str(kinematics / "models/seed_mdn.json")
            ),
            OpaqueFunction(function=nodes),
        ]
    )

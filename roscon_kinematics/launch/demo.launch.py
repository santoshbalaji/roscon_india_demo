"""Launch either the fixed arm or the same arm on a linear track."""

from pathlib import Path
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def create_nodes(context):
    share = Path(get_package_share_directory("roscon_kinematics"))
    description = Path(get_package_share_directory("roscon_description"))
    track = LaunchConfiguration("track").perform(context).lower() == "true"
    profile = "track" if track else "arm"
    requested_urdf = LaunchConfiguration("urdf_file").perform(context)
    robot_file = (
        Path(requested_urdf)
        if requested_urdf
        else (share / "urdf/track.urdf" if track else description / "urdf/irb1300.urdf")
    )
    robot_file = robot_file.expanduser().resolve()
    parameters = LaunchConfiguration("parameters").perform(context)
    settings = yaml.safe_load(Path(parameters).read_text())["roscon_kinematics"][
        "ros__parameters"
    ]
    training_directory = (
        Path(LaunchConfiguration("training_directory").perform(context)).expanduser()
        / profile
    )
    trained_model = training_directory / "model.json"
    requested_model = LaunchConfiguration("learned_model").perform(context)
    model = requested_model or str(
        trained_model
        if trained_model.exists()
        else share / "models" / ("track_mdn.json" if track else "seed_mdn.json")
    )
    # Only the root and startup joint count change. Solver settings and obstacles
    # remain shared, so the two demos can be compared on the same target poses.
    base = "track_base" if track else settings.get("base_link", "base_link")
    initial = list(settings.get("initial_joints", [0.0] * 6))
    if track and len(initial) == 6:
        initial.insert(0, 0.0)
    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[
                {
                    "robot_description": ParameterValue(
                        robot_file.read_text(), value_type=str
                    )
                }
            ],
        ),
        Node(
            package="roscon_kinematics",
            executable="ik_node",
            name="roscon_kinematics",
            output="screen",
            parameters=[
                parameters,
                {
                    "urdf_file": str(robot_file),
                    "base_link": base,
                    "mdn_device": LaunchConfiguration("mdn_device").perform(context),
                    "collision_device": LaunchConfiguration("collision_device").perform(
                        context
                    ),
                    "initial_joints": initial,
                    "environment_file": LaunchConfiguration("environment_file").perform(
                        context
                    ),
                    "learned_model": model,
                    "trained_model": str(trained_model),
                },
            ],
        ),
        Node(
            package="roscon_kinematics",
            executable="training_node.py",
            output="screen",
            parameters=[
                {
                    "urdf_file": str(robot_file),
                    "base_link": base,
                    "tip_link": settings.get("tip_link", "flange"),
                    "joint_margin": settings.get("joint_margin", 0.01),
                    "training_directory": str(training_directory),
                    "device": LaunchConfiguration("mdn_device").perform(context),
                    "python_executable": LaunchConfiguration("training_python").perform(
                        context
                    ),
                    "samples": int(
                        LaunchConfiguration("training_samples").perform(context)
                    ),
                    "epochs": int(
                        LaunchConfiguration("training_epochs").perform(context)
                    ),
                }
            ],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=[
                "-d",
                str(share / "config" / ("track.rviz" if track else "demo.rviz")),
            ],
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ]


def generate_launch_description():
    share = Path(get_package_share_directory("roscon_kinematics"))
    return LaunchDescription(
        [
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument(
                "track", default_value="false", choices=["true", "false"]
            ),
            DeclareLaunchArgument(
                "urdf_file",
                default_value="",
                description="Optional expanded URDF override",
            ),
            DeclareLaunchArgument(
                "environment_file", default_value=str(share / "config/environment.yaml")
            ),
            DeclareLaunchArgument(
                "learned_model",
                default_value="",
                description="Override the cached/bundled model",
            ),
            DeclareLaunchArgument(
                "parameters", default_value=str(share / "config/solver.yaml")
            ),
            DeclareLaunchArgument(
                "training_directory",
                default_value=str(Path.home() / ".ros/roscon_kinematics"),
            ),
            DeclareLaunchArgument(
                "mdn_device", default_value="cuda", choices=["cuda", "cpu"]
            ),
            DeclareLaunchArgument(
                "collision_device", default_value="cuda", choices=["cuda", "cpu"]
            ),
            DeclareLaunchArgument(
                "training_python",
                default_value=(
                    str(Path(os.environ["VIRTUAL_ENV"]) / "bin/python")
                    if "VIRTUAL_ENV" in os.environ
                    else sys.executable
                ),
            ),
            DeclareLaunchArgument("training_samples", default_value="40000"),
            DeclareLaunchArgument("training_epochs", default_value="80"),
            OpaqueFunction(function=create_nodes),
        ]
    )

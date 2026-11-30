"""Combined point-to-point and surface planning demo. Do not launch the IK/collision demo alongside it."""
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def nodes(context):
    share = Path(get_package_share_directory('roscon_planner'))
    urdf = Path(LaunchConfiguration('urdf_file').perform(context)).expanduser().resolve()
    overrides = {
        'urdf_file': str(urdf),
        **{key: LaunchConfiguration(key).perform(context) for key in
           ('environment_file', 'collision_device', 'mdn_device', 'surface_ik_method', 'learned_model')},
    }
    initial = LaunchConfiguration('initial_joints').perform(context)
    if initial:
        overrides['initial_joints'] = yaml.safe_load(initial)
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(urdf.read_text(), value_type=str)}]),
        Node(package='roscon_planner', executable='planning_node', output='screen',
             parameters=[LaunchConfiguration('parameters').perform(context),
                         overrides]),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', str(share / 'config/demo.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    share = Path(get_package_share_directory('roscon_planner'))
    robot = Path(get_package_share_directory('roscon_description'))
    kinematics = Path(get_package_share_directory('roscon_kinematics'))
    return LaunchDescription([
        DeclareLaunchArgument('collision_device', default_value='cuda', choices=['cuda', 'cpu']),
        DeclareLaunchArgument('mdn_device', default_value='cuda', choices=['cuda', 'cpu']),
        DeclareLaunchArgument('surface_ik_method', default_value='ipopt', choices=['ipopt', 'mdn']),
        DeclareLaunchArgument('learned_model', default_value=str(kinematics / 'models/seed_mdn.json')),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('initial_joints', default_value='',
                              description='Optional joint array; defaults to the configuration file'),
        DeclareLaunchArgument('urdf_file', default_value=str(robot / 'urdf/irb1300.urdf')),
        DeclareLaunchArgument('environment_file', default_value=str(share / 'config/environment.yaml')),
        DeclareLaunchArgument('parameters', default_value=str(share / 'config/point_to_point.yaml')),
        OpaqueFunction(function=nodes),
    ])

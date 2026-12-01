"""Opposing arms weld six long seams on one shared table."""
from pathlib import Path
import sys
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def create_nodes(context):
    package = Path(get_package_share_directory('roscon_welding_demo'))
    sys.path.insert(0, str(Path(get_package_prefix('roscon_welding_demo')) / 'lib/roscon_welding_demo'))
    from dual_welding_cell import build_cell
    # Keep generated files alive until the launch description is released.
    directory = tempfile.TemporaryDirectory(prefix='dual-welding-')
    build_cell(get_package_share_directory('roscon_description'), package,
               directory.name)
    cell = Path(directory.name)
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda context: directory.cleanup() or [])])),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue((cell / 'cell.urdf').read_text(), value_type=str)}]),
        Node(package='roscon_welding_demo', executable='dual_welding_demo', output='screen',
             parameters=[{'cell_directory': directory.name, 'play': True,
                          'backend': LaunchConfiguration('backend').perform(context),
                          'ik_method': LaunchConfiguration('ik_method').perform(context),
                          'optimizer': LaunchConfiguration('optimizer').perform(context),
                          'collision_device': LaunchConfiguration('collision_device').perform(context),
                          'playback_speed': float(LaunchConfiguration('playback_speed').perform(context))}]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(package / 'config/dual.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('ik_method', default_value='ipopt', choices=['ipopt', 'mdn_dls']),
        DeclareLaunchArgument('backend', default_value='fcl', choices=['fcl', 'spheres', 'sdf']),
        DeclareLaunchArgument('optimizer', default_value='none', choices=['none', 'chomp']),
        DeclareLaunchArgument('collision_device', default_value='cpu', choices=['cpu', 'cuda']),
        DeclareLaunchArgument('playback_speed', default_value='1.0',
                              description='Preview speed multiplier; does not change the planned trajectory'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=create_nodes),
    ])

"""Synchronized two-arm welding: separate stations or one shared fixture."""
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
               LaunchConfiguration('scenario').perform(context), directory.name)
    cell = Path(directory.name)
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda context: directory.cleanup() or [])])),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue((cell / 'cell.urdf').read_text(), value_type=str)}]),
        Node(package='roscon_welding_demo', executable='dual_welding_demo', output='screen',
             parameters=[{'cell_directory': directory.name, 'play': True}]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(package / 'config/dual.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value='simple', choices=['simple', 'complex']),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=create_nodes),
    ])

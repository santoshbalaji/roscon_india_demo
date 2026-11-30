"""Start the separate Cartesian waypoint planning service."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('roscon_planner'))
    description = Path(get_package_share_directory('roscon_description'))
    return LaunchDescription([
        DeclareLaunchArgument('urdf_file', default_value=str(description / 'urdf/irb1300.urdf')),
        DeclareLaunchArgument('environment_file', default_value=str(share / 'config/environment.yaml')),
        DeclareLaunchArgument('parameters', default_value=str(share / 'config/cartesian.yaml')),
        Node(package='roscon_planner', executable='cartesian_planner_node', output='screen',
             parameters=[LaunchConfiguration('parameters'),
                         {'urdf_file': LaunchConfiguration('urdf_file'),
                          'environment_file': LaunchConfiguration('environment_file')}]),
    ])

"""Launch the weld-cycle showcase or the interactive TCP planner."""
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def create_nodes(context):
    cell = Path(get_package_share_directory('roscon_welding_demo'))
    planner = Path(get_package_share_directory('roscon_planner'))
    description = Path(get_package_share_directory('roscon_description'))
    urdf = description / 'urdf/irb1300_welding.urdf'
    presets = yaml.safe_load((cell / 'config/targets.yaml').read_text())
    target = LaunchConfiguration('target').perform(context)
    if target not in presets['targets']:
        raise ValueError('Unknown target. Choose: ' + ', '.join(presets['targets']))
    mode = LaunchConfiguration('mode').perform(context)
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(urdf.read_text(), value_type=str)}]),
        Node(package='roscon_welding_demo', executable='validate_cell', output='screen',
             parameters=[{'play': True}], condition=IfCondition(str(mode == 'showcase'))),
        Node(package='roscon_planner', executable='planning_node', output='screen',
             condition=IfCondition(str(mode == 'planner')),
             parameters=[str(planner / 'config/point_to_point.yaml'), {
                 'urdf_file': str(urdf),
                 'environment_file': str(cell / 'config/environment.yaml'),
                 'initial_joints': presets['home'],
                 'tip_link': 'tcp',
                 'demo_joints': presets['targets'][target],
                 'collision_backend': LaunchConfiguration('backend').perform(context),
             }]),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', str((cell if mode == 'showcase' else planner) / 'config/demo.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='showcase', choices=['showcase', 'planner']),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('backend', default_value='fcl', choices=['fcl', 'spheres', 'sdf']),
        DeclareLaunchArgument('target', default_value='seam_start',
                              description='Preset loaded by the panel Load demo target button'),
        OpaqueFunction(function=create_nodes),
    ])

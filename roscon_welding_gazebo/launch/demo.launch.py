"""Load the shared ABB description twice and start a synchronized welding demo."""
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro
import yaml


def start_cell(context):
    share = Path(get_package_share_directory('roscon_welding_gazebo'))
    description = Path(get_package_share_directory('roscon_description'))
    gazebo = Path(get_package_share_directory('ros_gz_sim'))
    temporary = tempfile.TemporaryDirectory(prefix='abb_welding_')
    directory = Path(temporary.name)
    path = share / 'config/weld_path.yaml'
    home = yaml.safe_load(path.read_text())['waypoints'][0]['joints']
    world = ET.fromstring(xacro.process_file(str(share / 'worlds/welding.sdf.xacro')).toxml())
    bridges = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
               '/world/welding/set_pose@ros_gz_interfaces/srv/SetEntityPose']
    nodes = []
    for arm, pose in [('left_arm', '-1 -0.45 0 0 0 0'), ('right_arm', '1 0.45 0 0 0 3.141592653589793')]:
        urdf = xacro.process_file(str(description / 'urdf/irb1300_welding.urdf.xacro'),
                                 mappings={'arm': arm, 'home': ' '.join(map(str, home))}).toxml()
        # Absolute file URIs let Gazebo resolve installed meshes without extra search paths.
        urdf = urdf.replace('package://roscon_description/', description.as_uri() + '/')
        urdf_path = directory / f'{arm}.urdf'
        urdf_path.write_text(urdf)
        result = subprocess.run(['gz', 'sdf', '-p', str(urdf_path)],
                                check=True, capture_output=True, text=True)
        sdf_path = directory / f'{arm}.sdf'
        sdf_path.write_text(result.stdout)
        include = ET.SubElement(world.find('world'), 'include')
        ET.SubElement(include, 'uri').text = sdf_path.as_uri()
        ET.SubElement(include, 'name').text = arm
        ET.SubElement(include, 'pose').text = pose
        for i in range(1, 7):
            bridges.append(f'/{arm}/joint_{i}/command@std_msgs/msg/Float64]gz.msgs.Double')
        bridges.append(f'/{arm}/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model')
        x, y, z, roll, pitch, yaw = pose.split()
        nodes.append(Node(package='tf2_ros', executable='static_transform_publisher',
                          arguments=['--x', x, '--y', y, '--z', z, '--yaw', yaw,
                                     '--frame-id', 'world', '--child-frame-id', arm + '/world']))
        nodes.append(Node(package='robot_state_publisher', executable='robot_state_publisher',
                          namespace=arm, parameters=[{'robot_description': urdf, 'use_sim_time': True,
                                                     'frame_prefix': arm + '/'}]))
    world_path = directory / 'welding.sdf'
    ET.ElementTree(world).write(world_path, encoding='unicode')
    headless = LaunchConfiguration('headless').perform(context) == 'true'
    # Start the bridge after Gazebo has loaded the robot controllers. This avoids
    # early transport discovery losing connections to some command topics.
    ready = ExecuteProcess(cmd=['gz', 'topic', '-e', '-t', '/right_arm/joint_states', '-n', '1'],
                           output='log')
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
                  arguments=bridges, output='screen')
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(
            function=lambda context: temporary.cleanup())])),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gazebo / 'launch/gz_sim.launch.py')),
                                 launch_arguments={'gz_args': f'-r {"-s" if headless else ""} {world_path}',
                                                   'on_exit_shutdown': 'true'}.items()),
        RegisterEventHandler(OnProcessExit(target_action=ready, on_exit=[bridge])),
        ready,
        *nodes,
        Node(package='roscon_welding_gazebo', executable='welding_demo.py',
             parameters=[{'use_sim_time': True, 'path_file': str(path)}], output='screen',
             condition=IfCondition(LaunchConfiguration('demo'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('demo', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=start_cell),
    ])

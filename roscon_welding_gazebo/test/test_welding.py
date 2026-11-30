"""Check the actual robot FK, interpolated weld accuracy, and Gazebo model conversion."""
import importlib.util
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import xacro
import yaml

PACKAGE = Path(__file__).resolve().parents[1]
DESCRIPTION = PACKAGE.parent / 'roscon_description'
spec = importlib.util.spec_from_file_location('teach_path', PACKAGE / 'scripts/teach_path.py')
teach_path = importlib.util.module_from_spec(spec)
spec.loader.exec_module(teach_path)


@pytest.fixture
def robot_and_steps():
    urdf = xacro.process_file(str(DESCRIPTION / 'urdf/irb1300_welding.urdf.xacro')).toxml()
    return teach_path.Robot(urdf), yaml.safe_load((PACKAGE / 'config/weld_path.yaml').read_text())['waypoints']


def test_waypoints_match_tcp_and_limits(robot_and_steps):
    robot, steps = robot_and_steps
    for step in steps:
        joints = np.array(step['joints'])
        assert np.all(joints >= robot.lower) and np.all(joints <= robot.upper)
        actual = robot.fk(joints)
        assert np.linalg.norm(actual[:3, 3] - step['tcp']) < 1e-6
        assert np.linalg.norm(actual[:3, 2] - [0, 0, -1]) < 1e-6


def test_interpolated_seam_error_under_one_millimetre(robot_and_steps):
    robot, steps = robot_and_steps
    for first, second in zip(steps, steps[1:]):
        if first['weld'] and second['weld']:
            for fraction in np.linspace(0, 1, 11):
                joints = np.array(first['joints']) + fraction*(np.array(second['joints'])-first['joints'])
                target = np.array(first['tcp']) + fraction*(np.array(second['tcp'])-first['tcp'])
                assert np.linalg.norm(robot.fk(joints)[:3, 3] - target) < 0.001


def test_weld_speed_and_clearance(robot_and_steps):
    _, steps = robot_and_steps
    for first, second in zip(steps, steps[1:]):
        speed = np.abs(np.array(second['joints'])-first['joints']) / second['seconds']
        assert max(speed) < 0.5  # Gazebo controller limit
        if second['weld']:
            assert second['tcp'][0] == pytest.approx(0.88)
            assert second['tcp'][2] == pytest.approx(0.755)  # 5 mm standoff
    assert not steps[0]['weld'] and not steps[-1]['weld']
    assert steps[0]['joints'] == steps[-1]['joints']


def test_meshes_and_sdf(tmp_path):
    for filename in ['irb1300.urdf.xacro', 'irb1300_welding.urdf.xacro']:
        urdf = xacro.process_file(str(DESCRIPTION / 'urdf' / filename)).toxml()
        root = ET.fromstring(urdf)
        assert len(root.findall("joint[@type='revolute']")) == 6
        for mesh in root.findall('.//mesh'):
            relative = mesh.get('filename').removeprefix('package://roscon_description/')
            assert (DESCRIPTION / relative).is_file()
        path = tmp_path / 'robot.urdf'
        path.write_text(urdf.replace('package://roscon_description/', DESCRIPTION.as_uri()+'/'))
        converted = subprocess.run(['gz', 'sdf', '-p', str(path)], check=True, capture_output=True, text=True)
        sdf = tmp_path / 'robot.sdf'
        sdf.write_text(converted.stdout)
        checked = subprocess.run(['gz', 'sdf', '-k', str(sdf)], capture_output=True, text=True)
        assert checked.returncode == 0, checked.stdout + checked.stderr
    world = tmp_path / 'world.sdf'
    world.write_text(xacro.process_file(str(PACKAGE / 'worlds/welding.sdf.xacro')).toxml())
    subprocess.run(['gz', 'sdf', '-k', str(world)], check=True)

"""Validate real and simulated models without starting drivers or Gazebo."""
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import xacro
from ament_index_python.packages import get_package_share_directory

CONTROL = Path(get_package_share_directory('dexman_control'))
HARDWARE = Path(get_package_share_directory('diana_hardware'))
HAND = Path(get_package_share_directory('dexh13_hardware'))


def model(backend, left='dh13', right='dh13', z_offset='0.77'):
    return ET.fromstring(xacro.process_file(
        str(HARDWARE / 'urdf/dexman.ros2_control.urdf.xacro'),
        mappings={
            'hardware_backend': backend, 'left_hand': left, 'right_hand': right,
            'simulation_z_offset': z_offset,
            'initial_positions_file': str(CONTROL / 'config/initial_positions.yaml'),
            'controllers_file': str(CONTROL / 'config/controllers.yaml'),
        }).toxml())


@pytest.mark.parametrize('backend', ['real', 'gazebo'])
def test_complete_model_matches_commanded_and_measured_joints(backend):
    robot = model(backend)
    systems = robot.findall('ros2_control')
    assert len(systems) == 4
    actual_joints = {joint.attrib['name'] for joint in robot.findall('joint')}
    for system in systems:
        joints = system.findall('joint')
        assert all(joint.attrib['name'] in actual_joints for joint in joints)
        arm = system.find("hardware/param[@name='kind']").text == 'arm'
        assert len(joints) == (7 if arm else 16)
        assert sum(len(j.findall('command_interface')) for j in joints) == (14 if arm else 13)
        assert sum(len(j.findall('state_interface')) for j in joints) == (21 if arm else 16)
        if not arm:
            for joint in joints:
                passive = any(finger in joint.attrib['name'] for finger in (
                    'index_joint4', 'middle_joint4', 'ring_joint4'))
                assert bool(joint.findall('command_interface')) != passive
    mimics = robot.findall('joint/mimic')
    assert len(mimics) == (6 if backend == 'gazebo' else 0)
    assert bool(robot.findall('gazebo/plugin')) == (backend == 'gazebo')
    anchor = robot.find("joint[@name='world_to_base']")
    assert anchor.find('parent').attrib['link'] == 'world'
    assert [float(v) for v in anchor.find('origin').get('xyz').split()] == [
        0.0, 0.0, 0.77 if backend == 'gazebo' else 0.0]


def test_optional_hands_and_backend_validation():
    assert len(model('real', 'none', 'none').findall('ros2_control')) == 2
    assert len(model('gazebo', 'dh13', 'none').findall('ros2_control')) == 3
    with pytest.raises(xacro.XacroException):
        model('unsupported')
    with pytest.raises(xacro.XacroException):
        model('real', 'qrby')


@pytest.mark.parametrize('package,path,count', [
    (HARDWARE, 'diana.urdf.xacro', 7), (HAND, 'dexh13.urdf.xacro', 16)])
def test_standalone_description_wrappers(package, path, count):
    robot = ET.fromstring(xacro.process_file(str(package / 'urdf' / path)).toxml())
    systems = robot.findall('ros2_control')
    assert len(systems) == 1
    assert len(systems[0].findall('joint')) == count


def test_simulation_height_override_does_not_change_real_mounting():
    for backend, expected in [('gazebo', 1.2), ('real', 0.0)]:
        robot = model(backend, z_offset='1.2')
        origin = robot.find("joint[@name='world_to_base']/origin")
        assert float(origin.get('xyz').split()[2]) == expected

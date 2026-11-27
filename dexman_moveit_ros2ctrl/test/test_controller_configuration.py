"""Check MoveIt action mappings against actual exported hardware interfaces."""
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import xacro
import yaml
from ament_index_python.packages import get_package_share_directory as share
from moveit_configs_utils import MoveItConfigsBuilder

PACKAGE = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('backend', ['real', 'gazebo'])
def test_trajectory_controllers_match_hardware(backend):
    config = yaml.safe_load((PACKAGE / 'config/ros2_controllers.yaml').read_text())
    canonical = yaml.safe_load((Path(share('dexman_control')) / 'config/controllers.yaml').read_text())
    assert config == canonical
    moveit = MoveItConfigsBuilder('dexman', package_name='dexman_moveit_ros2ctrl').to_moveit_configs()
    mapping = moveit.trajectory_execution['moveit_simple_controller_manager']
    assert len(mapping['controller_names']) == 4
    robot = ET.fromstring(xacro.process_file(
        str(Path(share('diana_hardware')) / 'urdf/dexman.ros2_control.urdf.xacro'),
        mappings={'hardware_backend': backend}).toxml())
    hardware = {joint.get('name'): joint for joint in robot.findall('ros2_control/joint')}
    commanded = set()
    for name in mapping['controller_names']:
        params = config[name]['ros__parameters']
        assert mapping[name]['joints'] == params['joints']
        assert mapping[name]['action_ns'] == 'follow_joint_trajectory'
        assert params['command_interfaces'] == ['position']
        assert params['state_interfaces']
        for joint_name in params['joints']:
            commanded.add(joint_name)
            joint = hardware[joint_name]
            for interface in params['command_interfaces']:
                assert joint.find(f"command_interface[@name='{interface}']") is not None
            for interface in params['state_interfaces']:
                assert joint.find(f"state_interface[@name='{interface}']") is not None
    assert commanded == {name for name, joint in hardware.items()
                         if joint.findall('command_interface')}
    srdf = ET.fromstring(moveit.robot_description_semantic['robot_description_semantic'])
    assert {joint.get('name') for joint in srdf.findall('passive_joint')} == set(hardware) - commanded
    assert not srdf.findall('virtual_joint')  # The URDF already supplies the world anchor.


def test_semantic_groups_and_perception_are_valid():
    srdf = ET.parse(PACKAGE / 'config/dexman.srdf').getroot()
    for end_effector in srdf.findall('end_effector'):
        assert end_effector.get('group') != end_effector.get('parent_group')
    kinematics = yaml.safe_load((PACKAGE / 'config/kinematics.yaml').read_text())
    assert 'BothArm' not in kinematics  # TRAC-IK requires a single chain.
    assert yaml.safe_load((PACKAGE / 'config/sensors_3d.yaml').read_text())['sensors'] == []


def test_commanded_joints_have_time_parameterization_limits():
    mapping = yaml.safe_load((PACKAGE / 'config/moveit_controllers.yaml').read_text())
    limits = yaml.safe_load((PACKAGE / 'config/joint_limits.yaml').read_text())['joint_limits']
    controllers = mapping['moveit_simple_controller_manager']
    for name in controllers['controller_names']:
        for joint in controllers[name]['joints']:
            assert limits[joint]['has_velocity_limits']
            assert limits[joint]['max_velocity'] > 0
            assert limits[joint]['has_acceleration_limits']
            assert limits[joint]['max_acceleration'] > 0


def test_hand_planning_groups_only_contain_commanded_joints():
    srdf = ET.parse(PACKAGE / 'config/dexman.srdf').getroot()
    mapping = yaml.safe_load((PACKAGE / 'config/moveit_controllers.yaml').read_text())
    for side in ('left', 'right'):
        group = srdf.find(f"group[@name='{side.capitalize()}Hand']")
        assert all(child.tag == 'joint' for child in group)
        joints = [child.get('name') for child in group]
        assert joints == mapping['moveit_simple_controller_manager'][f'{side}_hand_controller']['joints']
        for state in srdf.findall(f"group_state[@group='{side.capitalize()}Hand']"):
            assert {joint.get('name') for joint in state} == set(joints)

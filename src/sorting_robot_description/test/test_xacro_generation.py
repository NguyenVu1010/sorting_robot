"""Test that xacro generates a valid robot_description with ros2_control."""

import os
import subprocess
import xml.etree.ElementTree as ET

import pytest
from ament_index_python.packages import get_package_share_directory


@pytest.fixture
def urdf_xml():
    """Generate URDF XML from xacro."""
    pkg_share = get_package_share_directory('sorting_robot_description')
    xacro_file = os.path.join(pkg_share, 'urdf', 'sorting_robot.urdf.xacro')

    result = subprocess.run(
        ['xacro', xacro_file],
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert result.returncode == 0, (
        f'xacro processing failed with stderr:\n{result.stderr}'
    )
    return result.stdout


@pytest.fixture
def urdf_root(urdf_xml):
    """Parse URDF XML and return root element."""
    return ET.fromstring(urdf_xml)


def test_xacro_generates_valid_robot_description(urdf_root):
    """Verify that xacro produces a valid robot description."""
    assert urdf_root.tag == 'robot'
    assert urdf_root.attrib.get('name') == 'sorting_robot'

    # Check that the robot has links and joints
    links = urdf_root.findall('link')
    joints = urdf_root.findall('joint')
    assert len(links) > 0, 'Robot description has no links'
    assert len(joints) > 0, 'Robot description has no joints'


def test_ros2_control_hardware_interface_present(urdf_root):
    """Verify that ros2_control hardware interface is present."""
    ros2_control = urdf_root.findall('ros2_control')
    assert len(ros2_control) > 0, (
        'No <ros2_control> element found in generated URDF'
    )

    ros2_ctrl = ros2_control[0]
    assert ros2_ctrl.attrib.get('name') == 'sorting_robot_system', (
        f'ros2_control name is "{ros2_ctrl.attrib.get("name")}", '
        f'expected "sorting_robot_system"'
    )
    assert ros2_ctrl.attrib.get('type') == 'system', (
        f'ros2_control type is "{ros2_ctrl.attrib.get("type")}", '
        f'expected "system"'
    )

    hardware = ros2_ctrl.find('hardware')
    assert hardware is not None, 'No <hardware> element in ros2_control'

    plugin = hardware.find('plugin')
    assert plugin is not None, 'No <plugin> element in hardware'
    assert plugin.text == 'mock_components/GenericSystem', (
        f'Hardware plugin is "{plugin.text}", '
        f'expected "mock_components/GenericSystem"'
    )


def test_all_joints_have_command_interfaces(urdf_root):
    """Verify all joints have correct command interfaces."""
    ros2_control = urdf_root.findall('ros2_control')
    assert len(ros2_control) > 0

    ros2_ctrl = ros2_control[0]
    joints = ros2_ctrl.findall('joint')

    expected_arm_joints = [
        'joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5',
    ]

    joint_map = {j.attrib['name']: j for j in joints}

    # Check arm joints have position and velocity command interfaces
    for joint_name in expected_arm_joints:
        assert joint_name in joint_map, (
            f'Joint "{joint_name}" not found in ros2_control. '
            f'Found: {sorted(joint_map.keys())}'
        )
        joint_elem = joint_map[joint_name]

        command_interfaces = joint_elem.findall('command_interface')
        command_names = {ci.attrib['name'] for ci in command_interfaces}
        assert 'position' in command_names, (
            f'Joint "{joint_name}" missing position command interface'
        )
        assert 'velocity' in command_names, (
            f'Joint "{joint_name}" missing velocity command interface'
        )

    # Check gripper joints have position command interface
    for gripper_name in ['joint_gripper1', 'joint_gripper2']:
        assert gripper_name in joint_map, (
            f'{gripper_name} not found in ros2_control'
        )
        gripper_elem = joint_map[gripper_name]
        gripper_cmd = gripper_elem.findall('command_interface')
        gripper_cmd_names = {ci.attrib['name'] for ci in gripper_cmd}
        assert 'position' in gripper_cmd_names, (
            f'{gripper_name} missing position command interface'
        )


def test_all_joints_have_state_interfaces(urdf_root):
    """Verify all joints have position and velocity state interfaces."""
    ros2_control = urdf_root.findall('ros2_control')
    assert len(ros2_control) > 0

    ros2_ctrl = ros2_control[0]
    joints = ros2_ctrl.findall('joint')

    all_joint_names = [
        'joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5',
        'joint_gripper1', 'joint_gripper2',
    ]

    joint_map = {j.attrib['name']: j for j in joints}

    for joint_name in all_joint_names:
        assert joint_name in joint_map, (
            f'Joint "{joint_name}" not found in ros2_control'
        )
        joint_elem = joint_map[joint_name]

        state_interfaces = joint_elem.findall('state_interface')
        state_names = {si.attrib['name'] for si in state_interfaces}
        assert 'position' in state_names, (
            f'Joint "{joint_name}" missing position state interface'
        )
        assert 'velocity' in state_names, (
            f'Joint "{joint_name}" missing velocity state interface'
        )


def test_joint_initial_values(urdf_root):
    """Verify that joints have proper initial values."""
    ros2_control = urdf_root.findall('ros2_control')
    assert len(ros2_control) > 0

    ros2_ctrl = ros2_control[0]
    joints = ros2_ctrl.findall('joint')
    joint_map = {j.attrib['name']: j for j in joints}

    # Arm joints should start at 0.0
    for i in range(1, 6):
        joint_name = f'joint_{i}'
        joint_elem = joint_map[joint_name]
        pos_state = None
        for si in joint_elem.findall('state_interface'):
            if si.attrib['name'] == 'position':
                pos_state = si
                break
        assert pos_state is not None
        param = pos_state.find('param')
        assert param is not None, (
            f'Joint "{joint_name}" position state has no initial_value param'
        )
        assert param.text == '0.0', (
            f'Joint "{joint_name}" initial value is "{param.text}", expected "0.0"'
        )

    # Gripper joints initial values
    expected_gripper_initials = {
        'joint_gripper1': '-0.02',
        'joint_gripper2': '0.02',
    }
    for gripper_name, expected_val in expected_gripper_initials.items():
        gripper_elem = joint_map[gripper_name]
        pos_state = None
        for si in gripper_elem.findall('state_interface'):
            if si.attrib['name'] == 'position':
                pos_state = si
                break
        assert pos_state is not None
        param = pos_state.find('param')
        assert param is not None
        assert param.text == expected_val, (
            f'{gripper_name} initial value is "{param.text}", '
            f'expected "{expected_val}"'
        )

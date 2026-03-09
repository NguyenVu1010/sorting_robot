"""Test that the URDF can be generated from xacro and is valid."""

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
    assert len(result.stdout) > 0, 'xacro produced empty output'
    return result.stdout


def test_xacro_processing_succeeds(urdf_xml):
    """Verify that xacro processing completes without errors."""
    assert urdf_xml is not None
    assert len(urdf_xml) > 0


def test_urdf_is_valid_xml(urdf_xml):
    """Verify that the generated URDF is valid XML."""
    try:
        root = ET.fromstring(urdf_xml)
    except ET.ParseError as e:
        pytest.fail(f'Generated URDF is not valid XML: {e}')
    assert root.tag == 'robot', f'Root element is "{root.tag}", expected "robot"'
    assert root.attrib.get('name') == 'sorting_robot', (
        f'Robot name is "{root.attrib.get("name")}", expected "sorting_robot"'
    )


def test_urdf_contains_expected_joints(urdf_xml):
    """Verify that the URDF contains all expected joint names."""
    root = ET.fromstring(urdf_xml)
    joint_names = {joint.attrib['name'] for joint in root.findall('joint')}

    expected_joints = [
        'joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5',
        'joint_gripper1', 'joint_gripper2',
        'world_to_base_link_joint', 'laser_joint',
    ]

    for joint_name in expected_joints:
        assert joint_name in joint_names, (
            f'Expected joint "{joint_name}" not found in URDF. '
            f'Found joints: {sorted(joint_names)}'
        )


def test_urdf_contains_expected_links(urdf_xml):
    """Verify that the URDF contains all expected link names."""
    root = ET.fromstring(urdf_xml)
    link_names = {link.attrib['name'] for link in root.findall('link')}

    expected_links = [
        'world', 'base_link',
        'link_1', 'link_2', 'link_3', 'link_4', 'link_5',
        'gripper1', 'gripper2',
        'laser_link',
    ]

    for link_name in expected_links:
        assert link_name in link_names, (
            f'Expected link "{link_name}" not found in URDF. '
            f'Found links: {sorted(link_names)}'
        )


def test_joint_types(urdf_xml):
    """Verify that joints have the correct types."""
    root = ET.fromstring(urdf_xml)
    joint_map = {
        j.attrib['name']: j for j in root.findall('joint')
    }

    # joint_1 is prismatic
    assert joint_map['joint_1'].attrib['type'] == 'prismatic', (
        f'Joint "joint_1" should be prismatic, '
        f'got "{joint_map["joint_1"].attrib["type"]}"'
    )

    # joint_2..5 are revolute
    for i in range(2, 6):
        name = f'joint_{i}'
        assert joint_map[name].attrib['type'] == 'revolute', (
            f'Joint "{name}" should be revolute, '
            f'got "{joint_map[name].attrib["type"]}"'
        )

    # gripper joints are prismatic
    for name in ['joint_gripper1', 'joint_gripper2']:
        assert joint_map[name].attrib['type'] == 'prismatic', (
            f'Joint "{name}" should be prismatic, '
            f'got "{joint_map[name].attrib["type"]}"'
        )


def test_joints_have_limits(urdf_xml):
    """Verify that non-fixed, non-continuous joints have limits."""
    root = ET.fromstring(urdf_xml)

    limited_joints = [
        'joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5',
        'joint_gripper1', 'joint_gripper2',
    ]

    for joint_elem in root.findall('joint'):
        name = joint_elem.attrib['name']
        if name in limited_joints:
            limit = joint_elem.find('limit')
            assert limit is not None, (
                f'Joint "{name}" is missing <limit> element'
            )
            for attr in ['lower', 'upper', 'effort', 'velocity']:
                assert attr in limit.attrib, (
                    f'Joint "{name}" limit missing "{attr}" attribute'
                )


def test_links_have_visual_and_collision(urdf_xml):
    """Verify that physical links have both visual and collision geometry."""
    root = ET.fromstring(urdf_xml)

    physical_links = [
        'base_link',
        'link_1', 'link_2', 'link_3', 'link_4', 'link_5',
        'gripper1', 'gripper2',
    ]

    for link_elem in root.findall('link'):
        name = link_elem.attrib['name']
        if name in physical_links:
            visual = link_elem.find('visual')
            assert visual is not None, (
                f'Link "{name}" is missing <visual> element'
            )
            collision = link_elem.find('collision')
            assert collision is not None, (
                f'Link "{name}" is missing <collision> element'
            )
            inertial = link_elem.find('inertial')
            assert inertial is not None, (
                f'Link "{name}" is missing <inertial> element'
            )

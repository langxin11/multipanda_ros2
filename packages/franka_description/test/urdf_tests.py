#  Copyright (c) 2021 Franka Emika GmbH
#
#  Licensed under the Apache License, Version 2.0 (the "License");
#  you may not use this file except in compliance with the License.
#  You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
#  Unless required by applicable law or agreed to in writing, software
#  distributed under the License is distributed on an "AS IS" BASIS,
#  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
#  See the License for the specific language governing permissions and
#  limitations under the License.

import xml.etree.ElementTree as ET
from os import path

import pytest
import xacro
from ament_index_python.packages import get_package_share_directory

panda_xacro_file_name = path.join(get_package_share_directory('franka_description'), 'robots',
                                  'real', 'panda_arm.urdf.xacro')


def test_load():
    urdf = xacro.process_file(panda_xacro_file_name).toxml()
    assert urdf.find('panda_finger_joint') == -1


def test_load_with_gripper():
    urdf = xacro.process_file(panda_xacro_file_name,
                              mappings={'hand': 'true'}).toxml()
    assert urdf.find('panda_finger_joint') != -1


def test_load_with_fake_hardware():
    urdf = xacro.process_file(panda_xacro_file_name,
                              mappings={'use_fake_hardware': 'true'}).toxml()
    assert urdf.find('mock_components/GenericSystem') != -1


def test_load_with_robot_ip():
    urdf = xacro.process_file(panda_xacro_file_name,
                              mappings={'robot_ip': 'franka_ip_address'}).toxml()
    assert urdf.find('franka_ip_address') != -1


def test_load_with_arm_id():
    urdf = xacro.process_file(panda_xacro_file_name,
                              mappings={'arm_id': 'totally_different_arm'}).toxml()
    assert urdf.find('totally_different_arm_joint1') != -1


def test_check_interfaces():
    urdf = xacro.process_file(panda_xacro_file_name).toxml()
    assert urdf.find('state_interface') != -1
    assert urdf.find('command_interface') != -1
    assert urdf.find('position') != -1
    assert urdf.find('velocity') != -1
    assert urdf.find('effort') != -1


def test_load_with_adaptive_tactile_gripper():
    urdf = xacro.process_file(
        panda_xacro_file_name,
        mappings={
            'gripper_type': 'adaptive_tactile',
            'left_sensor': 'pts_2_0',
            'right_sensor': 'pts_2_0',
            'with_camera': 'true',
            'use_nominal_extrinsics': 'false',
        },
    ).toxml()
    assert urdf.find('panda_gripper_tcp') != -1
    assert urdf.find('panda_gripper_left_finger_slide') != -1
    assert urdf.find('panda_gripper_d435i_link') != -1
    assert urdf.find('panda_gripper_left_sensor_link') != -1
    assert urdf.find('panda_finger_joint') == -1
    assert urdf.find('panda_gripper_d435i_color_optical_frame') == -1


@pytest.mark.parametrize('override, padding', [(None, 0.005), ('0.0', 0.0), ('0.003', 0.003)])
def test_adaptive_gripper_padding(override, padding):
    mappings = {'gripper_type': 'adaptive_tactile'}
    if override is not None:
        mappings['gripper_safety_distance'] = override
    robot = ET.fromstring(xacro.process_file(panda_xacro_file_name, mappings=mappings).toxml())
    bridge = robot.find(".//collision[@name='panda_gripper_rail_bridge_collision']/geometry/box")
    assert [float(x) for x in bridge.get('size').split()] == pytest.approx(
        [size + 2 * padding for size in (0.158, 0.076, 0.028)]
    )
    for side in ('left', 'right'):
        sensor = robot.find(f"link[@name='panda_gripper_{side}_sensor_link']")
        housing = sensor.find(f"collision[@name='panda_gripper_{side}_sensor_housing_collision']")
        center = float(housing.find('origin').get('xyz').split()[2])
        depth = float(housing.find('geometry/box').get('size').split()[2])
        # Local +Z faces the object. Only the back of the housing expands along this axis.
        assert center + depth / 2 == pytest.approx(0.0028)
        assert center - depth / 2 == pytest.approx(-0.0058 - padding)
        spheres = sensor.findall('collision/geometry/sphere')
        assert [float(s.get('radius')) for s in spheres] == pytest.approx([0.0028] * 9)


def test_load_with_adaptive_tactile_nominal_extrinsics():
    urdf = xacro.process_file(
        panda_xacro_file_name,
        mappings={
            'gripper_type': 'adaptive_tactile',
            'with_camera': 'true',
            'use_nominal_extrinsics': 'true',
        },
    ).toxml()
    assert urdf.find('panda_gripper_d435i_color_optical_frame') != -1


def test_adaptive_gripper_overrides_hand_flag():
    urdf = xacro.process_file(
        panda_xacro_file_name,
        mappings={
            'hand': 'true',
            'gripper_type': 'adaptive_tactile',
        },
    ).toxml()
    assert urdf.find('panda_gripper_tcp') != -1
    assert urdf.find('panda_finger_joint') == -1


if __name__ == '__main__':
    pass

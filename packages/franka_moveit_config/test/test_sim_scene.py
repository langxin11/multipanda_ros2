# SPDX-License-Identifier: Apache-2.0
"""Check collision geometry shared by the installed MuJoCo and MoveIt models."""
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import pytest
import xacro


DESCRIPTION = Path(get_package_share_directory('franka_description'))
SRDF = Path(get_package_share_directory('franka_moveit_config')) / 'srdf'


def expand(path, args):
    return ET.fromstring(xacro.process_file(str(path), mappings=args).toxml())


def test_synchronized_geoms_share_body_frames():
    models = DESCRIPTION / 'mujoco/franka'
    scene = ET.parse(models / 'dual_scene.xml')
    assert scene.find("include[@file='objects.xml']") is not None
    objects = ET.parse(models / 'objects.xml')
    for name, kind in [('obj_box_01', 'box'), ('sphere_01', 'sphere')]:
        body = objects.find(f"worldbody/body[@name='{name}']")
        geom, = body.findall('geom')
        assert geom.get('name') == name and geom.get('type') == kind
        assert geom.get('pos', '0 0 0') == '0 0 0'
        assert not {'quat', 'axisangle', 'euler', 'xyaxes', 'zaxis'} & geom.attrib.keys()


@pytest.mark.parametrize('dual', [False, True])
def test_sim_floor_and_hand(dual):
    prefix = 'dual_' if dual else ''
    arms = ['mj_left', 'mj_right'] if dual else ['panda']
    args = {'arm_id_1': arms[0], 'arm_id_2': arms[1], 'hand_1': 'true',
            'hand_2': 'true'} if dual else {'hand': 'true'}
    robot = expand(DESCRIPTION / 'robots/sim' / (prefix + 'panda_arm_sim.urdf.xacro'), args)
    semantic = SRDF / ('dual_panda.srdf.xacro' if dual else 'panda_arm.srdf.xacro')
    assert 'mujoco_floor' not in ET.tostring(expand(semantic, args), encoding='unicode')
    sim = expand(semantic, dict(args, sim_floor='true'))
    allowed = {item.get('link2') for item in sim.findall("disable_collisions[@link1='mujoco_floor']")}
    assert allowed == {f'{arm}_link{i}' for arm in arms for i in (0, 1)}

    models = DESCRIPTION / 'mujoco/franka'
    scene = ET.parse(models / (prefix + 'scene.xml'))
    plane = scene.find("worldbody/geom[@name='floor']")
    assert plane.get('type') == 'plane' and plane.get('pos', '0 0 0') == '0 0 0'
    floor = robot.find("link[@name='mujoco_floor']/collision")
    height = float(floor.find('geometry/box').get('size').split()[2])
    assert float(floor.find('origin').get('xyz').split()[2]) + height / 2 == 0.
    if dual:
        assert robot.find("link[@name='base_link']/collision") is None

    mjcf = ET.parse(models / scene.find('include').get('file'))
    for arm in arms:
        tcp = robot.find(f"joint[@name='{arm}_hand_tcp_joint']/origin")
        site_body = mjcf.find(f".//site[@name='{arm}_ee_site']/..")
        assert site_body.get('pos') == tcp.get('xyz')
        for link in ('hand', 'leftfinger', 'rightfinger'):
            assert robot.find(f"link[@name='{arm}_{link}']/collision") is not None

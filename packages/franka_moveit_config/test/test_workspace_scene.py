# Copyright 2026 multipanda_ros2 contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import importlib.util
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory

_SCRIPT_PATH = Path(__file__).resolve().parents[1] / 'scripts' / 'publish_workspace_scene.py'
_SPEC = importlib.util.spec_from_file_location('publish_workspace_scene', _SCRIPT_PATH)
_MOD = importlib.util.module_from_spec(_SPEC)
assert _SPEC and _SPEC.loader
_SPEC.loader.exec_module(_MOD)


def test_default_workspace_scene_yaml_is_valid_and_clears_base():
    cfg_path = (
        Path(get_package_share_directory('franka_moveit_config'))
        / 'config'
        / 'workspace_scene.yaml'
    )
    boxes = _MOD.load_scene_boxes(str(cfg_path))
    enabled = {b.object_id: b for b in boxes if b.enabled}
    # One tabletop with a clearance opening for the expanded link0/link1 geometry.
    bounds = {
        'front_worktable': (0.13, 0.95, -0.50, 0.50),
        'rear_worktable': (-0.25, -0.17, -0.50, 0.50),
        'left_worktable': (-0.17, 0.13, 0.10, 0.50),
        'right_worktable': (-0.17, 0.13, -0.50, -0.10),
    }
    assert enabled.keys() == bounds.keys()
    for name, box in enabled.items():
        assert box.frame_id == 'panda_link0'
        assert box.rpy == (0, 0, 0)
        x, y, z = box.position
        dx, dy, dz = box.size
        edges = (x - dx / 2, x + dx / 2, y - dy / 2, y + dy / 2)
        assert edges == pytest.approx(bounds[name])
        assert (z - dz / 2, z + dz / 2) == pytest.approx((-0.05, 0.0))


def test_tactile_rviz_has_one_scene_renderer():
    share = Path(get_package_share_directory('franka_moveit_config'))
    rviz = yaml.safe_load((share / 'rviz' / 'real_tactile_moveit.rviz').read_text())
    renderers = [
        display['Name'] for display in rviz['Visualization Manager']['Displays']
        if display['Enabled'] and display.get('Scene Geometry', {}).get('Show Scene Geometry')
    ]
    assert renderers == ['MotionPlanning']


def test_load_scene_boxes_rejects_invalid_size(tmp_path):
    bad = tmp_path / 'bad.yaml'
    bad.write_text(
        'objects:\n  - id: bad_box\n    size: [0.0, 1.0, 1.0]\n    position: [0, 0, 0]\n'
    )
    with pytest.raises(ValueError):
        _MOD.load_scene_boxes(str(bad))

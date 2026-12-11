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

from ament_index_python.packages import get_package_share_directory
import pytest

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
    by_id = {b.object_id: b for b in boxes}
    assert 'front_worktable' in by_id and by_id['front_worktable'].enabled
    assert 'base_floor' in by_id and by_id['base_floor'].enabled

    # Front table must stay outside link0/link1 expanded safety sphere (r=0.09m).
    table = by_id['front_worktable']
    x_min = table.position[0] - 0.5 * table.size[0]
    assert x_min >= 0.13

    # Base floor must stay below link1 safety sphere bottom (z=-0.09m).
    floor = by_id['base_floor']
    z_top = floor.position[2] + 0.5 * floor.size[2]
    assert z_top <= -0.095


def test_load_scene_boxes_rejects_invalid_size(tmp_path):
    bad = tmp_path / 'bad.yaml'
    bad.write_text(
        'objects:\n  - id: bad_box\n    size: [0.0, 1.0, 1.0]\n    position: [0, 0, 0]\n'
    )
    with pytest.raises(ValueError):
        _MOD.load_scene_boxes(str(bad))

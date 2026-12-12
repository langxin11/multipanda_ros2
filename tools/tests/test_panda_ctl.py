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
import math
from pathlib import Path

import pytest

_CTL_PATH = Path(__file__).resolve().parents[1] / 'ctl' / 'panda_ctl.py'
_SPEC = importlib.util.spec_from_file_location('panda_ctl', _CTL_PATH)
_CTL = importlib.util.module_from_spec(_SPEC)
assert _SPEC and _SPEC.loader
_SPEC.loader.exec_module(_CTL)


def test_pose_from_column_major_o_t_ee():
    # Rotation Rz(pi/2) + translation (0.3, -0.2, 0.5) stored column-major:
    # col0=[0, 1, 0, 0], col1=[-1, 0, 0, 0], col2=[0, 0, 1, 0], col3=[0.3, -0.2, 0.5, 1]
    mat = [
        0.0, 1.0, 0.0, 0.0,
        -1.0, 0.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.3, -0.2, 0.5, 1.0,
    ]
    pos, quat = _CTL.pose_from_o_t_ee(mat)
    assert pos == pytest.approx((0.3, -0.2, 0.5), abs=1e-9)
    expected_q = _CTL.rpy_to_quat_xyzw(0.0, 0.0, 0.5 * math.pi)
    assert _CTL.quat_angle_distance(quat, expected_q) < 1e-9


def test_slerp_shortest_arc_handles_opposite_hemisphere():
    q0 = _CTL.rpy_to_quat_xyzw(0.0, 0.0, 0.1)
    q1 = _CTL.rpy_to_quat_xyzw(0.0, 0.0, 0.3)
    q1_flipped = tuple(-v for v in q1)
    q_mid_a = _CTL.slerp_xyzw(q0, q1, 0.5)
    q_mid_b = _CTL.slerp_xyzw(q0, q1_flipped, 0.5)
    assert _CTL.quat_angle_distance(q_mid_a, q_mid_b) < 1e-9
    expected = _CTL.rpy_to_quat_xyzw(0.0, 0.0, 0.2)
    assert _CTL.quat_angle_distance(q_mid_a, expected) < 1e-9


def test_min_jerk_profile_endpoints_and_monotonicity():
    p0, v0 = _CTL.min_jerk_profile(0.0)
    pm, vm = _CTL.min_jerk_profile(0.5)
    p1, v1 = _CTL.min_jerk_profile(1.0)
    assert (p0, v0) == pytest.approx((0.0, 0.0), abs=1e-12)
    assert pm == pytest.approx(0.5, abs=1e-12)
    assert vm > 1.0
    assert (p1, v1) == pytest.approx((1.0, 0.0), abs=1e-12)


def test_build_cartesian_stiffness_matrix_and_bounds():
    mat = _CTL.build_cartesian_stiffness_matrix([400, 400, 150], [20])
    assert len(mat) == 36
    assert mat[0] == 400.0
    assert mat[7] == 400.0
    assert mat[14] == 150.0
    assert mat[21] == 20.0 and mat[28] == 20.0 and mat[35] == 20.0
    with pytest.raises(ValueError):
        _CTL.build_cartesian_stiffness_matrix([3500], [20])
    with pytest.raises(ValueError):
        _CTL.build_cartesian_stiffness_matrix([400], [350])

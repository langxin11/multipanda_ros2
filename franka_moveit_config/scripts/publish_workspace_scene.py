#!/usr/bin/env python3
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

"""Publish or clear static workspace collision boxes in the MoveIt planning scene."""

import argparse
from dataclasses import dataclass
import math
import os
from pathlib import Path
import sys
from typing import List, Tuple

import yaml


@dataclass(frozen=True)
class SceneBoxSpec:
    """Validated static box obstacle specification."""

    object_id: str
    frame_id: str
    enabled: bool
    size: Tuple[float, float, float]
    position: Tuple[float, float, float]
    rpy: Tuple[float, float, float]


def rpy_to_quaternion_xyzw(
    roll: float, pitch: float, yaw: float
) -> Tuple[float, float, float, float]:
    """Convert ZYX Euler angles (roll, pitch, yaw) in radians to (x, y, z, w)."""
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return (qx, qy, qz, qw)


def _as_vec3(values, field_name: str, obj_id: str) -> Tuple[float, float, float]:
    if not isinstance(values, (list, tuple)) or len(values) != 3:
        raise ValueError(f'{obj_id}.{field_name} must be a 3-element list')
    result = []
    for v in values:
        fv = float(v)
        if not math.isfinite(fv):
            raise ValueError(f'{obj_id}.{field_name} contains non-finite value')
        result.append(fv)
    return (result[0], result[1], result[2])


def load_scene_boxes(config_path: str) -> List[SceneBoxSpec]:
    """Load and validate static collision box specifications from YAML."""
    path = Path(config_path)
    if not path.is_file():
        raise FileNotFoundError(f'Workspace scene config not found: {config_path}')
    data = yaml.safe_load(path.read_text(encoding='utf-8')) or {}
    default_frame = str(data.get('frame_id', 'panda_link0')).strip() or 'panda_link0'
    raw_objects = data.get('objects', [])
    if not isinstance(raw_objects, list):
        raise ValueError("'objects' must be a list")

    specs: List[SceneBoxSpec] = []
    seen_ids = set()
    for entry in raw_objects:
        if not isinstance(entry, dict):
            raise ValueError('Each object entry must be a mapping')
        obj_id = str(entry.get('id', '')).strip()
        if not obj_id:
            raise ValueError('Each collision object must have a non-empty id')
        if obj_id in seen_ids:
            raise ValueError(f'Duplicate collision object id: {obj_id}')
        seen_ids.add(obj_id)

        frame_id = str(entry.get('frame_id', default_frame)).strip() or default_frame
        enabled = bool(entry.get('enabled', True))
        size = _as_vec3(entry.get('size'), 'size', obj_id)
        if any(s <= 0.0 for s in size):
            raise ValueError(f'{obj_id}.size entries must all be > 0')
        position = _as_vec3(entry.get('position'), 'position', obj_id)
        rpy = _as_vec3(entry.get('rpy', [0.0, 0.0, 0.0]), 'rpy', obj_id)
        specs.append(
            SceneBoxSpec(
                object_id=obj_id,
                frame_id=frame_id,
                enabled=enabled,
                size=size,
                position=position,
                rpy=rpy,
            )
        )
    return specs


def _default_config_path() -> str:
    from ament_index_python.packages import get_package_share_directory

    return os.path.join(
        get_package_share_directory('franka_moveit_config'),
        'config',
        'workspace_scene.yaml',
    )


def apply_workspace_scene(config_path: str, clear: bool, timeout_s: float) -> int:
    """Apply or remove configured collision objects via /apply_planning_scene."""
    import rclpy
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import CollisionObject, PlanningScene, PlanningSceneComponents
    from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
    from shape_msgs.msg import SolidPrimitive

    specs = load_scene_boxes(config_path)
    targets = specs if clear else [s for s in specs if s.enabled]

    rclpy.init()
    node = rclpy.create_node('publish_workspace_scene')
    try:
        if clear:
            get_cli = node.create_client(GetPlanningScene, '/get_planning_scene')
            if not get_cli.wait_for_service(timeout_sec=timeout_s):
                node.get_logger().error(
                    f'Timed out waiting for /get_planning_scene ({timeout_s:.1f}s)'
                )
                return 1
            get_req = GetPlanningScene.Request()
            get_req.components.components = PlanningSceneComponents.WORLD_OBJECT_NAMES
            get_fut = get_cli.call_async(get_req)
            rclpy.spin_until_future_complete(node, get_fut, timeout_sec=timeout_s)
            if not get_fut.done() or get_fut.result() is None:
                node.get_logger().error('Failed to call /get_planning_scene')
                return 1
            present_ids = {
                co.id for co in get_fut.result().scene.world.collision_objects
            }
            targets = [s for s in targets if s.object_id in present_ids]
            if not targets:
                node.get_logger().info('No matching workspace collision objects to remove.')
                return 0

        client = node.create_client(ApplyPlanningScene, '/apply_planning_scene')
        if not client.wait_for_service(timeout_sec=timeout_s):
            node.get_logger().error(
                f'Timed out waiting for /apply_planning_scene ({timeout_s:.1f}s)'
            )
            return 1

        scene = PlanningScene()
        scene.is_diff = True
        now = node.get_clock().now().to_msg()
        for spec in targets:
            co = CollisionObject()
            co.header.frame_id = spec.frame_id
            co.header.stamp = now
            co.id = spec.object_id
            if clear:
                co.operation = CollisionObject.REMOVE
            else:
                co.operation = CollisionObject.ADD
                primitive = SolidPrimitive()
                primitive.type = SolidPrimitive.BOX
                primitive.dimensions = list(spec.size)
                pose = Pose()
                pose.position.x, pose.position.y, pose.position.z = spec.position
                qx, qy, qz, qw = rpy_to_quaternion_xyzw(*spec.rpy)
                pose.orientation.x = qx
                pose.orientation.y = qy
                pose.orientation.z = qz
                pose.orientation.w = qw
                co.primitives.append(primitive)
                co.primitive_poses.append(pose)
            scene.world.collision_objects.append(co)

        if not scene.world.collision_objects:
            node.get_logger().info('No enabled workspace collision objects to apply.')
            return 0

        req = ApplyPlanningScene.Request()
        req.scene = scene
        future = client.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_s)
        if not future.done() or future.result() is None:
            node.get_logger().error('Failed to call /apply_planning_scene')
            return 1
        if not future.result().success:
            node.get_logger().error('/apply_planning_scene returned success=false')
            return 1

        action = 'Removed' if clear else 'Applied'
        ids = ', '.join(s.object_id for s in targets)
        node.get_logger().info(f'{action} workspace collision objects: {ids}')
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main(argv=None) -> int:
    """CLI entrypoint for publishing or clearing workspace collision objects."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--config',
        default='',
        help='Path to workspace_scene.yaml (defaults to installed franka_moveit_config file)',
    )
    parser.add_argument(
        '--clear',
        action='store_true',
        help='Remove all object IDs listed in the config from the MoveIt planning scene',
    )
    parser.add_argument(
        '--timeout',
        type=float,
        default=30.0,
        help='Service wait and call timeout in seconds (default: 30.0)',
    )
    args, _unknown = parser.parse_known_args(argv)
    config_path = args.config.strip() if args.config else _default_config_path()
    return apply_workspace_scene(config_path, clear=args.clear, timeout_s=args.timeout)


if __name__ == '__main__':
    sys.exit(main())

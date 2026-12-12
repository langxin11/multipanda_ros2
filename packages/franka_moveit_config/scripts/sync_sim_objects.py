#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Mirror the two moving, body-centred primitives of dual_scene.xml into MoveIt."""

import math
import signal
import time
import xml.etree.ElementTree as ET

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from mujoco_ros_msgs.msg import GeomType
from mujoco_ros_msgs.srv import GetBodyState, GetGeomProperties
from rcl_interfaces.srv import GetParameters
from rclpy.signals import SignalHandlerOptions
from shape_msgs.msg import SolidPrimitive


def primitive(geom):
    if geom.type.value == GeomType.BOX:
        kind = SolidPrimitive.BOX
        dims = [2 * size for size in (geom.size_0, geom.size_1, geom.size_2)]
    elif geom.type.value == GeomType.SPHERE:
        kind = SolidPrimitive.SPHERE
        dims = [geom.size_0]
    else:
        raise ValueError(f'Unsupported MuJoCo geom: {geom.name}')
    if not all(math.isfinite(size) and size > 0 for size in dims):
        raise ValueError(f'Invalid MuJoCo geom size: {geom.name}')
    return SolidPrimitive(type=kind, dimensions=dims)


def call(node, client, request):
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=1.0)
    if not future.done():
        client.remove_pending_request(future)
        raise TimeoutError(client.srv_name)
    response = future.result()
    if hasattr(response, 'success') and not response.success:
        raise RuntimeError(f'{client.srv_name} failed: {getattr(response, "status_message", "")}')
    return response


def sync(node, stopping):
    params = node.create_client(GetParameters, '/move_group/get_parameters')
    shapes = node.create_client(GetGeomProperties, '/get_geom_properties')
    bodies = node.create_client(GetBodyState, '/get_body_state')
    apply = node.create_client(ApplyPlanningScene, '/apply_planning_scene')
    deadline = time.monotonic() + 30
    for client in (params, shapes, bodies, apply):
        while not client.wait_for_service(timeout_sec=0.2):
            if stopping():
                return
            if time.monotonic() >= deadline:
                raise TimeoutError(client.srv_name)

    use_sim_time, description = call(node, params, GetParameters.Request(
        names=['use_sim_time', 'robot_description'])).values
    model = ET.fromstring(description.string_value)
    if (not use_sim_time.bool_value or model.find("link[@name='base_link']") is None or
            model.findtext('ros2_control/hardware/plugin') != 'franka_hardware/FrankaMjHardwareSystem'):
        raise RuntimeError('Expected the dual MuJoCo MoveIt session')

    # Each geom in objects.xml has the same name and local origin as its body.
    objects = {}
    for name in ('obj_box_01', 'sphere_01'):
        geom = call(node, shapes, GetGeomProperties.Request(geom_name=name)).properties
        obj = CollisionObject(id=f'mujoco/{name}', operation=CollisionObject.ADD,
                              primitives=[primitive(geom)], primitive_poses=[Pose()])
        obj.header.frame_id = 'base_link'  # dual base_link is the MJCF world origin
        objects[name] = obj

    sent = {}
    while not stopping():
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        for name, obj in objects.items():
            pose = call(node, bodies, GetBodyState.Request(name=name)).state.pose.pose
            p, q = pose.position, pose.orientation
            values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
            if not all(math.isfinite(v) for v in values):
                raise ValueError(f'Invalid pose: {name}')
            # Ignore settling noise. Compare with the last published pose to retain slow motion.
            if name in sent and math.dist(sent[name], values) < 1e-5:
                continue
            obj.pose = pose
            scene.world.collision_objects.append(obj)
            sent[name] = values
        if scene.world.collision_objects:
            call(node, apply, ApplyPlanningScene.Request(scene=scene))
            node.get_logger().info('MuJoCo collision objects synchronized', once=True)
        time.sleep(0.1)


def main():
    stopping = False

    def request_stop(signum, frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('sync_sim_objects')
    try:
        sync(node, lambda: stopping)
    except TimeoutError:
        if not stopping:
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

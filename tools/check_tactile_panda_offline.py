"""Read-only smoke test for launch_tactile_panda_offline --check."""

import math
import signal
import socket
import subprocess
import sys
import tempfile
import time

import rclpy
from controller_manager_msgs.srv import ListHardwareComponents
from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene, GetStateValidity


def check(node, launch):
    deadline = time.monotonic() + 40

    def query(client, request):
        while not client.wait_for_service(timeout_sec=0.5):
            if launch.poll() is not None or time.monotonic() >= deadline:
                raise RuntimeError(f'未找到服务 {client.srv_name}')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=3)
        if not future.done():
            raise RuntimeError(f'服务超时 {client.srv_name}')
        return future.result()

    hw = node.create_client(ListHardwareComponents, '/controller_manager/list_hardware_components')
    components = query(hw, ListHardwareComponents.Request()).component
    plugins = [c.plugin_name for c in components]
    if plugins != ['mock_components/GenericSystem']:
        raise RuntimeError(f'硬件插件不符 {plugins}')

    scene_client = node.create_client(GetPlanningScene, '/get_planning_scene')
    request = GetPlanningScene.Request()
    request.components.components = (
        PlanningSceneComponents.ROBOT_STATE | PlanningSceneComponents.WORLD_OBJECT_NAMES
    )
    ready = [0, -45, 0, -135, 0, 90, 45]
    table = {'front_worktable', 'rear_worktable', 'left_worktable', 'right_worktable'}
    # MoveIt can publish an initial state before both the broadcaster and scene are ready.
    while True:
        scene = query(scene_client, request).scene
        joints = scene.robot_state.joint_state
        positions = dict(zip(joints.name, joints.position))
        angles = [math.degrees(positions.get(f'panda_joint{i}', math.nan)) for i in range(1, 8)]
        objects = {o.id for o in scene.world.collision_objects}
        if objects == table and all(abs(a - b) < 0.01 for a, b in zip(angles, ready)):
            break
        if time.monotonic() >= deadline:
            raise RuntimeError(f'未收到预期的 Ready 姿态和工作台，关节角 {angles}，物体 {objects}')
        time.sleep(0.2)

    validity = node.create_client(GetStateValidity, '/check_state_validity')
    state = GetStateValidity.Request()
    state.robot_state = scene.robot_state
    result = query(validity, state)
    if not result.valid:
        pairs = [(c.contact_body_1, c.contact_body_2) for c in result.contacts]
        raise RuntimeError(f'MoveIt 判定初始状态无效，碰撞对 {pairs}')
    print(f'离线检查通过。{plugins[0]}，Ready 关节角 {ready}°，工作台已加载，初始状态有效。')


def main():
    if {name for _, name in socket.if_nameindex()} != {'lo'} or 'use_fake_hardware:=true' not in sys.argv:
        sys.exit('请通过 ./tools/launch_tactile_panda_offline --check 运行。')
    rclpy.init(args=[])
    node = rclpy.create_node('check_tactile_panda_offline')
    try:
        with tempfile.TemporaryFile() as log:
            launch = subprocess.Popen(sys.argv[1:], stdout=log, stderr=subprocess.STDOUT)
            try:
                check(node, launch)
            except RuntimeError as exc:
                log.seek(0)
                print(log.read().decode(errors='replace')[-4000:], file=sys.stderr)
                sys.exit(str(exc))
            finally:
                if launch.poll() is None:
                    launch.send_signal(signal.SIGINT)
                    try:
                        launch.wait(timeout=8)
                    except subprocess.TimeoutExpired:
                        launch.kill()
                        launch.wait()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

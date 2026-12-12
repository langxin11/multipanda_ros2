"""Check the pose RViz receives before and after the first simulation feedback."""

from pathlib import Path
import runpy
from unittest.mock import patch

import pytest
import rclpy
from sensor_msgs.msg import JointState


SCRIPT = Path(__file__).parents[1] / 'scripts' / 'sim_joint_state_publisher'
SimJointStatePublisher = runpy.run_path(str(SCRIPT))['SimJointStatePublisher']


@pytest.fixture
def node():
    rclpy.init(args=[])
    publisher = SimJointStatePublisher(None)
    try:
        yield publisher
    finally:
        publisher.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize('initial', [1.571, 1.23])
def test_first_pose_and_feedback(node, initial):
    description = f"""
    <robot name="panda">
      <joint name="panda_joint6" type="revolute">
        <limit lower="-0.0175" upper="3.7525"/>
      </joint>
      <ros2_control name="FrankaMjHardwareSystem" type="system">
        <joint name="panda_joint6">
          <param name="initial_position">{initial}</param>
        </joint>
      </ros2_control>
    </robot>"""
    node.configure_robot(description)
    with patch.object(node.pub, 'publish') as publish:
        node.timer_callback()
        first = publish.call_args.args[0]
        assert first.name == ['panda_joint6']
        assert list(first.position) == [initial]
        node.source_cb(JointState(name=['panda_joint6'], position=[1.42]))
        node.timer_callback()
        assert list(publish.call_args.args[0].position) == [1.42]

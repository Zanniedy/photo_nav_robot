import os
import time

import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from robot_interfaces.srv import SubmitTask

from robot_remote.node import RemoteNode


pytestmark = pytest.mark.skipif(os.environ.get('ROBOT_RUN_ROS_TESTS') != '1',
                                reason='explicit isolated-domain ROS test required')


def test_service_rejects_without_publishing_motion():
    context = Context()
    rclpy.init(context=context)
    executor = SingleThreadedExecutor(context=context)
    node = RemoteNode(context=context)
    probe = Node('remote_probe', context=context)
    executor.add_node(node)
    executor.add_node(probe)
    try:
        client = probe.create_client(SubmitTask, '/remote/submit_task')
        assert client.wait_for_service(timeout_sec=5.0)
        request = SubmitTask.Request(request_id='smoke-1', task_type='goto',
                                     target='room-a', parameters_json='{}')
        future = client.call_async(request)
        deadline = time.monotonic() + 5.0
        while not future.done() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
        assert future.done()
        assert future.result().accepted is False
        assert future.result().task_id == ''
        assert future.result().reason.startswith('not_configured')
        topics = dict(probe.get_topic_names_and_types())
        assert '/cmd_vel' not in topics
    finally:
        executor.shutdown()
        node.destroy_node()
        probe.destroy_node()
        context.shutdown()

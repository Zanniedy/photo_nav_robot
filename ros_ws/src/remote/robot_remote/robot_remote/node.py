import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rclpy.node import Node
from robot_interfaces.srv import SubmitTask

from robot_remote.contract import rejection_reason


class RemoteNode(Node):
    def __init__(self, **kwargs):
        super().__init__('robot_remote', **kwargs)
        self.service = self.create_service(SubmitTask, '/remote/submit_task', self.submit)
        self.publisher = self.create_publisher(DiagnosticArray, '/remote/status', 10)
        self.timer = self.create_timer(1.0, self.publish_status)

    def submit(self, request, response):
        response.accepted = False
        response.task_id = ''
        response.reason = rejection_reason(request.request_id, request.task_type,
                                            request.target, request.parameters_json)
        return response

    def publish_status(self):
        message = DiagnosticArray()
        message.header.stamp = self.get_clock().now().to_msg()
        message.status = [DiagnosticStatus(
            level=DiagnosticStatus.WARN, name='remote/task_adapter',
            message='not_configured: requests are rejected; no motion output',
            hardware_id='mid70_template')]
        self.publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = RemoteNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

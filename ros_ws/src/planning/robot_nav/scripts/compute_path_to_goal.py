#!/usr/bin/python3

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.node import Node
from tf2_ros import Buffer, TransformException, TransformListener


class ComputePathToGoal(Node):
    def __init__(self):
        super().__init__('compute_path_to_goal')
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('robot_base_frame', 'base_footprint')
        self.declare_parameter('goal_topic', '/goal_pose')
        self.declare_parameter('path_topic', '/planning/global_path')
        self.declare_parameter('action_name', 'compute_path_to_pose')
        self.global_frame = self.get_parameter('global_frame').value
        self.robot_base_frame = self.get_parameter('robot_base_frame').value
        self.goal_topic = self.get_parameter('goal_topic').value
        self.path_topic = self.get_parameter('path_topic').value
        self.action_name = self.get_parameter('action_name').value
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.action_client = ActionClient(self, ComputePathToPose, self.action_name)
        self.path_publisher = self.create_publisher(Path, self.path_topic, 10)
        self.goal_subscription = self.create_subscription(
            PoseStamped, self.goal_topic, self.goal_callback, 10)
        self.request_in_flight = False

    def goal_callback(self, goal):
        if not goal.header.frame_id:
            goal.header.frame_id = self.global_frame
        if goal.header.frame_id != self.global_frame:
            self.get_logger().warn(
                f'Ignoring goal in {goal.header.frame_id}; expected {self.global_frame}')
            return
        if self.request_in_flight:
            self.get_logger().warn('A path request is already running; ignoring new goal')
            return
        try:
            transform = self.tf_buffer.lookup_transform(
                self.global_frame, self.robot_base_frame, rclpy.time.Time())
        except TransformException as error:
            self.get_logger().warn(f'Cannot get robot pose: {error}')
            return

        start = PoseStamped()
        start.header.stamp = self.get_clock().now().to_msg()
        start.header.frame_id = self.global_frame
        start.pose.position.x = transform.transform.translation.x
        start.pose.position.y = transform.transform.translation.y
        start.pose.position.z = transform.transform.translation.z
        start.pose.orientation = transform.transform.rotation

        request = ComputePathToPose.Goal()
        request.goal = goal
        request.start = start
        request.use_start = True
        request.planner_id = 'GridBased'
        self.request_in_flight = True
        self.get_logger().info(
            f'Planning from ({start.pose.position.x:.2f}, {start.pose.position.y:.2f}) '
            f'to ({goal.pose.position.x:.2f}, {goal.pose.position.y:.2f})')
        if not self.action_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error('Nav2 compute_path_to_pose action is unavailable')
            self.request_in_flight = False
            return
        future = self.action_client.send_goal_async(request)
        future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        try:
            goal_handle = future.result()
        except Exception as error:
            self.get_logger().error(f'Failed to send planning request: {error}')
            self.request_in_flight = False
            return
        if not goal_handle.accepted:
            self.get_logger().error('Nav2 rejected the planning request')
            self.request_in_flight = False
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.result_callback)

    def result_callback(self, future):
        try:
            result = future.result().result
        except Exception as error:
            self.get_logger().error(f'Planning failed: {error}')
            self.request_in_flight = False
            return
        self.request_in_flight = False
        if result.path.poses:
            self.path_publisher.publish(result.path)
            self.get_logger().info(
                f'Plan ready: {len(result.path.poses)} poses, '
                f'{result.planning_time.sec + result.planning_time.nanosec * 1e-9:.3f}s')
        else:
            self.get_logger().warn('Nav2 returned an empty path')


def main(args=None):
    rclpy.init(args=args)
    node = ComputePathToGoal()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

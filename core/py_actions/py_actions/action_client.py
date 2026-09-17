import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from robot_interfaces.action import ReachGoal


class ReachGoalClient(Node):

    def __init__(self):
        super().__init__('reach_goal_client')
        self._action_client = ActionClient(self, ReachGoal, 'reach_goal')
        self.get_logger().info('ReachGoal action client started!')

    def send_goal(self, target_x, target_y):
        goal_msg = ReachGoal.Goal()
        goal_msg.target_x = target_x
        goal_msg.target_y = target_y

        self.get_logger().info('Waiting for action server...')
        self._action_client.wait_for_server()

        self.get_logger().info(f'Sending goal: target=({target_x}, {target_y})')
        self._send_goal_future = self._action_client.send_goal_async(
            goal_msg, feedback_callback=self.feedback_callback)

        rclpy.spin_until_future_complete(self, self._send_goal_future)

        goal_handle = self._send_goal_future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Goal rejected by server.')
            return

        self.get_logger().info('Goal accepted, waiting for result...')
        self._get_result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, self._get_result_future)

        result = self._get_result_future.result().result
        self.get_logger().info(
            f'Result: success={result.success} '
            f'final=( {result.final_x:.2f}, {result.final_y:.2f})')

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        self.get_logger().info(
            f'Current position: ({feedback.current_x:.2f}, {feedback.current_y:.2f}) '
            f'progress={feedback.progress:.2f}')


def main(args=None):
    rclpy.init(args=args)
    node = ReachGoalClient()
    try:
        node.send_goal(5.0, 3.0)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
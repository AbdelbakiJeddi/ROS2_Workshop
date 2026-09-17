import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer

from robot_interfaces.action import ReachGoal


class ReachGoalServer(Node):

    def __init__(self):
        super().__init__('reach_goal_server')
        self._action_server = ActionServer(
            self,
            ReachGoal,
            'reach_goal',
            self.execute_callback
        )
        self.get_logger().info('ReachGoal action server ready!')

    def execute_callback(self, goal_handle):
        self.get_logger().info(f'Executing goal: target=({goal_handle.request.target_x:.2f}, '
                               f'{goal_handle.request.target_y:.2f})')

        current_x = 0.0
        current_y = 0.0
        target_x = goal_handle.request.target_x
        target_y = goal_handle.request.target_y

        # Pre-compute the total distance for progress reporting
        total_dist = (target_x * target_x + target_y * target_y) ** 0.5

        step = 0.2
        while rclpy.ok() and goal_handle.is_active:
            dx = target_x - current_x
            dy = target_y - current_y
            distance = (dx * dx + dy * dy) ** 0.5

            if distance < 0.05:
                break

            current_x += step * dx / distance
            current_y += step * dy / distance

            feedback = ReachGoal.Feedback()
            feedback.current_x = current_x
            feedback.current_y = current_y
            feedback.progress = min(1.0, 1.0 - (distance / total_dist))
            goal_handle.publish_feedback(feedback)

            self.get_logger().info(
                f'Feedback: pos=({current_x:.2f}, {current_y:.2f}) progress={feedback.progress:.2f}')
            self.get_clock().sleep_for(rclpy.duration.Duration(seconds=0.5))

        if not goal_handle.is_active:
            self.get_logger().info('Goal aborted.')
            return ReachGoal.Result()

        result = ReachGoal.Result()
        result.success = True
        result.final_x = current_x
        result.final_y = current_y
        goal_handle.succeed()
        self.get_logger().info(f'Goal reached: ({result.final_x:.2f}, {result.final_y:.2f})')
        return result


def main(args=None):
    rclpy.init(args=args)
    node = ReachGoalServer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
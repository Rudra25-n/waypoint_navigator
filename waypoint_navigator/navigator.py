import rclpy
from rclpy.node import Node
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient

from waypoint_navigator.grid import generate_sweep


class WaypointNavigator(Node):
    def __init__(self):
        super().__init__('waypoint_navigator')
        self._client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.declare_parameter('mode', 'list')                 # 'list' or 'grid'
        self.declare_parameter('waypoints', [0.0, 0.0])        # used in list mode
        self.declare_parameter('area', [-1.0, 1.0, -1.0, 1.0]) # x_min, x_max, y_min, y_max
        self.declare_parameter('spacing', 0.5)                 # used in grid mode

        mode = self.get_parameter('mode').value
        if mode == 'grid':
            x_min, x_max, y_min, y_max = self.get_parameter('area').value
            spacing = self.get_parameter('spacing').value
            self.waypoints = generate_sweep(x_min, x_max, y_min, y_max, spacing)
            self.get_logger().info(
                f'Grid mode: area x[{x_min}, {x_max}] y[{y_min}, {y_max}], '
                f'spacing {spacing} -> {len(self.waypoints)} waypoints')
        else:
            flat = self.get_parameter('waypoints').value
            self.waypoints = [(flat[i], flat[i + 1]) for i in range(0, len(flat) - 1, 2)]
            self.get_logger().info(f'List mode: loaded {len(self.waypoints)} waypoints')

        self.current = 0
        self.succeeded = 0

    def send_next_waypoint(self):
        if self.current >= len(self.waypoints):
            self.get_logger().info(
                f'Mission complete: {self.succeeded}/{len(self.waypoints)} waypoints reached')
            return

        x, y = self.waypoints[self.current]
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.w = 1.0
        self.start_time = self.get_clock().now()
        self.get_logger().info(
            f'Navigating to waypoint {self.current + 1}/{len(self.waypoints)}: ({x}, {y})')
        self._client.wait_for_server()
        future = self._client.send_goal_async(goal)
        future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warning(f'Waypoint {self.current + 1} REJECTED, skipping')
            self.current += 1
            self.send_next_waypoint()
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.result_callback)

    def result_callback(self, future):
        status = future.result().status
        elapsed = (self.get_clock().now() - self.start_time).nanoseconds / 1e9
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f'Waypoint {self.current + 1} reached in {elapsed:.1f}s')
            self.succeeded += 1
        else:
            self.get_logger().warning(
                f'Waypoint {self.current + 1} FAILED after {elapsed:.1f}s (status {status}), skipping')
        self.current += 1
        self.send_next_waypoint()


def main(args=None):
    rclpy.init(args=args)
    navigator = WaypointNavigator()
    while rclpy.ok() and navigator.get_clock().now().nanoseconds == 0:
        rclpy.spin_once(navigator, timeout_sec=0.1)
    navigator.send_next_waypoint()
    rclpy.spin(navigator)
    rclpy.shutdown()


if __name__ == '__main__':
    main()

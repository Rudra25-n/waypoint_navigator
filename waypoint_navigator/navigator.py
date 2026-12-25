import rclpy
from rclpy.node import Node
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient

from waypoint_navigator.grid import generate_sweep
from waypoint_navigator_interfaces.srv import StartMission


class WaypointNavigator(Node):
    def __init__(self):
        super().__init__('waypoint_navigator')
        self._client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._srv = self.create_service(StartMission, 'start_mission', self.start_mission_callback)

        self.declare_parameter('mode', 'list')                 # 'list', 'grid' or 'idle'
        self.declare_parameter('waypoints', [0.0, 0.0])
        self.declare_parameter('area', [-1.0, 1.0, -1.0, 1.0])
        self.declare_parameter('spacing', 0.5)

        self.waypoints = []
        self.current = 0
        self.succeeded = 0
        self.busy = False
        self.target = ''

        mode = self.get_parameter('mode').value
        if mode == 'grid':
            x_min, x_max, y_min, y_max = self.get_parameter('area').value
            spacing = self.get_parameter('spacing').value
            self.waypoints = generate_sweep(x_min, x_max, y_min, y_max, spacing)
            self.get_logger().info(
                f'Grid mode: area x[{x_min}, {x_max}] y[{y_min}, {y_max}], '
                f'spacing {spacing} -> {len(self.waypoints)} waypoints')
        elif mode == 'list':
            flat = self.get_parameter('waypoints').value
            self.waypoints = [(flat[i], flat[i + 1]) for i in range(0, len(flat) - 1, 2)]
            self.get_logger().info(f'List mode: loaded {len(self.waypoints)} waypoints')
        else:
            self.get_logger().info('Idle mode: waiting for a mission on /start_mission')

    def start(self):
        if not self.waypoints:
            return
        self.current = 0
        self.succeeded = 0
        self.busy = True
        self.send_next_waypoint()

    def start_mission_callback(self, request, response):
        if self.busy:
            response.accepted = False
            response.message = 'Mission already in progress'
            response.num_waypoints = 0
            return response
        try:
            points = generate_sweep(request.x_min, request.x_max,
                                    request.y_min, request.y_max, request.spacing)
        except ValueError as e:
            response.accepted = False
            response.message = str(e)
            response.num_waypoints = 0
            return response

        self.target = request.target_name or 'unknown'
        self.waypoints = points
        self.get_logger().info(
            f'Mission received: searching for "{self.target}" in '
            f'x[{request.x_min}, {request.x_max}] y[{request.y_min}, {request.y_max}], '
            f'spacing {request.spacing} -> {len(points)} waypoints')
        self.start()

        response.accepted = True
        response.message = f'Search for "{self.target}" started'
        response.num_waypoints = len(points)
        return response

    def send_next_waypoint(self):
        if self.current >= len(self.waypoints):
            label = f' for "{self.target}"' if self.target else ''
            self.get_logger().info(
                f'Mission complete{label}: {self.succeeded}/{len(self.waypoints)} waypoints reached')
            self.busy = False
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
    navigator.start()
    try:
        rclpy.spin(navigator)
    except KeyboardInterrupt:
        pass
    finally:
        navigator.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

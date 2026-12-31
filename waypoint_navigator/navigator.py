"""Waypoint navigator: drives a robot through waypoints with Nav2.

Copyright (c) 2026 Rudra Bhosale. All rights reserved.
"""
import json

from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from waypoint_navigator.grid import generate_sweep
from waypoint_navigator_interfaces.srv import StartMission


class WaypointNavigator(Node):
    def __init__(self):
        super().__init__('waypoint_navigator')
        self._client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._srv = self.create_service(StartMission, 'start_mission', self.start_mission_callback)
        self._pause_srv = self.create_service(Trigger, 'pause', self.pause_callback)
        self._resume_srv = self.create_service(Trigger, 'resume', self.resume_callback)
        self._status_pub = self.create_publisher(
            String, 'mission_status',
            QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._kill_srv = self.create_service(Trigger, 'kill_switch', self.kill_callback)
        self._kill_reset_srv = self.create_service(
            Trigger, 'kill_switch_reset', self.kill_reset_callback)
        self._kill_pub = self.create_publisher(
            Bool, 'kill_switch_state',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        self.declare_parameter('mode', 'list')                 # 'list', 'grid' or 'idle'
        self.declare_parameter('waypoints', [0.0, 0.0])
        self.declare_parameter('area', [-1.0, 1.0, -1.0, 1.0])
        self.declare_parameter('spacing', 0.5)

        self.waypoints = []
        self.current = 0
        self.succeeded = 0
        self.busy = False
        self.paused = False
        self.killed = False
        self.target = ''
        self._goal_handle = None
        self._seq = 0  # bumps on every new goal or pause; stale callbacks are ignored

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
        self.publish_kill_state()

    def start(self):
        if self.killed or not self.waypoints:
            return
        self.current = 0
        self.succeeded = 0
        self.busy = True
        self.paused = False
        self.publish_status('started')
        self.send_next_waypoint()

    def publish_status(self, event):
        msg = String()
        msg.data = json.dumps({
            'event': event,
            'target': self.target or '',
            'total': len(self.waypoints),
            'reached': self.succeeded,
        })
        self._status_pub.publish(msg)

    def start_mission_callback(self, request, response):
        if self.killed:
            response.accepted = False
            response.message = 'Kill switch engaged; reset it first'
            response.num_waypoints = 0
            return response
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

    def pause_callback(self, request, response):
        if self.killed:
            response.success = False
            response.message = 'Kill switch engaged'
            return response
        if not self.busy:
            response.success = False
            response.message = 'No mission running'
            return response
        if self.paused:
            response.success = False
            response.message = 'Already paused'
            return response
        self.paused = True
        self._seq += 1  # ignore any late results from the cancelled goal
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
            self._goal_handle = None
        self.get_logger().info(
            f'Paused before waypoint {self.current + 1}/{len(self.waypoints)}')
        response.success = True
        response.message = f'Paused at waypoint {self.current + 1}'
        return response

    def resume_callback(self, request, response):
        if self.killed:
            response.success = False
            response.message = 'Kill switch engaged; reset it and start a new mission'
            return response
        if not self.paused:
            response.success = False
            response.message = 'Not paused'
            return response
        self.paused = False
        self.get_logger().info(
            f'Resuming: waypoint {self.current + 1}/{len(self.waypoints)}')
        self.send_next_waypoint()
        response.success = True
        response.message = f'Resumed at waypoint {self.current + 1}'
        return response

    def kill_callback(self, request, response):
        if self.killed:
            response.success = True
            response.message = 'Kill switch already engaged'
            return response
        self.killed = True
        self._seq += 1  # drop any in-flight goal callbacks
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
            self._goal_handle = None
        was_busy = self.busy
        self.busy = False
        self.paused = False
        if was_busy:
            self.get_logger().error(
                f'KILL SWITCH ENGAGED: mission aborted at waypoint '
                f'{self.current + 1}/{len(self.waypoints)}')
            self.publish_status('killed')
        else:
            self.get_logger().error('KILL SWITCH ENGAGED (robot was idle)')
        self.publish_kill_state()
        response.success = True
        response.message = 'Kill switch engaged: robot stopped and locked'
        return response

    def kill_reset_callback(self, request, response):
        if not self.killed:
            response.success = False
            response.message = 'Kill switch is not engaged'
            return response
        self.killed = False
        self.publish_kill_state()
        self.get_logger().warning(
            'Kill switch reset: robot unlocked. Send a new mission to move.')
        response.success = True
        response.message = 'Kill switch reset; robot idle'
        return response

    def publish_kill_state(self):
        msg = Bool()
        msg.data = self.killed
        self._kill_pub.publish(msg)

    def send_next_waypoint(self):
        if self.current >= len(self.waypoints):
            label = f' for "{self.target}"' if self.target else ''
            self.get_logger().info(
                f'Mission complete{label}: {self.succeeded}/{len(self.waypoints)} waypoints reached')
            self.busy = False
            self.publish_status('complete')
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
        self._seq += 1
        seq = self._seq
        future = self._client.send_goal_async(goal)
        future.add_done_callback(lambda f, s=seq: self.goal_response_callback(f, s))

    def goal_response_callback(self, future, seq):
        goal_handle = future.result()
        if seq != self._seq:
            # Paused (or superseded) before Nav2 answered: cancel the orphan goal.
            if goal_handle.accepted:
                goal_handle.cancel_goal_async()
            return
        if not goal_handle.accepted:
            self.get_logger().warning(f'Waypoint {self.current + 1} REJECTED, skipping')
            self.current += 1
            self.send_next_waypoint()
            return
        self._goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(lambda f, s=seq: self.result_callback(f, s))

    def result_callback(self, future, seq):
        if seq != self._seq:
            return  # result from a goal we cancelled on pause
        self._goal_handle = None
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
